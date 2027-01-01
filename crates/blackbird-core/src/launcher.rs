// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Personalised launcher selection model (Kalpajit, 2026-12-24 UI loop;
//! design `LAUNCHER_DESIGN.md`, `docs/KERNEL_MODS.md`).
//!
//! Single source of truth shared by UI, CLI, MCP and daemon: a
//! [`LauncherSelection`] (persisted as `launcher.json`) names a profile and
//! the enabled module ids from the static [`MODULE_REGISTRY`], which mirrors
//! `docs/MODULE_MAP.md` (78 modules: 58 DONE / 16 PARTIAL / 4 MISSING; the
//! S2/S4 red gates stay red here too, while S3 block-in-channel passes at 0.834%). Dependency closure auto-enables
//! prerequisites *with a stated reason*; unknown ids are refused by name.
//!
//! Honest RAM model: kernel-only peak was measured at ~4.3 MB vs ~4.4 MB
//! full (KERNEL_MODS §5) because one static binary maps all domain code.
//! Until domain modules are loadable, selection controls what boots and
//! what agents may call; the idle-RAM saving is small and the summary says
//! so. The working-set saving is real: unselected solvers never allocate.
//! Per-module idle increments below are labelled estimates anchored to that
//! measurement, not invented precision.

use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;
use thiserror::Error;

/// Schema version of `launcher.json`.
pub const LAUNCHER_SCHEMA_VERSION: u32 = 1;
/// Environment variable naming a `launcher.json` for CLI/MCP/daemon/UI.
pub const LAUNCHER_ENV_VAR: &str = "BLACKBIRD_LAUNCHER";
/// Measured kernel-only peak RSS, MB (KERNEL_MODS §5, reference laptop).
pub const KERNEL_BASE_MB: f64 = 4.3;
/// Measured full-binary peak RSS, MB (KERNEL_MODS §5).
pub const FULL_BINARY_MB: f64 = 4.4;

/// Module status, mirroring MODULE_MAP legend. A red accuracy gate keeps
/// its module PARTIAL; nothing here promotes S2/S3/S4.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ModuleStatus {
    Done,
    Partial,
    Missing,
}

impl ModuleStatus {
    pub fn label(self) -> &'static str {
        match self {
            Self::Done => "DONE",
            Self::Partial => "PARTIAL",
            Self::Missing => "MISSING",
        }
    }
}

/// One registry row: a MODULE_MAP module the launcher can toggle.
#[derive(Clone, Copy, Debug)]
pub struct LauncherModule {
    pub id: &'static str,
    pub name: &'static str,
    pub status: ModuleStatus,
    pub crate_name: &'static str,
    /// Red accuracy gate label (`S2/S3 RED`, `S4 RED`), if any.
    pub red_gate: Option<&'static str>,
}

impl LauncherModule {
    /// MODULE_MAP domain letter (A..G).
    pub fn domain(&self) -> char {
        self.id.chars().next().unwrap_or('?')
    }
    /// Estimated idle resident increment, MB. Labelled estimate: the whole
    /// domain surface measured only ~0.1 MB over kernel (see module docs),
    /// so these split that honestly instead of promising fake savings.
    pub fn est_idle_mb(&self) -> f64 {
        if self.status == ModuleStatus::Missing {
            0.0
        } else {
            (FULL_BINARY_MB - KERNEL_BASE_MB) / 70.0
        }
    }
}

const fn m(
    id: &'static str,
    name: &'static str,
    status: ModuleStatus,
    crate_name: &'static str,
    red_gate: Option<&'static str>,
) -> LauncherModule {
    LauncherModule { id, name, status, crate_name, red_gate }
}

use ModuleStatus::{Done, Missing, Partial};

/// Static registry mirroring `docs/MODULE_MAP.md` §2 (78 rows).
pub static MODULE_REGISTRY: &[LauncherModule] = &[
    m("A1", "Parametric bodies: wing, fuselage, nacelle, rocket", Done, "blackbird-cad", None),
    m("A2", "Mesh import STL / PLY / OBJ / 3MF", Done, "blackbird-cad", None),
    m("A3", "glTF 2.0 / GLB import", Done, "blackbird-cad", None),
    m("A4", "STEP import (external converter)", Partial, "blackbird-cad", None),
    m("A5", "B-rep editing: fillet/chamfer/shell/boolean (external freecadcmd)", Partial, "blackbird-cad", None),
    m("A6", "Mesh repair (dedupe, degenerate, winding, hole fill)", Done, "blackbird-cad", None),
    m("A7", "2D sketch constraint solver", Done, "blackbird-cad", None),
    m("A8", "Parametric feature tree", Done, "blackbird-cad", None),
    m("A9", "Assembly mates + interference + sheet-metal bend allowance", Done, "blackbird-cad", None),
    m("A10", "Airfoil geometry (NACA 4-digit, UIUC `.dat`, Kulfan CST)", Done, "blackbird-core", None),
    m("A11", "Vehicle builder (drone / airplane / blueprint stations): GLB + STL + mass report", Done, "blackbird-cad", None),
    m("A12", "3-view orthographic drawing (SVG)", Done, "blackbird-cad", None),
    m("A13", "Interactive CAD modelling UI (sketch/edit in GUI)", Partial, "blackbird-ui", None),
    m("B1", "Code-built structured meshes (RANS step/channel, LBM lattices)", Done, "blackbird-solvers", None),
    m("B2", "External Gmsh meshing from scene mesh spec + `MeshReceipt`", Done, "blackbird-structures", None),
    m("B3", "Gmsh `.msh` v2 import into FVM RANS (S1 letter)", Partial, "blackbird-solvers", None),
    m("B4", "CGNS / HDF5 import or conforming export", Missing, "—", None),
    m("B5", "VTK legacy / VTU result export", Done, "blackbird-solvers", None),
    m("B6", "Units contract (never guessed)", Done, "blackbird-cad", None),
    m("B7", "Named selections (F12)", Done, "blackbird-core", None),
    m("C1", "2D panel + integral boundary layer (Drela 1989)", Done, "blackbird-solvers", None),
    m("C2", "NeuralFoil-style second-opinion cross-check", Done, "blackbird-solvers", None),
    m("C3", "3D horseshoe VLM (ground effect, sweep, dihedral, sideslip, spanwise gust)", Done, "blackbird-solvers", None),
    m("C4", "AVL `.avl` geometry import", Done, "blackbird-solvers", None),
    m("C5", "Viscous/compressible VLM (Karman–Tsien, Mach limit 0.88)", Done, "blackbird-solvers", None),
    m("C6", "Propeller BEMT (hover + axial) + actuator-disk propwash", Done, "blackbird-solvers", None),
    m("C7", "Unsteady pitch + Leishman–Beddoes dynamic stall", Done, "blackbird-solvers", None),
    m("C8", "Dryden / von Kármán gust + wind shear", Done, "blackbird-core", None),
    m("C9", "Structured FVM RANS (SIMPLE; laminar, SA, k-ω SST)", Partial, "blackbird-solvers", None),
    m("C10", "Unstructured Gmsh RANS", Partial, "blackbird-solvers", Some("S2 RED")),
    m("C11", "GPU LBM external flow (voxelizer, Bouzidi, Smagorinsky LES, momentum-exchange)", Partial, "blackbird-gpu", Some("S4 RED")),
    m("C12", "GPU LBM proofs & benchmark (FP16/FP32 readback, TRT Poiseuille, checkpoints, tracers, marching cubes, halo, VTK round trip)", Done, "blackbird-gpu", None),
    m("C13", "Compressible 1D / quasi-1D Euler (HLLC, MUSCL, SSP-RK2)", Done, "blackbird-solvers", None),
    m("C14", "2D/3D compressible CFD (shock-capturing external flow)", Partial, "blackbird-solvers", None),
    m("C15", "Conjugate heat transfer (CHT)", Done, "blackbird-solvers", None),
    m("C16", "Acoustics: FWH compact dipole + 1D Helmholtz duct modes", Done, "blackbird-solvers", None),
    m("C17", "2-way coupled FSI / flutter sweep (Theodorsen + typical section)", Done, "blackbird-live", None),
    m("C18", "6-DoF flight dynamics", Partial, "blackbird-core", None),
    m("C19", "Mesh-coupled aeroelasticity / loads transfer", Partial, "blackbird-solvers", None),
    m("C20", "Scale-resolving RANS (LES / DES on RANS meshes)", Missing, "—", None),
    m("C21", "Multiphase / free-surface (VOF / SPH)", Partial, "blackbird-solvers", None),
    m("D1", "Linear static FEA (Beam2, Tri3/shell/solid, assemble/recover)", Done, "blackbird-structures", None),
    m("D2", "Modal analysis", Done, "blackbird-structures", None),
    m("D3", "Thermal analysis (steady/transient conduction)", Done, "blackbird-structures", None),
    m("D4", "Linear eigenvalue buckling", Done, "blackbird-structures", None),
    m("D5", "S-N + rainflow fatigue", Done, "blackbird-structures", None),
    m("D6", "Fracture mechanics (K_I, J-integral, Paris growth)", Done, "blackbird-structures", None),
    m("D7", "Nonlinear static + explicit dynamics", Done, "blackbird-structures", None),
    m("D8", "Composite laminates", Done, "blackbird-structures", None),
    m("D9", "Topology optimisation (2D SIMP MBB)", Done, "blackbird-structures", None),
    m("D10", "Rigid-body contact dynamics (GJK/EPA, BVH, XPBD joints, CCD, terrain/mesh colliders)", Done, "blackbird-rigid", None),
    m("D11", "Suspension / oleo gear (quarter car, half car)", Done, "blackbird-core", None),
    m("D12", "Terrain + contact laws (Bekker / Janosi)", Done, "blackbird-core", None),
    m("D13", "Crash / impact analysis (material failure + contact)", Missing, "—", None),
    m("E1", "2D magnetostatics FEM (Tri3) + Lorentz force", Done, "blackbird-emag", None),
    m("E2", "Eddy-current skin depth & loss", Done, "blackbird-emag", None),
    m("E3", "3D magnetostatics (hex8 scalar potential)", Done, "blackbird-emag", None),
    m("E4", "Circuit MNA / SPICE (DC, transient, AC; diode, BJT, MOSFET, op-amp, logic gates)", Done, "blackbird-circuit", None),
    m("E5", "Full-wave / antenna EM", Missing, "—", None),
    m("F1", "Design studies (sweep / Latin hypercube on wing planform)", Done, "blackbird-core", None),
    m("F2", "NSGA-II + LHS + RBF surrogate", Done, "blackbird-opt", None),
    m("F3", "Adjoint / gradient-based shape optimisation", Partial, "blackbird-opt", None),
    m("F4", "Parametric variation beyond wing planform", Done, "blackbird-core", None),
    m("G1", "CLI JSON interface (~40 subcommands)", Done, "blackbird-cli", None),
    m("G2", "Rune scripting sandbox (budgets, `script check/fmt`, 8 modules)", Done, "blackbird-script", None),
    m("G3", "MCP server (stdio + HTTP JSON-RPC)", Done, "blackbird-mcp", None),
    m("G4", "Headless daemon + persistent job queue + cooperative cancellation", Done, "blackbird-daemon", None),
    m("G5", "GUI viewport / workbench / panels", Partial, "blackbird-ui", None),
    m("G6", "Extensions / mods (5 backends, 56 first-party slots, hot reload, sealed targets)", Done, "blackbird-ext-abi", None),
    m("G7", "Local versioning (content-addressed store, branches, diff, merge, fsck)", Done, "blackbird-vcs", None),
    m("G8", "Remote compute (worker, client, verified receipts, Colab notebook generator)", Partial, "blackbird-remote", None),
    m("G9", "Cluster scaling (RCB partition, thread ranks, SU2 export)", Partial, "blackbird-cluster", None),
    m("G10", "Materials library", Done, "materials/", None),
    m("G11", "Reference-numbers library", Done, "cases/reference/", None),
    m("G12", "Weather data import (Open-Meteo, METAR; frozen with SHA-256 provenance)", Done, "blackbird-data", None),
    m("G13", "Hardware tier detection + VRAM governor (5,000 MB ceiling)", Done, "blackbird-core", None),
    m("G14", "Live real-time steppers (Poiseuille, cylinder LBM, UVLM, Newmark, crack, fatigue, POD-ROM)", Done, "blackbird-live", None),
    m("G15", "Alpha packaging + quickstart + crash log", Partial, "docs/ALPHA_QUICKSTART.md", None),];

/// Look a module up by id (case-insensitive).
pub fn module_by_id(id: &str) -> Option<&'static LauncherModule> {
    MODULE_REGISTRY.iter().find(|m| m.id.eq_ignore_ascii_case(id.trim()))
}

/// Direct prerequisites auto-enabled (with reason) when a module is on.
/// Only real seams: a solver that consumes another module's output.
pub fn dependencies(id: &str) -> &'static [(&'static str, &'static str)] {
    match id {
        "C3" | "C5" => &[("A10", "VLM stations come from airfoil geometry")],
        "C4" => &[("C3", "AVL import feeds the VLM solver")],
        "C9" => &[("B1", "structured RANS needs code-built meshes")],
        "C10" => &[
            ("B2", "unstructured RANS needs Gmsh meshing"),
            ("B3", "unstructured RANS imports Gmsh .msh"),
        ],
        "C11" => &[
            ("B1", "GPU LBM needs LBM lattices"),
            ("G13", "GPU work needs the VRAM governor"),
        ],
        "C17" => &[("C7", "flutter sweep uses unsteady aero")],
        "A11" => &[("A1", "vehicle builder composes parametric bodies")],
        "F1" | "F4" => &[("A1", "design studies vary parametric bodies")],
        "G5" => &[("G1", "GUI drives the same command surface as the CLI")],
        _ => &[],
    }
}

/// One-click launcher profiles. `Custom` is the user's last selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum LauncherProfile {
    FixedWing,
    Drones,
    Rocketry,
    Structures,
    Everything,
    KernelOnly,
    Custom,
}

impl LauncherProfile {
    pub const ALL: [LauncherProfile; 7] = [
        Self::FixedWing,
        Self::Drones,
        Self::Rocketry,
        Self::Structures,
        Self::Everything,
        Self::KernelOnly,
        Self::Custom,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::FixedWing => "Fixed-wing",
            Self::Drones => "Drones & mechatronics",
            Self::Rocketry => "Rocketry",
            Self::Structures => "Structures",
            Self::Everything => "Everything",
            Self::KernelOnly => "Kernel only",
            Self::Custom => "Custom",
        }
    }

    pub fn from_name(name: &str) -> Option<Self> {
        match name.trim().to_ascii_lowercase().replace('_', "-").as_str() {
            "fixed-wing" | "fixedwing" | "wing" => Some(Self::FixedWing),
            "drones" | "drone" => Some(Self::Drones),
            "rocketry" | "rocket" => Some(Self::Rocketry),
            "structures" | "structure" => Some(Self::Structures),
            "everything" | "all" | "full" => Some(Self::Everything),
            "kernel-only" | "kernel" | "core" => Some(Self::KernelOnly),
            "custom" => Some(Self::Custom),
            _ => None,
        }
    }

    /// Module ids this profile enables before dependency closure.
    /// `Custom` has no fixed set (the stored selection is used as-is).
    pub fn module_ids(self) -> Vec<&'static str> {
        match self {
            Self::FixedWing => vec![
                "A1", "A2", "A6", "A10", "A11", "A12", "B5", "B6", "B7", "C1", "C2", "C3",
                "C5", "C6", "C7", "C8", "C18", "D1", "D2", "F1", "G1", "G3", "G5", "G10",
                "G13", "G14",
            ],
            Self::Drones => vec![
                "A1", "A2", "A6", "A11", "A12", "B5", "B6", "C6", "C8", "D10", "D11", "D12",
                "E1", "E2", "E4", "G1", "G3", "G5", "G10", "G13", "G14",
            ],
            // Labelled partial in the UI: 2D/3D compressible (C14) is
            // MISSING; rocketry today is 1D compressible + structures.
            Self::Rocketry => vec![
                "A1", "A2", "A6", "B5", "B6", "C8", "C13", "C18", "D1", "D2", "D3", "D4",
                "D10", "G1", "G3", "G5", "G10", "G13",
            ],
            Self::Structures => vec![
                "A2", "A6", "B2", "B5", "B6", "B7", "D1", "D2", "D3", "D4", "D5", "D6",
                "D7", "D8", "D9", "G1", "G3", "G5", "G10", "G11",
            ],
            Self::Everything => MODULE_REGISTRY
                .iter()
                .filter(|m| m.status != ModuleStatus::Missing)
                .map(|m| m.id)
                .collect(),
            Self::KernelOnly | Self::Custom => Vec::new(),
        }
    }

    /// Existing extension boot profile this selection maps to.
    pub fn boot_profile(self) -> &'static str {
        match self {
            Self::KernelOnly => "core",
            Self::Everything => "standard",
            _ => "auto",
        }
    }
}

#[derive(Debug, Error, PartialEq, Eq)]
pub enum LauncherError {
    #[error("unknown launcher module id '{0}' (not in the MODULE_MAP registry)")]
    UnknownModule(String),
    #[error("launcher module '{0}' is MISSING in MODULE_MAP and cannot be enabled")]
    MissingModule(String),
    #[error("launcher.json schema_version {0} is newer than supported {LAUNCHER_SCHEMA_VERSION}")]
    SchemaTooNew(u32),
    #[error("invalid launcher.json: {0}")]
    InvalidJson(String),
}

/// The persisted selection (`launcher.json`), shared by UI/CLI/MCP/daemon.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LauncherSelection {
    #[serde(default = "default_schema")]
    pub schema_version: u32,
    pub profile: LauncherProfile,
    /// Enabled module ids, dependency-closed, sorted.
    pub enabled_modules: Vec<String>,
    #[serde(default)]
    pub ext_ids: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub theme: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub density: Option<String>,
}

fn default_schema() -> u32 {
    LAUNCHER_SCHEMA_VERSION
}

/// A module pulled in by dependency closure, with the reason shown in UI.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct AutoEnabled {
    pub module_id: String,
    pub because_of: String,
    pub reason: String,
}

/// Live summary the launcher's right pane renders.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct LauncherSummary {
    pub profile: LauncherProfile,
    pub modules_on: usize,
    pub modules_total: usize,
    pub done_on: usize,
    pub partial_on: usize,
    /// Red gates among enabled modules — never hidden.
    pub red_gates_on: Vec<String>,
    pub est_idle_ram_mb: f64,
    pub boot_profile: &'static str,
    pub honest_note: &'static str,
}

pub const HONEST_RAM_NOTE: &str = "Selection controls what boots and what agents can call; \
idle RAM saving is small (~0.1 MB measured) until domain modules are loadable. \
Working-set saving is real: unselected solvers never allocate.";

impl LauncherSelection {
    /// Build from a profile (Custom yields an empty set to fill in).
    pub fn from_profile(profile: LauncherProfile) -> Result<Self, LauncherError> {
        Self::from_ids(profile, profile.module_ids().into_iter().map(str::to_string))
    }

    /// Build from explicit ids: validates, refuses MISSING/unknown by name,
    /// and closes over dependencies.
    pub fn from_ids(
        profile: LauncherProfile,
        ids: impl IntoIterator<Item = String>,
    ) -> Result<Self, LauncherError> {
        let (enabled, _auto) = close_dependencies(ids)?;
        Ok(Self {
            schema_version: LAUNCHER_SCHEMA_VERSION,
            profile,
            enabled_modules: enabled.into_iter().collect(),
            ext_ids: Vec::new(),
            theme: None,
            density: None,
        })
    }

    /// Toggle one module; returns what dependency closure auto-enabled.
    /// Turning a module off also drops modules that depended on it, so the
    /// stored set is always dependency-closed. Profile becomes Custom
    /// unless the result exactly matches the current profile's set.
    pub fn set_module(&mut self, id: &str, on: bool) -> Result<Vec<AutoEnabled>, LauncherError> {
        let module = module_by_id(id).ok_or_else(|| LauncherError::UnknownModule(id.into()))?;
        if on && module.status == ModuleStatus::Missing {
            return Err(LauncherError::MissingModule(module.id.into()));
        }
        let mut set: BTreeSet<String> = self.enabled_modules.iter().cloned().collect();
        let mut auto = Vec::new();
        if on {
            let (closed, a) = close_dependencies(set.iter().cloned().chain([module.id.into()]))?;
            set = closed;
            auto = a;
        } else {
            set.remove(module.id);
            // Drop dependents transitively so closure invariant holds.
            loop {
                let orphans: Vec<String> = set
                    .iter()
                    .filter(|m| dependencies(m).iter().any(|(d, _)| !set.contains(*d)))
                    .cloned()
                    .collect();
                if orphans.is_empty() {
                    break;
                }
                for o in orphans {
                    set.remove(&o);
                }
            }
        }
        self.enabled_modules = set.into_iter().collect();
        let profile_set: BTreeSet<String> = LauncherSelection::from_profile(self.profile)
            .map(|s| s.enabled_modules.into_iter().collect())
            .unwrap_or_default();
        if self.enabled_modules.iter().cloned().collect::<BTreeSet<_>>() != profile_set {
            self.profile = LauncherProfile::Custom;
        }
        Ok(auto)
    }

    pub fn is_enabled(&self, id: &str) -> bool {
        self.enabled_modules.iter().any(|m| m.eq_ignore_ascii_case(id))
    }

    pub fn summary(&self) -> LauncherSummary {
        let mut done_on = 0;
        let mut partial_on = 0;
        let mut red = Vec::new();
        let mut idle = KERNEL_BASE_MB;
        for id in &self.enabled_modules {
            if let Some(m) = module_by_id(id) {
                match m.status {
                    ModuleStatus::Done => done_on += 1,
                    ModuleStatus::Partial => partial_on += 1,
                    ModuleStatus::Missing => {}
                }
                if let Some(g) = m.red_gate {
                    red.push(format!("{} {}", m.id, g));
                }
                idle += m.est_idle_mb();
            }
        }
        LauncherSummary {
            profile: self.profile,
            modules_on: self.enabled_modules.len(),
            modules_total: MODULE_REGISTRY.len(),
            done_on,
            partial_on,
            red_gates_on: red,
            est_idle_ram_mb: idle,
            boot_profile: self.profile.boot_profile(),
            honest_note: HONEST_RAM_NOTE,
        }
    }

    /// Stable hash of the canonical selection, for receipts/provenance.
    pub fn selection_hash(&self) -> String {
        let canonical = serde_json::to_vec(self).unwrap_or_default();
        crate::scene::sha256_hex(&canonical)
    }

    pub fn to_json(&self) -> String {
        serde_json::to_string_pretty(self).unwrap_or_default()
    }

    pub fn from_json(text: &str) -> Result<Self, LauncherError> {
        let sel: LauncherSelection =
            serde_json::from_str(text).map_err(|e| LauncherError::InvalidJson(e.to_string()))?;
        if sel.schema_version > LAUNCHER_SCHEMA_VERSION {
            return Err(LauncherError::SchemaTooNew(sel.schema_version));
        }
        // Re-validate + re-close so a hand-edited file cannot smuggle in
        // unknown/MISSING ids or break the closure invariant.
        let mut out = Self::from_ids(sel.profile, sel.enabled_modules)?;
        out.ext_ids = sel.ext_ids;
        out.theme = sel.theme;
        out.density = sel.density;
        Ok(out)
    }
}

fn close_dependencies(
    ids: impl IntoIterator<Item = String>,
) -> Result<(BTreeSet<String>, Vec<AutoEnabled>), LauncherError> {
    let mut set = BTreeSet::new();
    let mut queue = Vec::new();
    for id in ids {
        let m = module_by_id(&id).ok_or_else(|| LauncherError::UnknownModule(id.clone()))?;
        if m.status == ModuleStatus::Missing {
            return Err(LauncherError::MissingModule(m.id.into()));
        }
        if set.insert(m.id.to_string()) {
            queue.push(m.id);
        }
    }
    let mut auto = Vec::new();
    while let Some(id) = queue.pop() {
        for (dep, reason) in dependencies(id) {
            let dm = module_by_id(dep).expect("dependency ids are registry ids");
            if dm.status == ModuleStatus::Missing {
                return Err(LauncherError::MissingModule(dm.id.into()));
            }
            if set.insert(dep.to_string()) {
                auto.push(AutoEnabled {
                    module_id: dep.to_string(),
                    because_of: id.to_string(),
                    reason: reason.to_string(),
                });
                queue.push(dep);
            }
        }
    }
    Ok((set, auto))
}

/// Agent-proposes / human-approves profile change. The agent never mutates
/// the live selection directly; approval is the human's action-registry
/// entry and the receipt records `selection_hash`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LauncherProposal {
    pub proposed: LauncherSelection,
    pub rationale: String,
    pub state: ProposalState,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ProposalState {
    Pending,
    Approved,
    Rejected,
}

impl LauncherProposal {
    pub fn new(proposed: LauncherSelection, rationale: impl Into<String>) -> Self {
        Self { proposed, rationale: rationale.into(), state: ProposalState::Pending }
    }
    /// Human approval: returns the selection to apply.
    pub fn approve(&mut self) -> Option<LauncherSelection> {
        if self.state != ProposalState::Pending {
            return None;
        }
        self.state = ProposalState::Approved;
        Some(self.proposed.clone())
    }
    pub fn reject(&mut self) {
        if self.state == ProposalState::Pending {
            self.state = ProposalState::Rejected;
        }
    }
}

/// Load the shared selection for a headless adapter (CLI/MCP/daemon):
/// an explicit `--launcher` path wins, else `$BLACKBIRD_LAUNCHER`.
/// `Ok(None)` means no selection was stated (boot everything, the
/// pre-launcher behaviour); a stated-but-invalid file refuses by name
/// instead of silently booting everything.
pub fn load_launcher_selection(
    explicit: Option<&std::path::Path>,
) -> Result<Option<LauncherSelection>, String> {
    let path = match explicit {
        Some(p) => Some(p.to_path_buf()),
        None => std::env::var_os(LAUNCHER_ENV_VAR).map(std::path::PathBuf::from),
    };
    let Some(path) = path else { return Ok(None) };
    let text = std::fs::read_to_string(&path)
        .map_err(|e| format!("reading launcher file {}: {e}", path.display()))?;
    LauncherSelection::from_json(&text)
        .map(Some)
        .map_err(|e| format!("{}: {e}", path.display()))
}

/// The launcher module an MCP tool belongs to, if it is gated.
/// Kernel tools (`run.status`/`run.results`/`run.cancel`, and
/// `run.submit` — gated by the scene's solver instead) and unknown
/// names (extension `mcp_tool`s, gated by G6 at merge time) return
/// `None`: always callable. Every built-in tool in `tools/list`
/// must appear here or be a named kernel tool; the MCP tests pin that.
pub fn module_for_mcp_tool(tool: &str) -> Option<&'static str> {
    Some(match tool {
        "script.check" | "script.run" => "G2",
        "design.study" => "F1",
        "aircraft.build" | "aircraft.list" => "A1",
        "vehicle.build" | "vehicle.report" => "A11",
        "cad.validate" => "A2",
        "cad.step.export" | "cad.step.import" => "A4",
        "selection.list" => "B7",
        "vlm.avl" => "C4",
        "cfd.rans_unstructured" => "C10",
        "cfd.lbm_external" => "C11",
        "cfd.vlm_viscous" => "C5",
        "multiphysics.cht" => "C15",
        "multiphysics.acoustics" => "C16",
        "multiphysics.emag" => "E1",
        "multiphysics.fsi" => "C17",
        "opt.doe_nsga2" => "F2",
        "cluster.inventory" => "G9",
        "cad.sketch" => "A7",
        "cad.feature_tree" => "A8",
        "cad.mates" => "A9",
        _ if tool.starts_with("ext.") => "G6",
        _ if tool.starts_with("vcs.") => "G7",
        _ if tool.starts_with("remote.") => "G8",
        _ => return None,
    })
}

/// The launcher module a scene solver belongs to. This is what gates
/// `run.submit` (MCP) and daemon `submit`: unselected solvers never
/// allocate, per the launcher's honest-RAM contract.
pub fn module_for_solver(solver: &crate::scene::SolverChoice) -> &'static str {
    use crate::scene::SolverChoice as S;
    match solver {
        S::Panel2d => "C1",
        S::Vlm { .. } => "C3",
        S::Propwash { .. } => "C6",
        S::Unsteady { .. } => "C7",
        S::Rans { .. } => "C9",
        S::Cht { .. } => "C15",
        S::Compressible { .. } => "C13",
        S::LbmPoiseuilleCpu { .. } | S::GpuLbmBench { .. } => "C12",
        S::Rigid { .. } => "D10",
        S::Structures { .. } => "D1",
        S::Extension { .. } => "G6",
    }
}

impl LauncherSelection {
    /// Refuse `what` (a tool or solver name) when its module is not
    /// enabled, naming the module, the profile, and the remedy.
    pub fn check_module_enabled(&self, module_id: &str, what: &str) -> Result<(), String> {
        if self.is_enabled(module_id) {
            return Ok(());
        }
        let name = module_by_id(module_id).map(|m| m.name).unwrap_or(module_id);
        Err(format!(
            "launcher: {what} needs module {module_id} ({name}), which the \
             '{}' launcher selection does not enable; enable it in the \
             launcher (or point --launcher/$BLACKBIRD_LAUNCHER at a \
             selection that includes {module_id}) and restart",
            self.profile.label()
        ))
    }

    /// Gate an MCP tool call; kernel/extension tools pass.
    pub fn check_tool_enabled(&self, tool: &str) -> Result<(), String> {
        match module_for_mcp_tool(tool) {
            Some(id) => self.check_module_enabled(id, &format!("tool '{tool}'")),
            None => Ok(()),
        }
    }

    /// Gate a scene submission by its solver's module.
    pub fn check_solver_enabled(
        &self,
        solver: &crate::scene::SolverChoice,
    ) -> Result<(), String> {
        self.check_module_enabled(
            module_for_solver(solver),
            &format!("solver '{}'", solver.name()),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn registry_mirrors_module_map_counts() {
        assert_eq!(MODULE_REGISTRY.len(), 78);
        let count = |s: ModuleStatus| MODULE_REGISTRY.iter().filter(|m| m.status == s).count();
        assert_eq!(count(ModuleStatus::Done), 58);
        assert_eq!(count(ModuleStatus::Partial), 16);
        assert_eq!(count(ModuleStatus::Missing), 4);
        // Red gates stay red and partial.
        for id in ["C10", "C11"] {
            let m = module_by_id(id).unwrap();
            assert_eq!(m.status, ModuleStatus::Partial);
            assert!(m.red_gate.is_some(), "{id} must carry its red gate");
        }
    }

    #[test]
    fn registry_matches_docs_module_map_md_truth_source() {
        let map_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join("..")
            .join("docs")
            .join("MODULE_MAP.md");
        let text = std::fs::read_to_string(&map_path).expect("docs/MODULE_MAP.md readable");
        let mut seen = 0usize;
        for line in text.lines() {
            if !line.starts_with("| ") {
                continue;
            }
            let cols: Vec<&str> = line.split('|').map(str::trim).collect();
            if cols.len() < 5 {
                continue;
            }
            let id = cols[1];
            let is_id = id.len() >= 2
                && matches!(id.chars().next(), Some('A'..='G'))
                && id[1..].chars().all(|c| c.is_ascii_digit());
            if !is_id {
                continue;
            }
            let doc_status = if cols[3].starts_with("DONE") {
                ModuleStatus::Done
            } else if cols[3].starts_with("PARTIAL") {
                ModuleStatus::Partial
            } else if cols[3].starts_with("MISSING") {
                ModuleStatus::Missing
            } else {
                panic!("unrecognised MODULE_MAP status for {id}: {:?}", cols[3]);
            };
            let entry = module_by_id(id)
                .unwrap_or_else(|| panic!("MODULE_MAP row {id} missing from launcher::MODULE_REGISTRY"));
            assert_eq!(
                entry.status, doc_status,
                "status drift on {id}: launcher={:?} docs/MODULE_MAP.md={:?}",
                entry.status, doc_status
            );
            seen += 1;
        }
        assert_eq!(seen, MODULE_REGISTRY.len(), "row count mismatch vs docs/MODULE_MAP.md");
    }

    #[test]
    fn profiles_close_over_dependencies() {
        for p in LauncherProfile::ALL {
            let sel = LauncherSelection::from_profile(p).unwrap();
            for id in &sel.enabled_modules {
                for (dep, _) in dependencies(id) {
                    assert!(sel.is_enabled(dep), "{p:?}: {id} needs {dep}");
                }
                assert_ne!(module_by_id(id).unwrap().status, ModuleStatus::Missing);
            }
        }
        let everything = LauncherSelection::from_profile(LauncherProfile::Everything).unwrap();
        assert_eq!(everything.enabled_modules.len(), 74);
        let kernel = LauncherSelection::from_profile(LauncherProfile::KernelOnly).unwrap();
        assert!(kernel.enabled_modules.is_empty());
        assert_eq!(kernel.summary().boot_profile, "core");
    }

    #[test]
    fn toggle_auto_enables_with_reason_and_drops_dependents() {
        let mut sel = LauncherSelection::from_profile(LauncherProfile::KernelOnly).unwrap();
        let auto = sel.set_module("C10", true).unwrap();
        assert!(sel.is_enabled("B2") && sel.is_enabled("B3"));
        assert!(auto.iter().all(|a| !a.reason.is_empty()));
        assert_eq!(sel.profile, LauncherProfile::Custom);
        // Red gate is surfaced, never hidden.
        assert!(sel.summary().red_gates_on.iter().any(|g| g.contains("S2")));
        sel.set_module("B2", false).unwrap();
        assert!(!sel.is_enabled("C10"), "dependent must drop with its prerequisite");
    }

    #[test]
    fn unknown_and_missing_ids_refused_by_name() {
        assert_eq!(
            LauncherSelection::from_ids(LauncherProfile::Custom, ["Z9".into()]).unwrap_err(),
            LauncherError::UnknownModule("Z9".into())
        );
        assert_eq!(
            LauncherSelection::from_ids(LauncherProfile::Custom, ["B4".into()]).unwrap_err(),
            LauncherError::MissingModule("B4".into())
        );
    }

    #[test]
    fn json_round_trip_and_hash_are_stable() {
        let sel = LauncherSelection::from_profile(LauncherProfile::Drones).unwrap();
        let back = LauncherSelection::from_json(&sel.to_json()).unwrap();
        assert_eq!(sel, back);
        assert_eq!(sel.selection_hash(), back.selection_hash());
        assert_eq!(sel.selection_hash().len(), 64);
        // Hand-edited file with a MISSING id is refused, not smuggled.
        let bad = sel.to_json().replace("\"A1\"", "\"B4\"");
        assert!(LauncherSelection::from_json(&bad).is_err());
    }

    #[test]
    fn ram_estimate_is_honest_and_bounded() {
        let kernel = LauncherSelection::from_profile(LauncherProfile::KernelOnly).unwrap();
        assert!((kernel.summary().est_idle_ram_mb - KERNEL_BASE_MB).abs() < 1e-9);
        let everything = LauncherSelection::from_profile(LauncherProfile::Everything).unwrap();
        let est = everything.summary().est_idle_ram_mb;
        assert!((est - FULL_BINARY_MB).abs() < 0.01, "everything ≈ measured full: {est}");
        assert!(everything.summary().honest_note.contains("small"));
    }

    #[test]
    fn tool_and_solver_gates_refuse_by_name() {
        let kernel = LauncherSelection::from_profile(LauncherProfile::KernelOnly).unwrap();
        // Kernel tools always pass; gated tools refuse naming module+remedy.
        kernel.check_tool_enabled("run.status").unwrap();
        kernel.check_tool_enabled("run.submit").unwrap();
        let err = kernel.check_tool_enabled("cfd.lbm_external").unwrap_err();
        assert!(err.contains("C11") && err.contains("S4") || err.contains("GPU LBM"), "{err}");
        assert!(err.contains("Kernel only"), "{err}");
        // Extension tools are not in the built-in table (G6 gates at merge).
        kernel.check_tool_enabled("user.my_mod_tool").unwrap();
        assert_eq!(module_for_mcp_tool("ext.load"), Some("G6"));
        assert_eq!(module_for_mcp_tool("vcs.log"), Some("G7"));
        // Solver gate: panel needs C1.
        let err = kernel
            .check_solver_enabled(&crate::scene::SolverChoice::Panel2d)
            .unwrap_err();
        assert!(err.contains("C1") && err.contains("panel_2d"), "{err}");
        let everything = LauncherSelection::from_profile(LauncherProfile::Everything).unwrap();
        everything.check_tool_enabled("cfd.lbm_external").unwrap();
        everything
            .check_solver_enabled(&crate::scene::SolverChoice::Panel2d)
            .unwrap();
        // Every mapped module id is a real registry id.
        for tool in [
            "script.run", "design.study", "vehicle.build", "cad.validate", "vlm.avl",
            "cfd.rans_unstructured", "multiphysics.emag", "opt.doe_nsga2", "cad.mates",
        ] {
            assert!(module_by_id(module_for_mcp_tool(tool).unwrap()).is_some(), "{tool}");
        }
    }

    #[test]
    fn agent_proposal_needs_human_approval() {
        let proposed = LauncherSelection::from_profile(LauncherProfile::Rocketry).unwrap();
        let mut proposal = LauncherProposal::new(proposed.clone(), "rocket build requested");
        assert_eq!(proposal.state, ProposalState::Pending);
        assert_eq!(proposal.approve(), Some(proposed));
        assert_eq!(proposal.approve(), None, "double approval is refused");
        let mut rejected = LauncherProposal::new(
            LauncherSelection::from_profile(LauncherProfile::Drones).unwrap(),
            "no",
        );
        rejected.reject();
        assert_eq!(rejected.approve(), None);
    }
}
