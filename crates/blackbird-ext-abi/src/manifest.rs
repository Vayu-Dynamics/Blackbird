// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! The `extension.json` schema, the capability vocabulary and the
//! provenance record a run writes back.
//!
//! One manifest describes one extension: which backend runs it, which
//! capabilities it provides, and which files it pins. A capability is
//! addressed as `<kind>:<id>` — `solver:builtin.vlm`,
//! `solver:user.plasma_vlm` — and that address is what an `override` or a
//! `wrap` names as its target.
//!
//! # Namespaces
//!
//! A capability id must contain a `.`. The part before the first `.` is
//! its namespace: `builtin.*` is reserved for the first-party solvers,
//! builders and tools that ship in this workspace, and a user or agent
//! mod namespaces itself (`user.*`, `acme.*`, `my-lab.*`). The rule is
//! enforced because it is the only thing that keeps two independent mods
//! from claiming the same id by accident, and because it lets a reader
//! tell at a glance whether a coefficient came from the fixed core.

use serde::{Deserialize, Serialize};

/// The `extension.json` schema this host reads.
pub const EXT_SCHEMA_VERSION: &str = "0.1.0";

/// The C ABI this host speaks. A `.dll` or `.wasm` module that reports a
/// different number is refused rather than called: a vtable is a struct of
/// pointers and calling through the wrong layout is undefined behaviour,
/// not a bad value.
pub const EXT_ABI_VERSION: u32 = 1;

/// Core invariants no extension may `override` or `wrap`.
///
/// Each entry is a preflight blocker code, a core budget, or a core
/// contract. They are sealed because the honesty of every number in the
/// repository rests on them: if a mod could soften `bad_reynolds` or
/// raise the 5,000 MB VRAM ceiling, a green gate would stop meaning
/// anything. Additions and edits *around* them are welcome — a mod may add
/// a solver, wrap the VLM's incidence, or contribute a preflight
/// *warning*; it may not remove the check.
pub const SEALED_TARGETS: &[&str] = &[
    // Preflight blockers (blackbird-core::preflight).
    "bad_reynolds",
    "bad_mach",
    "bad_alpha",
    "bad_ncrit",
    "bad_terrain",
    "bad_wind",
    // Core structural rules.
    "deny_unknown_fields",
    "non_finite",
    "receipt_hash",
    "verify_core",
    // The whole core preflight pass. Overriding it would replace every
    // check at once, which is the same as deleting them.
    "builtin.core",
    // Hardware governor (blackbird-core::governor).
    "vram_budget",
    "governor",
    // Version-store integrity (blackbird-vcs): every read verifies the
    // object's SHA-256 and `fsck` walks all refs. An extension may render a
    // diff or wrap a commit, but may not replace the hash check.
    "vcs.hash_verification",
    "vcs.object_store",
    "vcs.fsck",
    "builtin.integrity",
];

/// Where an extension's code lives.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BackendKind {
    /// Compiled into the host binary; ships with this workspace.
    Builtin,
    /// A JSON asset pack: material records, reference tables, `UiSpec`,
    /// `ColorMap` LUTs, and `.wgsl` kernels validated at load time.
    Declarative,
    /// A sandboxed `blackbird-script` Rune program (`.rn`).
    Rune,
    /// A WASM module (`.wasm`), interpreted by `wasmi` by default.
    Wasm,
    /// A native shared library (`.dll` / `.so` / `.dylib`).
    Native,
    /// A child process speaking `blackbird-ext-proc/1` JSON-RPC on stdio.
    Process,
}

impl BackendKind {
    pub fn as_str(&self) -> &'static str {
        match self {
            BackendKind::Builtin => "builtin",
            BackendKind::Declarative => "declarative",
            BackendKind::Rune => "rune",
            BackendKind::Wasm => "wasm",
            BackendKind::Native => "native",
            BackendKind::Process => "process",
        }
    }

    pub fn parse(s: &str) -> Result<Self, ExtError> {
        match s {
            "builtin" => Ok(BackendKind::Builtin),
            "declarative" => Ok(BackendKind::Declarative),
            "rune" => Ok(BackendKind::Rune),
            "wasm" => Ok(BackendKind::Wasm),
            "native" => Ok(BackendKind::Native),
            "process" => Ok(BackendKind::Process),
            other => Err(ExtError::BadManifest {
                path: "<manifest>".to_string(),
                reason: format!(
                    "backend `{other}`: expected one of builtin, declarative, rune, wasm, native, process"
                ),
            }),
        }
    }
}

/// What a capability does to its target. There is no fourth variant.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CapabilityMode {
    /// Introduce a new id. Nothing is replaced.
    Add,
    /// Replace the active implementation of `target`, keeping it underneath
    /// so `unload` restores it exactly.
    Override,
    /// Run `before` -> `inner` -> `after` around `target`.
    Wrap,
}

impl CapabilityMode {
    pub fn as_str(&self) -> &'static str {
        match self {
            CapabilityMode::Add => "add",
            CapabilityMode::Override => "override",
            CapabilityMode::Wrap => "wrap",
        }
    }

    /// Parses a mode, refusing `delete` and friends by name.
    ///
    /// This is the one place a removal could enter the system, so the
    /// refusal lives here and is explicit rather than a serde "unknown
    /// variant" that a reader has to decode.
    pub fn parse(s: &str) -> Result<Self, ExtError> {
        match s {
            "add" => Ok(CapabilityMode::Add),
            "override" => Ok(CapabilityMode::Override),
            "wrap" => Ok(CapabilityMode::Wrap),
            other => Err(ExtError::UnsupportedMode {
                mode: other.to_string(),
            }),
        }
    }

    /// `true` for the modes that replace or surround an existing
    /// implementation — the ones that make a run `MODDED`.
    pub fn is_edit(&self) -> bool {
        !matches!(self, CapabilityMode::Add)
    }
}

/// The universal capability matrix: every layer an extension can reach.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CapabilityKind {
    /// Preflight checks and warnings (`blackbird-core::preflight`).
    Preflight,
    /// Scene reading/writing for a custom schema.
    SceneCodec,
    /// A whole solver, selectable from a scene as
    /// `{"kind": "extension", "extension": "<id>"}`.
    Solver,
    /// A physics closure *inside* a solver (`IblTransitionHook`,
    /// `StationIncidenceHook`, `TurbulenceClosureHook`, `WallLawHook`, ...).
    SolverClosure,
    /// A time-marching `LiveStepper` for the live viewport.
    LiveStepper,
    /// A parametric body builder returning raw triangles.
    CadBuilder,
    /// A file-format mesh importer returning raw triangles.
    MeshImporter,
    /// A `.wgsl` compute kernel with dispatch bindings.
    GpuKernel,
    /// Material records, reference data, colour maps.
    AssetPack,
    /// A weather / terrain / telemetry connector.
    DataConnector,
    /// An MCP tool, exposed as `ext.<mod_id>.<tool>`.
    McpTool,
    /// A CLI subcommand.
    CliCommand,
    /// A declarative UI panel.
    UiPanel,
    /// A 3D `DisplayPart` / ribbon / scalar overlay.
    ViewportOverlay,
    /// A `blackbird verify` group.
    VerifyGate,
    /// A versioning operation (diff renderer, commit wrapper). Hash
    /// verification (`vcs:builtin.integrity`) is sealed and may not be
    /// overridden or wrapped.
    Vcs,
}

impl CapabilityKind {
    pub fn as_str(&self) -> &'static str {
        match self {
            CapabilityKind::Preflight => "preflight",
            CapabilityKind::SceneCodec => "scene_codec",
            CapabilityKind::Solver => "solver",
            CapabilityKind::SolverClosure => "solver_closure",
            CapabilityKind::LiveStepper => "live_stepper",
            CapabilityKind::CadBuilder => "cad_builder",
            CapabilityKind::MeshImporter => "mesh_importer",
            CapabilityKind::GpuKernel => "gpu_kernel",
            CapabilityKind::AssetPack => "asset_pack",
            CapabilityKind::DataConnector => "data_connector",
            CapabilityKind::McpTool => "mcp_tool",
            CapabilityKind::CliCommand => "cli_command",
            CapabilityKind::UiPanel => "ui_panel",
            CapabilityKind::ViewportOverlay => "viewport_overlay",
            CapabilityKind::VerifyGate => "verify_gate",
            CapabilityKind::Vcs => "vcs",
        }
    }

    pub fn parse(s: &str) -> Result<Self, ExtError> {
        for kind in ALL_CAPABILITY_KINDS {
            if kind.as_str() == s {
                return Ok(kind);
            }
        }
        Err(ExtError::UnknownCapabilityKind {
            kind: s.to_string(),
            expected: ALL_CAPABILITY_KINDS
                .iter()
                .map(|k| k.as_str())
                .collect::<Vec<_>>()
                .join(", "),
        })
    }
}

/// Every kind, in matrix order. `CapabilityKind::parse` walks this, so a
/// new kind is added in one place.
pub const ALL_CAPABILITY_KINDS: [CapabilityKind; 16] = [
    CapabilityKind::Preflight,
    CapabilityKind::SceneCodec,
    CapabilityKind::Solver,
    CapabilityKind::SolverClosure,
    CapabilityKind::LiveStepper,
    CapabilityKind::CadBuilder,
    CapabilityKind::MeshImporter,
    CapabilityKind::GpuKernel,
    CapabilityKind::AssetPack,
    CapabilityKind::DataConnector,
    CapabilityKind::McpTool,
    CapabilityKind::CliCommand,
    CapabilityKind::UiPanel,
    CapabilityKind::ViewportOverlay,
    CapabilityKind::VerifyGate,
    CapabilityKind::Vcs,
];

/// Formats a capability address: `solver:builtin.vlm`.
pub fn capability_address(kind: CapabilityKind, id: &str) -> String {
    format!("{}:{}", kind.as_str(), id)
}

/// Splits `solver:builtin.vlm` into its kind and id.
pub fn parse_capability_address(address: &str) -> Result<(CapabilityKind, String), ExtError> {
    let (kind, id) = address.split_once(':').ok_or_else(|| ExtError::BadAddress {
        address: address.to_string(),
        reason: "expected `<kind>:<namespace.id>`, for example `solver:user.plasma_vlm`"
            .to_string(),
    })?;
    if id.is_empty() {
        return Err(ExtError::BadAddress {
            address: address.to_string(),
            reason: "the id after `:` is empty".to_string(),
        });
    }
    Ok((CapabilityKind::parse(kind)?, id.to_string()))
}

/// Refuses an `override`/`wrap` whose target is a sealed core invariant.
///
/// Called by manifest validation *and* by the registry's install path, so
/// a hand-built manifest cannot slip past the check by skipping
/// [`ExtensionManifest::validate`].
pub fn sealed_target_check(
    ext_id: &str,
    mode: CapabilityMode,
    target: &str,
) -> Result<(), ExtError> {
    if !mode.is_edit() {
        return Ok(());
    }
    if !crate::is_sealed_target(target) {
        return Ok(());
    }
    // One authority decides what is sealed (`crate::is_sealed_target`); this
    // function only turns that answer into the message a manifest author
    // needs. It used to keep its own copy of the match, which meant a prefix
    // rule added to one would be silently missing from the other.
    let core = target.split_once(':').map_or(target, |(_, rest)| rest);
    let named = SEALED_TARGETS
        .iter()
        .find(|s| **s == core || **s == target)
        .copied()
        .unwrap_or(core);
    Err(ExtError::SealedTarget {
        ext: ext_id.to_string(),
        target: target.to_string(),
        mode: mode.as_str().to_string(),
        reason: format!(
            "`{named}` is a sealed core invariant: extensions may add capabilities and edit \
             around core behaviour, but a core safety check, budget or receipt contract \
             cannot be replaced (AGENTS.md §4, Mods.md §2.2)"
        ),
    })
}

/// Characters an extension or capability id may use.
///
/// An id is a namespace and a name joined by `.` (`user.plasma_vlm`). It is
/// also used as a directory name, an MCP tool suffix and a receipt key, so
/// whitespace, path separators, non-ASCII characters and other punctuation
/// are refused here rather than becoming a surprise in one of those places.
pub(crate) fn id_chars_error(id: &str) -> Option<String> {
    if id.chars().any(|c| c.is_whitespace()) {
        return Some("contains whitespace".to_string());
    }
    if id.contains('/') || id.contains('\\') {
        return Some("contains a path separator (`/` or `\\`)".to_string());
    }
    if let Some(ch) = id.chars().find(|c| !c.is_ascii()) {
        return Some(format!(
            "contains non-ASCII character `{ch}`: ids are ASCII so a path, tool name and \
             receipt key agree everywhere"
        ));
    }
    if let Some(ch) = id
        .chars()
        .find(|c| !(c.is_ascii_alphanumeric() || matches!(c, '.' | '_' | '-')))
    {
        return Some(format!(
            "contains `{ch}`, which is not allowed in an id (use ASCII letters, digits, `.`, \
             `_` and `-`)"
        ));
    }
    if id.split('.').any(|segment| segment.is_empty()) {
        return Some(
            "has an empty namespace segment (a leading, trailing or doubled `.`)".to_string(),
        );
    }
    None
}

/// Checks that `path` is a plain relative path inside the extension directory.
///
/// Used for a manifest's `entry`, its `files[].path` pins and a declarative
/// kernel's `file`: each names something beside `extension.json`, never an
/// absolute path, a drive-qualified path or a `..` escape. Backslashes are
/// normalised so a Windows-style separator cannot bypass the check.
pub fn validate_relative_path(path: &str) -> Result<(), String> {
    if path.trim().is_empty() {
        return Err("path is empty".to_string());
    }
    if path.contains('\0') {
        return Err("path contains a NUL byte".to_string());
    }
    let normalized = path.replace('\\', "/");
    if normalized.starts_with('/') {
        return Err(format!(
            "`{path}` is an absolute path: it must name a file inside the extension directory"
        ));
    }
    if normalized.as_bytes().get(1) == Some(&b':') {
        return Err(format!(
            "`{path}` names a drive-qualified path: it must name a file inside the extension \
             directory"
        ));
    }
    if normalized.split('/').any(|segment| segment == "..") {
        return Err(format!(
            "`{path}` escapes the extension directory with `..`: it must name a file beside \
             `extension.json`"
        ));
    }
    if normalized.split('/').any(|segment| segment.is_empty()) {
        return Err(format!(
            "`{path}` has an empty path segment: it must name a file beside `extension.json`"
        ));
    }
    Ok(())
}

/// One capability an extension provides.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CapabilityDecl {
    pub kind: CapabilityKind,
    /// The capability's own id, namespaced: `user.plasma_vlm`.
    pub id: String,
    pub mode: CapabilityMode,
    /// Required for `override`/`wrap`, refused for `add`: the address of
    /// what is being edited (`solver:builtin.vlm`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target: Option<String>,
    /// Higher wins. Ties on one target are [`ExtError::AmbiguousOverride`].
    #[serde(default)]
    pub priority: i32,
    /// Exported symbol (native), function name (wasm/rune), asset key
    /// (declarative), or `None` for a whole-crate backend.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub entry: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
    /// JSON Schema for the arguments this capability accepts, used to
    /// validate MCP tool calls.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub params_schema: Option<serde_json::Value>,
}

impl CapabilityDecl {
    /// The address this capability answers at.
    pub fn address(&self) -> String {
        capability_address(self.kind, &self.id)
    }

    /// Refuses a malformed declaration, naming the field.
    pub fn validate(&self, ext_id: &str, index: usize) -> Result<(), ExtError> {
        let at = format!("capabilities[{index}]");
        if self.id.trim().is_empty() {
            return Err(ExtError::BadManifest {
                path: "<manifest>".to_string(),
                reason: format!("{at}.id is empty"),
            });
        }
        if !self.id.contains('.') {
            return Err(ExtError::BadManifest {
                path: "<manifest>".to_string(),
                reason: format!(
                    "{at}.id `{}` is not namespaced: build it as `<namespace>.<name>` \
                     (`builtin.*` is reserved for first-party capabilities)",
                    self.id
                ),
            });
        }
        if let Some(reason) = id_chars_error(&self.id) {
            return Err(ExtError::BadManifest {
                path: "<manifest>".to_string(),
                reason: format!("{at}.id `{}` {reason}", self.id),
            });
        }
        // An `entry` names the exported symbol (native),
        // function (wasm/rune) or asset key (declarative) the
        // declaration answers through, and an absent entry
        // means a whole-crate backend. A blank entry names
        // none of those, so it would pass validate only to
        // fail later at load/invoke lookup; refuse it by name
        // here, mirroring the blank manifest name/version
        // refusals. A named entry stays legal.
        if let Some(entry) = &self.entry {
            if entry.trim().is_empty() {
                return Err(ExtError::BadManifest {
                    path: "<manifest>".to_string(),
                    reason: format!(
                        "{at}.entry is blank: name the exported symbol, \
                         function or asset key this capability answers \
                         through, or omit `entry` for a whole-crate backend"
                    ),
                });
            }
        }
        // A `description` is the human-facing text shown for
        // the capability (for an MCP tool it becomes the tool
        // description); an absent description lets the host
        // fall back to a generated one. A blank description
        // names nothing yet suppresses that fallback, so it
        // would pass validate only to surface as an empty
        // description downstream; refuse it by name here,
        // mirroring the blank entry refusal above. Applies to
        // every kind. A named description stays legal.
        if let Some(description) = &self.description {
            if description.trim().is_empty() {
                return Err(ExtError::BadManifest {
                    path: "<manifest>".to_string(),
                    reason: format!(
                        "{at}.description is blank: name what this capability \
                         does, or omit `description` to use the generated \
                         fallback"
                    ),
                });
            }
        }
        match (self.mode, &self.target) {
            (CapabilityMode::Add, Some(t)) => {
                return Err(ExtError::BadManifest {
                    path: "<manifest>".to_string(),
                    reason: format!(
                        "{at}: mode `add` creates `{}` and must not name a target (found `{t}`) \
                         — use `override` or `wrap` to edit an existing capability",
                        self.address()
                    ),
                })
            }
            (CapabilityMode::Add, None) => {}
            (_, None) => {
                return Err(ExtError::BadManifest {
                    path: "<manifest>".to_string(),
                    reason: format!(
                        "{at}: mode `{}` needs a `target` address, for example \
                         `solver:builtin.vlm`",
                        self.mode.as_str()
                    ),
                })
            }
            (_, Some(t)) => {
                let (target_kind, target_id) = parse_capability_address(t)?;
                sealed_target_check(ext_id, self.mode, t)?;
                // An override/wrap edits a capability of its own
                // kind; a target naming a different kind can never
                // take effect as declared. The sealed check above
                // runs first, so a cross-kind sealed target still
                // refuses as sealed, not as a kind mismatch.
                if target_kind != self.kind {
                    return Err(ExtError::BadManifest {
                        path: "<manifest>".to_string(),
                        reason: format!(
                            "{at}.kind is `{}` but {at}.target `{t}` is a `{}` \
                             capability: mode `{}` edits a capability of its own \
                             kind — set {at}.kind to `{}` or point {at}.target \
                             at a `{}:...` address",
                            self.kind.as_str(),
                            target_kind.as_str(),
                            self.mode.as_str(),
                            target_kind.as_str(),
                            self.kind.as_str()
                        ),
                    });
                }
                // The target id must be a well-formed namespaced
                // id under the same character rules as a
                // declaration id: a target without a `.`, with an
                // empty segment, whitespace or a path separator
                // can never name a registered capability. The
                // sealed and kind checks above run first, so a
                // sealed target whose id has no `.`
                // (`preflight:bad_reynolds`) still refuses as
                // sealed, not as a malformed id.
                if !target_id.contains('.') {
                    return Err(ExtError::BadManifest {
                        path: "<manifest>".to_string(),
                        reason: format!(
                            "{at}.target `{t}` is not a well-formed capability \
                             address: the id `{target_id}` is not namespaced: build \
                             it as `<kind>:<namespace>.<name>`, for example \
                             `solver:builtin.vlm`"
                        ),
                    });
                }
                if let Some(reason) = id_chars_error(&target_id) {
                    return Err(ExtError::BadManifest {
                        path: "<manifest>".to_string(),
                        reason: format!(
                            "{at}.target `{t}` is not a well-formed capability \
                             address: the id `{target_id}` {reason}"
                        ),
                    });
                }
            }
        }
        // A params_schema is a JSON Schema object: argument
        // validation reads its `required`/`properties` keywords,
        // so a non-object schema (a boolean, string, number,
        // array or null) carries none of them and would
        // silently disable argument validation instead of
        // refusing. Refuse it by name; an absent schema and any
        // object schema stay legal on every kind.
        //
        // The host enforces only a JSON Schema subset of an
        // object schema — `required` keys must be present, a
        // property `type` must match, and
        // `additionalProperties: false` refuses undeclared keys —
        // and silently ignores a malformed keyword, so a typo'd
        // `required`/`properties`/`additionalProperties` would
        // disable the very check it declares. Refuse each
        // malformed keyword by name; descriptive keywords the
        // host does not enforce stay legal.
        //
        // The schema describes the argument object, so a root
        // `type` present and not exactly `object` is likewise
        // refused: the host never reads the root `type`, so
        // `{"type": "string"}` would silently claim the
        // arguments are not an object while object validation
        // ran anyway. An absent root `type` stays legal.
        //
        // With `additionalProperties: false` the schema is
        // closed, so a `required` argument missing from
        // `properties` can never be supplied: `required`
        // demands it and the closed schema refuses it as
        // undeclared, so every call fails contradictorily.
        // Refuse that combination by name; an undeclared
        // required argument under an open schema stays legal.
        //
        // A `required` entry that is empty or whitespace-only
        // likewise names no argument a caller can meaningfully
        // supply, so every call would fail demanding a blank
        // key instead of the intended argument. Refuse it by
        // name; named arguments stay legal.
        //
        // A `properties` key that is empty or whitespace-only
        // likewise declares no argument a caller can
        // meaningfully supply, so the declared property can
        // never be the intended argument and, under a closed
        // schema, every real argument is refused as
        // undeclared. Refuse it by name; named properties
        // stay legal.
        if let Some(schema) = &self.params_schema {
            let kind_of = |value: &serde_json::Value| match value {
                serde_json::Value::Null => "null",
                serde_json::Value::Bool(_) => "boolean",
                serde_json::Value::Number(_) => "number",
                serde_json::Value::String(_) => "string",
                serde_json::Value::Array(_) => "array",
                serde_json::Value::Object(_) => "object",
            };
            let Some(schema) = schema.as_object() else {
                return Err(ExtError::BadManifest {
                    path: "<manifest>".to_string(),
                    reason: format!(
                        "{at}.params_schema must be a JSON object (found {}): \
                         a non-object schema carries no `required`/`properties` \
                         keywords, so it would silently disable argument \
                         validation — write it as an object, for example \
                         {{\"type\": \"object\", \"properties\": {{...}}}}, or omit \
                         params_schema",
                        kind_of(schema)
                    ),
                });
            };
            if let Some(ty) = schema.get("type") {
                if ty.as_str() != Some("object") {
                    let found = match ty.as_str() {
                        Some(name) => format!("`{name}`"),
                        None => kind_of(ty).to_string(),
                    };
                    return Err(ExtError::BadManifest {
                        path: "<manifest>".to_string(),
                        reason: format!(
                            "{at}.params_schema.type must be `object` \
                             (found {found}): params_schema describes the \
                             argument object and the host enforces only a \
                             JSON Schema subset (`required` keys, property \
                             `type`s, `additionalProperties: false`), so a \
                             non-object root `type` would be silently \
                             ignored while object validation ran anyway — \
                             write it as {{\"type\": \"object\", \
                             \"properties\": {{...}}}}, or omit `type`"
                        ),
                    });
                }
            }
            let mut required_names: Vec<&str> = Vec::new();
            if let Some(required) = schema.get("required") {
                let Some(entries) = required.as_array() else {
                    return Err(ExtError::BadManifest {
                        path: "<manifest>".to_string(),
                        reason: format!(
                            "{at}.params_schema.required must be an array of \
                             argument names (found {}): the host enforces only \
                             a JSON Schema subset (`required` keys, property \
                             `type`s, `additionalProperties: false`), so a \
                             non-array `required` would be silently ignored \
                             and disable required-argument validation — write \
                             it as an array, for example \
                             {{\"required\": [\"span_m\"]}}, or omit `required`",
                            kind_of(required)
                        ),
                    });
                };
                for entry in entries {
                    if let Some(name) = entry.as_str() {
                        if name.trim().is_empty() {
                            return Err(ExtError::BadManifest {
                                path: "<manifest>".to_string(),
                                reason: format!(
                                    "{at}.params_schema.required entries must \
                                     name an argument (found a blank name): \
                                     the host enforces only a JSON Schema \
                                     subset (`required` keys, property \
                                     `type`s, \
                                     `additionalProperties: false`), so a \
                                     blank entry would demand a blank \
                                     argument key no caller can \
                                     meaningfully supply — name the \
                                     intended argument, for example \
                                     {{\"required\": [\"span_m\"]}}, or drop \
                                     the blank entry"
                                ),
                            });
                        }
                        required_names.push(name);
                    }
                    if !entry.is_string() {
                        return Err(ExtError::BadManifest {
                            path: "<manifest>".to_string(),
                            reason: format!(
                                "{at}.params_schema.required entries must be \
                                 argument names (found {}): the host enforces \
                                 only a JSON Schema subset (`required` keys, \
                                 property `type`s, \
                                 `additionalProperties: false`), so a \
                                 non-string entry would be silently ignored \
                                 and disable required-argument validation — \
                                 name each required argument as a string, \
                                 for example {{\"required\": [\"span_m\"]}}",
                                kind_of(entry)
                            ),
                        });
                    }
                }
            }
            let mut property_names: Vec<&str> = Vec::new();
            if let Some(properties) = schema.get("properties") {
                let Some(properties) = properties.as_object() else {
                    return Err(ExtError::BadManifest {
                        path: "<manifest>".to_string(),
                        reason: format!(
                            "{at}.params_schema.properties must be a JSON \
                             object mapping argument names to schemas (found \
                             {}): the host enforces only a JSON Schema subset \
                             (`required` keys, property `type`s, \
                             `additionalProperties: false`), so a non-object \
                             `properties` would be silently ignored and \
                             disable property validation — write it as an \
                             object, for example {{\"properties\": \
                             {{\"span_m\": {{\"type\": \"number\"}}}}}}",
                            kind_of(properties)
                        ),
                    });
                };
                for (name, property) in properties {
                    if name.trim().is_empty() {
                        return Err(ExtError::BadManifest {
                            path: "<manifest>".to_string(),
                            reason: format!(
                                "{at}.params_schema.properties keys must \
                                 name an argument (found a blank name): \
                                 the host enforces only a JSON Schema \
                                 subset (`required` keys, property \
                                 `type`s, \
                                 `additionalProperties: false`), so a \
                                 blank property name declares no \
                                 argument a caller can meaningfully \
                                 supply and, under a closed schema, \
                                 every real argument would be refused \
                                 as undeclared — name the intended \
                                 argument, for example \
                                 {{\"properties\": {{\"span_m\": \
                                 {{\"type\": \"number\"}}}}}}, or drop \
                                 the blank property"
                            ),
                        });
                    }
                    property_names.push(name.as_str());
                    let Some(property) = property.as_object() else {
                        return Err(ExtError::BadManifest {
                            path: "<manifest>".to_string(),
                            reason: format!(
                                "{at}.params_schema.properties `{name}` must \
                                 be a JSON object schema (found {}): the host \
                                 enforces only a JSON Schema subset \
                                 (`required` keys, property `type`s, \
                                 `additionalProperties: false`), so a \
                                 non-object property schema would be \
                                 silently ignored and disable validation of \
                                 `{name}` — write it as an object, for \
                                 example {{\"properties\": {{\"{name}\": \
                                 {{\"type\": \"number\"}}}}}}",
                                kind_of(property)
                            ),
                        });
                    };
                    if let Some(ty) = property.get("type") {
                        let known = matches!(
                            ty.as_str(),
                            Some(
                                "number"
                                    | "integer"
                                    | "string"
                                    | "boolean"
                                    | "object"
                                    | "array"
                                    | "null"
                            )
                        );
                        if !known {
                            let found = match ty.as_str() {
                                Some(name) => format!("`{name}`"),
                                None => kind_of(ty).to_string(),
                            };
                            return Err(ExtError::BadManifest {
                                path: "<manifest>".to_string(),
                                reason: format!(
                                    "{at}.params_schema.properties `{name}` \
                                     `type` must be one of `number`, \
                                     `integer`, `string`, `boolean`, \
                                     `object`, `array` or `null` (found \
                                     {found}): the host enforces only a \
                                     JSON Schema subset (`required` keys, \
                                     property `type`s, \
                                     `additionalProperties: false`), so an \
                                     unknown `type` would be silently \
                                     ignored and disable validation of \
                                     `{name}`"
                                ),
                            });
                        }
                    }
                }
            }
            if let Some(additional) = schema.get("additionalProperties") {
                if additional.as_bool() == Some(false) {
                    if let Some(name) = required_names
                        .iter()
                        .find(|name| !property_names.contains(name))
                    {
                        return Err(ExtError::BadManifest {
                            path: "<manifest>".to_string(),
                            reason: format!(
                                "{at}.params_schema requires `{name}` but does \
                                 not declare it in `properties` while \
                                 `additionalProperties` is `false`: the closed \
                                 schema refuses `{name}` as undeclared while \
                                 `required` demands it, so no call can ever \
                                 supply it — declare `{name}` under \
                                 `properties`, drop it from `required`, or \
                                 omit `additionalProperties`"
                            ),
                        });
                    }
                }
                if !additional.is_boolean() {
                    return Err(ExtError::BadManifest {
                        path: "<manifest>".to_string(),
                        reason: format!(
                            "{at}.params_schema.additionalProperties must \
                             be a boolean (found {}): the host enforces \
                             only a JSON Schema subset (`required` keys, \
                             property `type`s, \
                             `additionalProperties: false`), so a \
                             non-boolean `additionalProperties` would be \
                             silently ignored and leave the schema open — \
                             write `false` to refuse undeclared \
                             arguments, or omit `additionalProperties`",
                            kind_of(additional)
                        ),
                    });
                }
            }
        }
        Ok(())
    }
}

/// A pinned file: `sha256` over the bytes, and their length.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ExtFilePin {
    /// Forward-slashed path relative to the extension directory.
    pub path: String,
    /// Lower-case hex SHA-256.
    pub sha256: String,
    #[serde(default)]
    pub size: u64,
}

/// One extension's `extension.json`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ExtensionManifest {
    #[serde(default = "default_schema_version")]
    pub schema_version: String,
    #[serde(default = "default_abi_version")]
    pub abi_version: u32,
    /// Globally unique, namespaced: `user.plasma_vlm`.
    pub id: String,
    pub name: String,
    pub version: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
    pub backend: BackendKind,
    /// Relative path to the module: `mod.dll`, `mod.wasm`, `mod.rn`,
    /// `pack.json`. `None` for a `builtin`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub entry: Option<String>,
    #[serde(default)]
    pub capabilities: Vec<CapabilityDecl>,
    /// WASM linear-memory ceiling handed to `StoreLimits`. The governor's
    /// own 5,000 MB VRAM ceiling is separate and sealed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub memory_budget_mb: Option<u64>,
    /// Ceiling on GPU buffers this extension may ask the governor for.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vram_budget_mb: Option<u64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub files: Vec<ExtFilePin>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub license: Option<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub authors: Vec<String>,
}

fn default_schema_version() -> String {
    EXT_SCHEMA_VERSION.to_string()
}

fn default_abi_version() -> u32 {
    EXT_ABI_VERSION
}

/// First duplicate object key in raw JSON text, as
/// `(key, line, column)` of the second occurrence (1-based, column of
/// the opening quote), or `None`.
///
/// `serde_json` keeps the last duplicate silently, so a hand-written
/// `extension.json`/`pack.json` can lose an entry with no error. This
/// scans the raw text — call it only after a successful parse, so the
/// input is known-valid JSON; anything unexpected bails to `None`
/// rather than guessing. Keys are compared decoded, so an escaped
/// spelling (`"k"` vs `"\u006b"`) still collides, while the same key
/// in different objects, and duplicate-looking text inside a string
/// value, do not.
pub fn duplicate_json_key(text: &str) -> Option<(String, usize, usize)> {
    enum Frame {
        Object(std::collections::HashSet<String>),
        Array,
    }
    let bytes = text.as_bytes();
    let mut stack: Vec<Frame> = Vec::new();
    let (mut line, mut col) = (1usize, 1usize);
    let mut i = 0usize;
    while i < bytes.len() {
        match bytes[i] {
            b'\n' => {
                line += 1;
                col = 1;
                i += 1;
            }
            b'{' => {
                stack.push(Frame::Object(std::collections::HashSet::new()));
                col += 1;
                i += 1;
            }
            b'[' => {
                stack.push(Frame::Array);
                col += 1;
                i += 1;
            }
            b'}' => {
                if !matches!(stack.pop(), Some(Frame::Object(_))) {
                    return None;
                }
                col += 1;
                i += 1;
            }
            b']' => {
                if !matches!(stack.pop(), Some(Frame::Array)) {
                    return None;
                }
                col += 1;
                i += 1;
            }
            b'"' => {
                let (key_line, key_col, start) = (line, col, i);
                i += 1;
                col += 1;
                loop {
                    match bytes.get(i) {
                        None => return None,
                        Some(b'\\') => {
                            i += 2;
                            col += 2;
                        }
                        Some(b'"') => {
                            i += 1;
                            col += 1;
                            break;
                        }
                        Some(_) => {
                            // Advance one UTF-8 character.
                            let ch_len = text[i..].chars().next()?.len_utf8();
                            i += ch_len;
                            col += 1;
                        }
                    }
                }
                // A string followed by `:` is an object key; any other
                // string is a value and cannot collide.
                let mut j = i;
                while matches!(bytes.get(j), Some(b' ' | b'\t' | b'\r' | b'\n')) {
                    j += 1;
                }
                if bytes.get(j) == Some(&b':') {
                    let key: String = serde_json::from_str(&text[start..i]).ok()?;
                    match stack.last_mut() {
                        Some(Frame::Object(keys)) => {
                            if !keys.insert(key.clone()) {
                                return Some((key, key_line, key_col));
                            }
                        }
                        _ => return None,
                    }
                }
            }
            _ => {
                let ch_len = text[i..].chars().next()?.len_utf8();
                i += ch_len;
                col += 1;
            }
        }
    }
    None
}

impl ExtensionManifest {
    /// Refuses anything the host could not load, naming the field and the
    /// fix. Never repairs.
    pub fn validate(&self) -> Result<(), ExtError> {
        let bad = |reason: String| ExtError::BadManifest {
            path: "<manifest>".to_string(),
            reason,
        };
        if self.schema_version != EXT_SCHEMA_VERSION {
            return Err(ExtError::BadManifest {
                path: "<manifest>".to_string(),
                reason: format!(
                    "schema_version `{}`: this host reads `{EXT_SCHEMA_VERSION}`",
                    self.schema_version
                ),
            });
        }
        if self.abi_version != EXT_ABI_VERSION {
            return Err(ExtError::AbiMismatch {
                ext: self.id.clone(),
                found: self.abi_version,
                expected: EXT_ABI_VERSION,
            });
        }
        if self.id.trim().is_empty() {
            return Err(bad("id is empty".to_string()));
        }
        if !self.id.contains('.') {
            return Err(bad(format!(
                "id `{}` is not namespaced: use `<namespace>.<name>` so two mods cannot \
                 claim the same id by accident (`builtin.*` is reserved)",
                self.id
            )));
        }
        if let Some(reason) = id_chars_error(&self.id) {
            return Err(bad(format!("id `{}` {reason}", self.id)));
        }
        // `builtin.*` is reserved for first-party manifests
        // compiled into the host: a non-builtin manifest claiming
        // it impersonates the fixed core (in a core-only build
        // there is no builtin slot to collide with, so even
        // `builtin.vlm` would install). Only the first segment
        // counts — `builtin2.*`/`mybuiltin.*` are other
        // namespaces.
        if self.backend != BackendKind::Builtin && self.id.split('.').next() == Some("builtin") {
            return Err(bad(format!(
                "id `{}` claims the reserved `builtin.*` namespace: only a `builtin` \
                 backend compiled into the host may use it — rename the extension under \
                 your own namespace, for example `user.*`",
                self.id
            )));
        }
        if self.name.trim().is_empty() {
            return Err(bad("name is empty".to_string()));
        }
        if self.version.trim().is_empty() {
            return Err(bad("version is empty".to_string()));
        }
        // The manifest `description` is the human-facing text
        // shown for the extension; an absent description is
        // the no-description form. A blank description names
        // nothing yet claims one is there, so it would pass
        // validate only to surface as an empty description
        // downstream; refuse it by name here, mirroring the
        // blank name/version refusals above. A named
        // description stays legal.
        if let Some(description) = &self.description {
            if description.trim().is_empty() {
                return Err(bad("description is blank: name what this extension does, \
                     or omit `description`"
                    .to_string()));
            }
        }
        // `authors` names who owns the extension for
        // attribution; an empty list is the no-author form
        // (the scaffold writes it when `--author` is unset and
        // refuses a blank author before writing anything). A
        // blank entry names nobody, so it would pass validate
        // while claiming an author who is not there; refuse
        // it by name here, mirroring the blank name/version
        // refusals above. Named authors stay legal.
        for (i, author) in self.authors.iter().enumerate() {
            if author.trim().is_empty() {
                return Err(bad(format!(
                    "authors[{i}] is blank: name the author who owns this \
                     extension, or drop the blank entry (an empty `authors` \
                     list is the no-author form)"
                )));
            }
        }
        // The manifest `license` names the terms the extension
        // ships under; an absent license is the no-license
        // form. A blank license names no terms yet claims some
        // are stated, so it would pass validate only to surface
        // as an empty license downstream; refuse it by name
        // here, mirroring the blank description refusal above.
        // Any non-blank license stays legal: validate does not
        // parse SPDX expressions.
        if let Some(license) = &self.license {
            if license.trim().is_empty() {
                return Err(bad("license is blank: name the license this extension \
                     ships under, or omit `license`"
                    .to_string()));
            }
        }
        let has_entry = self
            .entry
            .as_deref()
            .map(|e| !e.trim().is_empty())
            .unwrap_or(false);
        match self.backend {
            BackendKind::Builtin => {
                if self.entry.is_some() {
                    return Err(bad(
                        "a `builtin` extension is compiled in: drop `entry`, it has no file"
                            .to_string(),
                    ));
                }
            }
            _ => {
                if !has_entry {
                    return Err(bad(format!(
                        "backend `{}` needs `entry` naming its module file",
                        self.backend.as_str()
                    )));
                }
                if let Some(entry) = self.entry.as_deref() {
                    validate_relative_path(entry).map_err(|reason| {
                        bad(format!("entry `{entry}`: {reason}"))
                    })?;
                }
            }
        }
        if let Some(mb) = self.memory_budget_mb {
            if mb == 0 {
                return Err(bad(
                    "memory_budget_mb is 0: a backend with no memory cannot run — omit the \
                     field to take the default"
                        .to_string(),
                ));
            }
        }
        for (i, cap) in self.capabilities.iter().enumerate() {
            cap.validate(&self.id, i)?;
            // Same reservation for the declaration id, whatever
            // the mode: an override *target* may name
            // `solver:builtin.vlm` (editing a builtin is the
            // point), but the declaration itself must live under
            // the extension's own namespace.
            if self.backend != BackendKind::Builtin && cap.id.split('.').next() == Some("builtin") {
                return Err(bad(format!(
                    "capabilities[{i}].id `{}` claims the reserved `builtin.*` \
                     namespace: only a `builtin` backend compiled into the host may \
                     declare it — rename the capability under your own namespace, for \
                     example `user.*` (an override target may still name \
                     `solver:builtin.vlm`)",
                    cap.id
                )));
            }
            // A capability address (`kind:id`) must be unique
            // within one manifest, whatever the modes: two
            // declarations answering at the same address make
            // lookup/invoke by declaration id ambiguous (two
            // overrides of different targets under one id both
            // passed validate and install). The same id under a
            // different kind is a different address and stays
            // legal.
            if let Some(j) = self.capabilities[..i]
                .iter()
                .position(|earlier| earlier.address() == cap.address())
            {
                return Err(bad(format!(
                    "capabilities[{i}] duplicates capability address `{}` already \
                     declared at capabilities[{j}]: capability addresses must be \
                     unique within one manifest — rename one declaration (the \
                     same id under a different kind is a different address)",
                    cap.address()
                )));
            }
            if let Some(t) = &cap.target {
                if t == &cap.address() {
                    return Err(bad(format!(
                        "capabilities[{i}] targets its own address `{t}`: an override must \
                         name a *different* capability to edit"
                    )));
                }
            }
            // The address a declaration claims — its own address
            // for `add`, its target for `override`/`wrap` — must
            // be unique within one manifest: the host install
            // path refuses a second claim on one address from
            // the same manifest whatever the priorities, so two
            // edits of one target (or an `add` plus an edit of
            // the added address) passing validate only failed
            // later, at install, as a duplicate against itself.
            // Distinct claimed addresses stay legal, including
            // the same target id under a different kind.
            let claimed = |decl: &CapabilityDecl| -> String {
                match (&decl.mode, &decl.target) {
                    (CapabilityMode::Add, _) => decl.address(),
                    (_, Some(t)) => t.clone(),
                    // `cap.validate` above already refused an
                    // edit with no target; keep this total.
                    (_, None) => decl.address(),
                }
            };
            if let Some(j) = self.capabilities[..i]
                .iter()
                .position(|earlier| claimed(earlier) == claimed(cap))
            {
                return Err(bad(format!(
                    "capabilities[{i}] duplicates claimed capability address `{}` \
                     already claimed at capabilities[{j}]: one manifest may claim \
                     each capability address once (an `add` claims its own address, \
                     an `override`/`wrap` claims its target) — remove or retarget \
                     one declaration (distinct claimed addresses, including the \
                     same target id under a different kind, stay legal)",
                    claimed(cap)
                )));
            }
        }
        // A file pin path must be unique within one manifest:
        // two pins for the same path (identical, or worse with
        // conflicting sha256/size) make pin verification
        // ambiguous. The producer's `pin_file` replaces a
        // same-path pin and the builder dedups, so a duplicate
        // can only arrive hand-written. Only the spellings that
        // name the same file are folded together — backslash
        // separators and a leading `./`; case is not folded, so
        // a case-distinct path is a different pin.
        let pin_key = |path: &str| -> String {
            let mut key = path.replace('\\', "/");
            while let Some(rest) = key.strip_prefix("./") {
                key = rest.to_string();
            }
            key
        };
        for (i, f) in self.files.iter().enumerate() {
            if f.path.trim().is_empty() {
                return Err(bad(format!("files[{i}].path is empty")));
            }
            validate_relative_path(&f.path).map_err(|reason| {
                bad(format!("files[{i}].path `{}`: {reason}", f.path))
            })?;
            if f.sha256.len() != 64 || !f.sha256.chars().all(|c| c.is_ascii_hexdigit()) {
                return Err(bad(format!(
                    "files[{i}].sha256 is not 64 hex characters: pin the lower-case SHA-256 \
                     of the file's bytes"
                )));
            }
            if let Some(j) = self.files[..i]
                .iter()
                .position(|earlier| pin_key(&earlier.path) == pin_key(&f.path))
            {
                return Err(bad(format!(
                    "files[{i}] duplicates file pin `{}` already pinned at files[{j}]: \
                     file pin paths must be unique within one manifest — remove one pin \
                     (the producer replaces a same-path pin, so a duplicate can only be \
                     hand-written)",
                    pin_key(&f.path)
                )));
            }
        }
        Ok(())
    }

    /// Parses and validates in one step.
    pub fn from_json_str(text: &str, path: &str) -> Result<Self, ExtError> {
        // A UTF-8 byte-order mark is the one Windows mistake that produces a
        // message nobody can act on: `serde_json` sees the leading U+FEFF as a
        // non-whitespace character and reports `expected value at line 1
        // column 1`, which reads like an empty file. Name it instead, with
        // the fix.
        if text.starts_with('\u{feff}') {
            return Err(ExtError::BadManifest {
                path: path.to_string(),
                reason: "the file starts with a UTF-8 byte-order mark (U+FEFF), which JSON does \
                         not allow before the opening `{`; re-save it as UTF-8 *without* a BOM \
                         (PowerShell: `Set-Content -Encoding utf8NoBOM`, or \
                         `[System.IO.File]::WriteAllText($path, $text, (New-Object \
                         System.Text.UTF8Encoding($false)))`)"
                    .to_string(),
            });
        }
        // Pre-scan the modes so `"mode": "delete"` answers
        // `UnsupportedMode` naming the mode rather than a serde
        // "unknown variant" a reader has to decode.
        if let Ok(raw) = serde_json::from_str::<serde_json::Value>(text) {
            if let Some(caps) = raw.get("capabilities").and_then(|c| c.as_array()) {
                for cap in caps {
                    if let Some(mode) = cap.get("mode").and_then(|m| m.as_str()) {
                        CapabilityMode::parse(mode)?;
                    }
                }
            }
        }
        let manifest: ExtensionManifest =
            serde_json::from_str(text).map_err(|e| ExtError::BadManifest {
                path: path.to_string(),
                reason: e.to_string(),
            })?;
        if let Some((key, line, column)) = duplicate_json_key(text) {
            return Err(ExtError::BadManifest {
                path: path.to_string(),
                reason: format!(
                    "duplicate JSON key `{key}` at line {line}, column {column}: \
                     serde keeps only the last occurrence, so the earlier `{key}` \
                     would be silently dropped; keep exactly one `{key}` per object"
                ),
            });
        }
        manifest
            .validate()
            .map_err(|e| e.with_path(path))?;
        Ok(manifest)
    }

    /// The JSON an `extension.json` carries, pretty-printed.
    pub fn to_json_string(&self) -> Result<String, ExtError> {
        serde_json::to_string_pretty(self).map_err(|e| ExtError::BadManifest {
            path: "<manifest>".to_string(),
            reason: format!("could not serialize: {e}"),
        })
    }
}

/// One capability an extension applied during a run, as recorded in
/// [`AppliedExtension`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AppliedCapability {
    pub kind: CapabilityKind,
    /// The address that was acted on: for `add` the new id, for
    /// `override`/`wrap` the target.
    pub target: String,
    pub mode: CapabilityMode,
    pub priority: i32,
}

impl AppliedCapability {
    /// The `GateNote.gates_skipped` line this capability contributes.
    pub fn gate_note_line(&self, ext_id: &str) -> String {
        format!(
            "{}: `{}` {} `{}` — the core gates did not measure this run",
            crate::MODDED_MARKER,
            ext_id,
            self.mode.as_str(),
            self.target
        )
    }
}

/// Provenance for one extension that affected a run.
///
/// Written into `RunReceipt.extensions_applied`. Unmodded runs leave the
/// field empty and it is skipped when serializing, so a receipt from a
/// plain run stays byte-identical to the one written before this feature
/// existed.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AppliedExtension {
    pub id: String,
    pub version: String,
    /// Lower-case hex SHA-256 of the `extension.json` that was loaded.
    ///
    /// A version string is a claim and the hash is the bytes (the same rule
    /// [`blackbird_core::scene::SceneExtensionPin`] states for pins). Without
    /// it in the receipt, a run cannot be re-checked against the manifest it
    /// actually used: two `0.1.0` manifests are not the same file.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub manifest_sha256: Option<String>,
    pub backend: BackendKind,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub capabilities: Vec<AppliedCapability>,
}

impl AppliedExtension {
    /// `true` when this extension replaced or surrounded something, which
    /// is what makes a run `MODDED`.
    pub fn is_modding(&self) -> bool {
        self.capabilities.iter().any(|c| c.mode.is_edit())
    }
}

/// Everything the extension layer can refuse, each variant naming the
/// field, the extension and the fix.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum ExtError {
    #[error(
        "capability mode `{mode}` is not supported: extensions may `add`, `override` or \
         `wrap` a capability, and can never delete or unregister one (Mods.md §2.2)"
    )]
    UnsupportedMode { mode: String },

    #[error(
        "extension `{ext}` tries to {mode} sealed core target `{target}`: {reason}"
    )]
    SealedTarget {
        ext: String,
        target: String,
        mode: String,
        reason: String,
    },

    #[error(
        "`{target}` is edited at priority {priority} by both `{this}` and `{other}`: equal \
         priority on one target is ambiguous — give the two extensions different `priority` \
         values, or unload one"
    )]
    AmbiguousOverride {
        target: String,
        priority: i32,
        this: String,
        other: String,
    },

    #[error(
        "capability `{address}` is already provided by `{this}`, so `{other}` cannot add it: \
         ids are global per kind — rename this extension's capability"
    )]
    DuplicateCapability {
        address: String,
        this: String,
        other: String,
    },

    #[error("unknown capability kind `{kind}`: expected one of {expected}")]
    UnknownCapabilityKind { kind: String, expected: String },

    #[error(
        "extension `{ext}` is not loaded: the registry has no such id (loaded: {loaded})"
    )]
    NotFound { ext: String, loaded: String },

    #[error(
        "`{address}` has no implementation: nothing can {mode} it (registered: {registered})"
    )]
    NoTarget {
        address: String,
        mode: String,
        registered: String,
    },

    #[error("bad capability address `{address}`: {reason}")]
    BadAddress { address: String, reason: String },

    #[error("manifest `{path}`: {reason}")]
    BadManifest { path: String, reason: String },

    #[error(
        "extension `{ext}` declares ABI {found} but this host speaks ABI {expected}: rebuild \
         the extension against this host's `blackbird-ext-abi`"
    )]
    AbiMismatch {
        ext: String,
        found: u32,
        expected: u32,
    },
}

impl ExtError {
    /// Attaches a manifest path to a validation refusal raised without one.
    pub fn with_path(self, path: &str) -> Self {
        match self {
            ExtError::BadManifest { reason, .. } => ExtError::BadManifest {
                path: path.to_string(),
                reason,
            },
            other => other,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    // `is_sealed_target` lives at the crate root, beside `SEALED_TARGETS`.
    use crate::is_sealed_target;

    fn manifest_with(caps: Vec<CapabilityDecl>) -> ExtensionManifest {
        ExtensionManifest {
            schema_version: EXT_SCHEMA_VERSION.to_string(),
            abi_version: EXT_ABI_VERSION,
            id: "user.test".to_string(),
            name: "Test".to_string(),
            version: "0.1.0".to_string(),
            description: None,
            backend: BackendKind::Declarative,
            entry: Some("pack.json".to_string()),
            capabilities: caps,
            memory_budget_mb: None,
            vram_budget_mb: None,
            files: Vec::new(),
            license: Some("MIT OR Apache-2.0".to_string()),
            authors: Vec::new(),
        }
    }

    fn cap_add(id: &str) -> CapabilityDecl {
        CapabilityDecl {
            kind: CapabilityKind::Solver,
            id: id.to_string(),
            mode: CapabilityMode::Add,
            target: None,
            priority: 0,
            entry: None,
            description: None,
            params_schema: None,
        }
    }

    fn cap_edit(id: &str, mode: CapabilityMode, target: &str) -> CapabilityDecl {
        CapabilityDecl {
            kind: CapabilityKind::Solver,
            id: id.to_string(),
            mode,
            target: Some(target.to_string()),
            priority: 10,
            entry: None,
            description: None,
            params_schema: None,
        }
    }

    /// Gate (Mods.md §5.2): a `delete` mode is refused by name, and the
    /// message says extensions may add or edit but never remove.
    #[test]
    fn a_delete_mode_is_refused_by_name() {
        let err = CapabilityMode::parse("delete").unwrap_err();
        let text = err.to_string();
        assert!(text.contains("`delete`"), "{text}");
        assert!(text.contains("never delete"), "{text}");
        assert!(ExtError::UnsupportedMode {
            mode: "delete".to_string()
        } == err);
        for alias in ["remove", "unregister", "Unload", ""] {
            assert!(
                CapabilityMode::parse(alias).is_err(),
                "`{alias}` must not parse as a mode"
            );
        }
    }

    /// Gate (Mods.md §5.2): every sealed core invariant is refused, in all
    /// three spellings (`code`, `kind:code`, `sealed:code`).
    #[test]
    fn every_sealed_invariant_refuses_an_override_and_a_wrap() {
        for sealed in SEALED_TARGETS {
            for mode in [CapabilityMode::Override, CapabilityMode::Wrap] {
                for spelling in [
                    sealed.to_string(),
                    format!("preflight:{sealed}"),
                    format!("sealed:{sealed}"),
                ] {
                    let err = sealed_target_check("user.test", mode, &spelling)
                        .expect_err(&format!("{mode:?} on `{spelling}` must be refused"));
                    assert!(matches!(err, ExtError::SealedTarget { .. }), "{err}");
                    assert!(err.to_string().contains("sealed core invariant"), "{err}");
                }
            }
        }
        // Adding is never sealed: the whole point is that new capabilities
        // are welcome.
        for sealed in SEALED_TARGETS {
            sealed_target_check("user.test", CapabilityMode::Add, sealed)
                .expect("add is never refused as sealed");
        }
        // A capability that merely mentions a sealed name in its namespace
        // is not sealed itself.
        sealed_target_check("user.test", CapabilityMode::Override, "solver:user.bad_reynolds_vlm")
            .expect("a namespaced id is not a sealed target");
        assert!(is_sealed_target("bad_reynolds"));
        assert!(is_sealed_target("governor"));
        assert!(!is_sealed_target("solver:builtin.vlm"));
    }

    #[test]
    fn a_manifest_round_trips_and_a_bad_one_names_its_field() {
        let m = manifest_with(vec![cap_add("user.plasma_vlm")]);
        m.validate().expect("a well-formed manifest validates");
        let text = m.to_json_string().unwrap();
        let back = ExtensionManifest::from_json_str(&text, "extension.json").unwrap();
        assert_eq!(m, back);

        let mut bad = m.clone();
        bad.capabilities[0].id = "plasma_vlm".to_string();
        let err = bad.validate().unwrap_err().to_string();
        assert!(err.contains("not namespaced"), "{err}");

        let mut bad = m.clone();
        bad.capabilities[0].target = Some("solver:builtin.vlm".to_string());
        let err = bad.validate().unwrap_err().to_string();
        assert!(err.contains("must not name a target"), "{err}");

        let mut bad = m.clone();
        bad.capabilities[0] = cap_edit("user.x", CapabilityMode::Override, "solver:builtin.vlm");
        bad.capabilities[0].target = None;
        let err = bad.validate().unwrap_err().to_string();
        assert!(err.contains("needs a `target`"), "{err}");

        let mut bad = m.clone();
        bad.abi_version = 7;
        assert!(matches!(bad.validate(), Err(ExtError::AbiMismatch { .. })));

        let mut bad = m.clone();
        bad.backend = BackendKind::Rune;
        bad.entry = None;
        let err = bad.validate().unwrap_err().to_string();
        assert!(err.contains("needs `entry`"), "{err}");
    }

    /// The `delete` refusal also fires when the mode arrives as JSON text,
    /// which is the path a hand-written `extension.json` takes.
    #[test]
    fn a_manifest_json_with_a_delete_mode_is_refused_before_schema_parsing() {
        let text = r#"{
            "id": "user.test",
            "name": "Test",
            "version": "0.1.0",
            "backend": "declarative",
            "entry": "pack.json",
            "capabilities": [
                {"kind": "solver", "id": "user.test.gone", "mode": "delete"}
            ]
        }"#;
        let err = ExtensionManifest::from_json_str(text, "extension.json").unwrap_err();
        assert!(matches!(err, ExtError::UnsupportedMode { .. }), "{err}");
    }

    #[test]
    fn a_sealed_target_in_manifest_json_is_refused() {
        let text = r#"{
            "id": "user.test",
            "name": "Test",
            "version": "0.1.0",
            "backend": "declarative",
            "entry": "pack.json",
            "capabilities": [
                {"kind": "preflight", "id": "user.test.lax",
                 "mode": "override", "target": "preflight:bad_reynolds"}
            ]
        }"#;
        let err = ExtensionManifest::from_json_str(text, "extension.json").unwrap_err();
        assert!(matches!(err, ExtError::SealedTarget { .. }), "{err}");
        assert!(err.to_string().contains("bad_reynolds"), "{err}");
    }

    #[test]
    fn a_manifest_with_a_byte_order_mark_is_refused_by_name_not_by_column() {
        // A BOM is a valid UTF-8 character and an invalid JSON prefix, so
        // `serde_json` reports `expected value at line 1 column 1`, which reads
        // like an empty file. The refusal has to name the BOM and the fix.
        let text = format!(
            "\u{feff}{}",
            r#"{"id": "user.test", "name": "Test", "version": "0.1.0",
                "backend": "rune", "entry": "mod.rn",
                "capabilities": [{"kind": "solver", "id": "user.test.main", "mode": "add"}]}"#
        );
        let err = ExtensionManifest::from_json_str(&text, "extension.json").unwrap_err();
        let message = err.to_string();
        assert!(
            message.contains("byte-order mark"),
            "the refusal must name the BOM: {message}"
        );
        assert!(
            !message.contains("line 1 column 1"),
            "the raw serde message is the bug this exists to replace: {message}"
        );
        assert!(
            message.contains("utf8NoBOM") || message.contains("without* a BOM"),
            "the refusal must name the fix: {message}"
        );
        // The same bytes without the mark parse, so the check is about the
        // mark and not about the fixture being wrong.
        let clean = text.trim_start_matches('\u{feff}');
        ExtensionManifest::from_json_str(clean, "extension.json")
            .expect("the same manifest without a BOM must parse");
    }

    #[test]
    fn addresses_round_trip_and_bad_ones_are_named() {
        for kind in ALL_CAPABILITY_KINDS {
            let addr = capability_address(kind, "user.thing");
            let (k, id) = parse_capability_address(&addr).unwrap();
            assert_eq!(k, kind);
            assert_eq!(id, "user.thing");
        }
        assert!(parse_capability_address("solver").is_err());
        assert!(parse_capability_address("solver:").is_err());
        assert!(parse_capability_address("nonsense:user.x").is_err());
        let err = parse_capability_address("nonsense:user.x")
            .unwrap_err()
            .to_string();
        assert!(err.contains("solver"), "the message lists the kinds: {err}");
    }

    /// A capability address (`kind:id`) must be unique within one
    /// manifest, whatever the modes: two declarations answering at
    /// the same address make lookup/invoke by declaration id
    /// ambiguous (two overrides of different targets under one id
    /// both passed validate and install). The same id under a
    /// different kind is a different address and stays legal.
    #[test]
    fn duplicate_capability_addresses_in_one_manifest_are_refused() {
        // add + add at the same address.
        let m = manifest_with(vec![cap_add("user.dup"), cap_add("user.dup")]);
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("solver:user.dup"), "{err}");
        assert!(err.contains("capabilities[0]"), "{err}");
        assert!(err.contains("capabilities[1]"), "{err}");

        // override + override: same declaration id, different
        // targets — still one address, still ambiguous.
        let m = manifest_with(vec![
            cap_edit("user.dup", CapabilityMode::Override, "solver:builtin.vlm"),
            cap_edit("user.dup", CapabilityMode::Override, "solver:builtin.panel"),
        ]);
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("solver:user.dup"), "{err}");
        assert!(err.contains("capabilities[0]"), "{err}");
        assert!(err.contains("capabilities[1]"), "{err}");

        // add + override at the same address.
        let m = manifest_with(vec![
            cap_add("user.dup"),
            cap_edit("user.dup", CapabilityMode::Override, "solver:builtin.vlm"),
        ]);
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("solver:user.dup"), "{err}");

        // Same id under a different kind is a different address.
        let mut other_kind = cap_add("user.dup");
        other_kind.kind = CapabilityKind::AssetPack;
        let m = manifest_with(vec![cap_add("user.dup"), other_kind]);
        m.validate()
            .expect("same id under different kinds must validate");

        // The JSON path (a hand-written extension.json) refuses too.
        let m = manifest_with(vec![cap_add("user.dup"), cap_add("user.dup")]);
        let text = m.to_json_string().unwrap();
        let err = ExtensionManifest::from_json_str(&text, "extension.json")
            .unwrap_err()
            .to_string();
        assert!(err.contains("solver:user.dup"), "{err}");
    }

    /// The address a declaration *claims* — its own address for
    /// `add`, its target for `override`/`wrap` — must be unique
    /// within one manifest: the host install path
    /// (`plan_install`) refuses a second claim on one address
    /// from the same manifest whatever the priorities, so two
    /// edits of one target (or an `add` plus an edit of the
    /// added address) passing validate only failed later, at
    /// install, as a duplicate against itself. Distinct claimed
    /// addresses stay legal, including the same target id under
    /// a different kind.
    #[test]
    fn duplicate_claimed_capability_addresses_in_one_manifest_are_refused() {
        // override + override of one target, distinct
        // declaration ids and priorities.
        let mut second = cap_edit(
            "user.second",
            CapabilityMode::Override,
            "solver:builtin.vlm",
        );
        second.priority = 20;
        let m = manifest_with(vec![
            cap_edit("user.first", CapabilityMode::Override, "solver:builtin.vlm"),
            second,
        ]);
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("solver:builtin.vlm"), "{err}");
        assert!(err.contains("capabilities[0]"), "{err}");
        assert!(err.contains("capabilities[1]"), "{err}");

        // override + wrap of one target.
        let m = manifest_with(vec![
            cap_edit("user.first", CapabilityMode::Override, "solver:builtin.vlm"),
            cap_edit("user.second", CapabilityMode::Wrap, "solver:builtin.vlm"),
        ]);
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("solver:builtin.vlm"), "{err}");
        assert!(err.contains("capabilities[1]"), "{err}");

        // add + override of the added address, and the same
        // pair in the other order.
        let m = manifest_with(vec![
            cap_add("user.x"),
            cap_edit("user.y", CapabilityMode::Override, "solver:user.x"),
        ]);
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("solver:user.x"), "{err}");
        assert!(err.contains("capabilities[1]"), "{err}");
        let m = manifest_with(vec![
            cap_edit("user.y", CapabilityMode::Wrap, "solver:user.x"),
            cap_add("user.x"),
        ]);
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("solver:user.x"), "{err}");
        assert!(err.contains("capabilities[1]"), "{err}");

        // Distinct claimed addresses stay legal: an add beside
        // an override of a builtin, and two edits of different
        // targets.
        let m = manifest_with(vec![
            cap_add("user.x"),
            cap_edit("user.y", CapabilityMode::Override, "solver:builtin.vlm"),
            cap_edit("user.z", CapabilityMode::Wrap, "solver:builtin.panel"),
        ]);
        m.validate()
            .expect("distinct claimed addresses must validate");

        // The same target id under a different kind is a
        // different claimed address.
        let mut other_kind = cap_edit(
            "user.pack",
            CapabilityMode::Override,
            "asset_pack:builtin.vlm",
        );
        other_kind.kind = CapabilityKind::AssetPack;
        let m = manifest_with(vec![
            cap_edit("user.first", CapabilityMode::Override, "solver:builtin.vlm"),
            other_kind,
        ]);
        m.validate()
            .expect("same target id under different kinds must validate");

        // The JSON path (a hand-written extension.json) refuses too.
        let m = manifest_with(vec![
            cap_edit("user.first", CapabilityMode::Override, "solver:builtin.vlm"),
            cap_edit("user.second", CapabilityMode::Wrap, "solver:builtin.vlm"),
        ]);
        let text = m.to_json_string().unwrap();
        let err = ExtensionManifest::from_json_str(&text, "extension.json")
            .unwrap_err()
            .to_string();
        assert!(err.contains("solver:builtin.vlm"), "{err}");
        assert!(err.contains("capabilities[1]"), "{err}");
    }

    /// A file pin path must be unique within one manifest: two
    /// pins for the same path (identical, or worse with
    /// conflicting sha256/size) make pin verification ambiguous
    /// — the producer's `pin_file` replaces a same-path pin and
    /// the builder dedups, so a duplicate can only arrive
    /// hand-written. `./` and backslash spellings name the same
    /// file and count as duplicates; case is not folded, so a
    /// case-distinct path is a different pin.
    #[test]
    fn duplicate_file_pins_in_one_manifest_are_refused() {
        fn pin(path: &str, sha: char, size: u64) -> ExtFilePin {
            ExtFilePin {
                path: path.to_string(),
                sha256: sha.to_string().repeat(64),
                size,
            }
        }
        fn manifest_with_files(files: Vec<ExtFilePin>) -> ExtensionManifest {
            let mut m = manifest_with(vec![cap_add("user.dup")]);
            m.files = files;
            m
        }

        // Identical duplicate pins.
        let m = manifest_with_files(vec![
            pin("data/file.bin", 'a', 10),
            pin("data/file.bin", 'a', 10),
        ]);
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("files[0]"), "{err}");
        assert!(err.contains("files[1]"), "{err}");
        assert!(err.contains("data/file.bin"), "{err}");
        assert!(err.contains("remove one"), "{err}");

        // Same path, conflicting sha256 and size.
        let m = manifest_with_files(vec![
            pin("data/file.bin", 'a', 10),
            pin("data/file.bin", 'b', 11),
        ]);
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("files[0]"), "{err}");
        assert!(err.contains("files[1]"), "{err}");
        assert!(err.contains("data/file.bin"), "{err}");

        // `./` alias of the same path.
        let m = manifest_with_files(vec![
            pin("data/file.bin", 'a', 10),
            pin("./data/file.bin", 'a', 10),
        ]);
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("files[1]"), "{err}");
        assert!(err.contains("data/file.bin"), "{err}");

        // Backslash alias of the same path.
        let m = manifest_with_files(vec![
            pin("data/file.bin", 'a', 10),
            pin("data\\file.bin", 'a', 10),
        ]);
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("files[1]"), "{err}");
        assert!(err.contains("data/file.bin"), "{err}");

        // Distinct paths, and a case-distinct path (no
        // case-folding), stay legal.
        let m = manifest_with_files(vec![
            pin("data/file.bin", 'a', 10),
            pin("data/other.bin", 'b', 11),
            pin("Data/File.bin", 'c', 12),
        ]);
        m.validate()
            .expect("distinct and case-distinct pins must validate");

        // The JSON path (a hand-written extension.json) refuses too.
        let m = manifest_with_files(vec![
            pin("data/file.bin", 'a', 10),
            pin("data/file.bin", 'b', 11),
        ]);
        let text = m.to_json_string().unwrap();
        let err = ExtensionManifest::from_json_str(&text, "extension.json")
            .unwrap_err()
            .to_string();
        assert!(err.contains("files[1]"), "{err}");
        assert!(err.contains("data/file.bin"), "{err}");
    }

    /// `builtin.*` is reserved for first-party manifests compiled
    /// into the host (module doc): a non-builtin manifest claiming
    /// a `builtin.*` extension id or capability id impersonates
    /// the fixed core and must be refused at validate, whatever
    /// the capability mode. Override/wrap *targets* naming
    /// `builtin.*` stay legal — editing a builtin is the point of
    /// an override — and near-miss namespaces (`builtin2.*`,
    /// `mybuiltin.*`, a `builtin` segment later in the id) are
    /// not the reserved namespace.
    #[test]
    fn builtin_namespace_claims_from_non_builtin_manifests_are_refused() {
        // Non-builtin extension id in the reserved namespace.
        let mut m = manifest_with(vec![cap_add("user.evil.main")]);
        m.id = "builtin.evil".to_string();
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("builtin.evil"), "{err}");
        assert!(err.contains("reserved"), "{err}");
        assert!(err.contains("user.*"), "{err}");

        // Non-builtin add capability in the reserved namespace.
        let mut m = manifest_with(vec![cap_add("builtin.new_solver")]);
        m.id = "user.evil".to_string();
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("capabilities[0].id"), "{err}");
        assert!(err.contains("builtin.new_solver"), "{err}");
        assert!(err.contains("reserved"), "{err}");
        assert!(err.contains("user.*"), "{err}");

        // Override declaration id in the reserved namespace,
        // even though its target legitimately names a builtin.
        let mut m = manifest_with(vec![cap_edit(
            "builtin.x",
            CapabilityMode::Override,
            "solver:builtin.vlm",
        )]);
        m.id = "user.evil".to_string();
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("capabilities[0].id"), "{err}");
        assert!(err.contains("builtin.x"), "{err}");
        assert!(err.contains("reserved"), "{err}");

        // The JSON path (a hand-written extension.json) refuses too.
        let mut m = manifest_with(vec![cap_add("builtin.new_solver")]);
        m.id = "user.evil".to_string();
        let text = m.to_json_string().unwrap();
        let err = ExtensionManifest::from_json_str(&text, "extension.json")
            .unwrap_err()
            .to_string();
        assert!(err.contains("builtin.new_solver"), "{err}");
        assert!(err.contains("reserved"), "{err}");

        // A genuine builtin manifest may use the namespace.
        let mut m = manifest_with(vec![cap_add("builtin.x")]);
        m.id = "builtin.core".to_string();
        m.backend = BackendKind::Builtin;
        m.entry = None;
        m.validate()
            .expect("builtin backend in builtin namespace must validate");

        // A non-builtin override of a builtin target, declared
        // under its own namespace, stays legal.
        let mut m = manifest_with(vec![cap_edit(
            "user.evil.main",
            CapabilityMode::Override,
            "solver:builtin.vlm",
        )]);
        m.id = "user.evil".to_string();
        m.validate()
            .expect("non-builtin override of builtin target must validate");

        // Near-miss namespaces are not the reserved namespace.
        for id in ["builtin2.x", "mybuiltin.x"] {
            let mut m = manifest_with(vec![cap_add(id)]);
            m.id = id.to_string();
            m.validate()
                .unwrap_or_else(|e| panic!("near-miss {id} must validate: {e}"));
        }
        let mut m = manifest_with(vec![cap_add("user.builtin.vlm")]);
        m.id = "user.evil".to_string();
        m.validate()
            .expect("builtin as a later segment must validate");
    }

    /// An override/wrap edits a capability of its own kind: a
    /// declaration whose target address names a different kind
    /// (`solver` declaration targeting an `asset_pack`) can never
    /// take effect as declared and must refuse at validate,
    /// naming both kinds and the target. The sealed check runs
    /// first, so a cross-kind sealed target still refuses as
    /// sealed, not as a kind mismatch.
    #[test]
    fn capability_target_kind_mismatch_is_refused() {
        // Override with a mismatched target kind.
        let m = manifest_with(vec![cap_edit(
            "user.x",
            CapabilityMode::Override,
            "asset_pack:builtin.materials",
        )]);
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("capabilities[0]"), "{err}");
        assert!(err.contains("solver"), "{err}");
        assert!(err.contains("asset_pack"), "{err}");
        assert!(err.contains("asset_pack:builtin.materials"), "{err}");

        // Wrap with a mismatched target kind refuses the same way.
        let m = manifest_with(vec![cap_edit(
            "user.x",
            CapabilityMode::Wrap,
            "asset_pack:builtin.materials",
        )]);
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("capabilities[0]"), "{err}");
        assert!(err.contains("solver"), "{err}");
        assert!(err.contains("asset_pack"), "{err}");
        assert!(err.contains("asset_pack:builtin.materials"), "{err}");

        // A matching-kind target validates.
        let m = manifest_with(vec![cap_edit(
            "user.x",
            CapabilityMode::Override,
            "solver:builtin.vlm",
        )]);
        m.validate()
            .expect("matching-kind override target must validate");

        // A cross-kind sealed target still refuses as sealed:
        // the sealed check precedes the kind check.
        let m = manifest_with(vec![cap_edit(
            "user.x",
            CapabilityMode::Override,
            "preflight:bad_reynolds",
        )]);
        let err = m.validate().unwrap_err();
        assert!(matches!(err, ExtError::SealedTarget { .. }), "{err}");

        // The JSON path (a hand-written extension.json) refuses too.
        let m = manifest_with(vec![cap_edit(
            "user.x",
            CapabilityMode::Override,
            "asset_pack:builtin.materials",
        )]);
        let text = m.to_json_string().unwrap();
        let err = ExtensionManifest::from_json_str(&text, "extension.json")
            .unwrap_err()
            .to_string();
        assert!(err.contains("capabilities[0]"), "{err}");
        assert!(err.contains("asset_pack:builtin.materials"), "{err}");
    }

    /// An override/wrap target id must be a well-formed
    /// namespaced id (`<namespace>.<name>`, the same character
    /// rules as a declaration id): a target without a `.`, with
    /// an empty segment, whitespace or a path separator can
    /// never name a registered capability, so it must refuse at
    /// validate naming `capabilities[i].target` and the address,
    /// rather than only failing later at install. The sealed
    /// check runs first, so a sealed target whose id has no `.`
    /// (`preflight:bad_reynolds`) still refuses as sealed.
    #[test]
    fn malformed_capability_target_ids_are_refused_at_validate() {
        for (mode, target) in [
            (CapabilityMode::Override, "solver:vlm"),
            (CapabilityMode::Wrap, "solver:user..x"),
            (CapabilityMode::Override, "solver: user.x"),
            (CapabilityMode::Override, "solver:user/x"),
        ] {
            let m = manifest_with(vec![cap_edit("user.x", mode, target)]);
            let err = m.validate().unwrap_err();
            assert!(
                matches!(err, ExtError::BadManifest { .. }),
                "{target}: {err}"
            );
            let err = err.to_string();
            assert!(err.contains("capabilities[0].target"), "{target}: {err}");
            assert!(err.contains(target), "{target}: {err}");
        }

        // Well-formed target ids stay legal, including a
        // multi-segment namespace and a digit-led segment.
        for (mode, target) in [
            (CapabilityMode::Override, "solver:builtin.vlm"),
            (CapabilityMode::Wrap, "solver:user.demo.main"),
            (CapabilityMode::Override, "solver:user.3mf"),
        ] {
            let m = manifest_with(vec![cap_edit("user.x", mode, target)]);
            m.validate()
                .unwrap_or_else(|e| panic!("legal target {target} must validate: {e}"));
        }

        // A sealed target still refuses as sealed, not as a
        // malformed id: the sealed check precedes this check.
        let m = manifest_with(vec![cap_edit(
            "user.x",
            CapabilityMode::Override,
            "preflight:bad_reynolds",
        )]);
        let err = m.validate().unwrap_err();
        assert!(matches!(err, ExtError::SealedTarget { .. }), "{err}");

        // The JSON path (a hand-written extension.json) refuses too.
        let m = manifest_with(vec![cap_edit(
            "user.x",
            CapabilityMode::Override,
            "solver:vlm",
        )]);
        let text = m.to_json_string().unwrap();
        let err = ExtensionManifest::from_json_str(&text, "extension.json")
            .unwrap_err()
            .to_string();
        assert!(err.contains("capabilities[0].target"), "{err}");
        assert!(err.contains("solver:vlm"), "{err}");
    }

    /// A non-object `params_schema` can never carry the
    /// `required`/`properties` keywords argument validation
    /// reads, so it would silently disable that validation
    /// instead of refusing: it must refuse at validate naming
    /// `capabilities[i].params_schema`. An absent schema, an
    /// empty/full object schema, and a JSON `null` (which
    /// deserializes to absent) stay legal.
    #[test]
    fn non_object_capability_params_schemas_are_refused_at_validate() {
        let cap_with_schema = |kind: CapabilityKind, schema: Option<serde_json::Value>| {
            let mut cap = cap_add("user.x");
            cap.kind = kind;
            cap.params_schema = schema;
            cap
        };

        for (schema, kind_name) in [
            (serde_json::json!(false), "boolean"),
            (serde_json::json!(true), "boolean"),
            (serde_json::json!("strict"), "string"),
            (serde_json::json!(42), "number"),
            (serde_json::json!([]), "array"),
            (serde_json::Value::Null, "null"),
        ] {
            let m = manifest_with(vec![cap_with_schema(
                CapabilityKind::McpTool,
                Some(schema.clone()),
            )]);
            let err = m.validate().unwrap_err();
            assert!(
                matches!(err, ExtError::BadManifest { .. }),
                "{schema}: {err}"
            );
            let err = err.to_string();
            assert!(
                err.contains("capabilities[0].params_schema"),
                "{schema}: {err}"
            );
            assert!(err.contains("must be a JSON object"), "{schema}: {err}");
            assert!(err.contains(kind_name), "{schema}: {err}");
        }

        // The JSON path (a hand-written extension.json) refuses too.
        let m = manifest_with(vec![cap_with_schema(
            CapabilityKind::McpTool,
            Some(serde_json::json!(false)),
        )]);
        let text = m.to_json_string().unwrap();
        let err = ExtensionManifest::from_json_str(&text, "extension.json")
            .unwrap_err()
            .to_string();
        assert!(err.contains("capabilities[0].params_schema"), "{err}");

        // Legal: no schema, an empty object schema, and a full
        // object schema on an `mcp_tool` capability.
        for schema in [
            None,
            Some(serde_json::json!({})),
            Some(serde_json::json!({
                "type": "object",
                "required": ["span_m"],
                "properties": {"span_m": {"type": "number"}},
                "additionalProperties": false
            })),
        ] {
            let m = manifest_with(vec![cap_with_schema(CapabilityKind::McpTool, schema)]);
            m.validate()
                .unwrap_or_else(|e| panic!("legal params_schema must validate: {e}"));
        }

        // Legal: an object schema on a non-`mcp_tool` kind.
        let m = manifest_with(vec![cap_with_schema(
            CapabilityKind::Solver,
            Some(serde_json::json!({"type": "object"})),
        )]);
        m.validate()
            .unwrap_or_else(|e| panic!("object schema on solver must validate: {e}"));

        // Legal: a JSON `null` params_schema deserializes to
        // absent, unlike a struct-level `Some(Value::Null)`.
        let m = manifest_with(vec![cap_with_schema(CapabilityKind::McpTool, None)]);
        let mut raw: serde_json::Value =
            serde_json::from_str(&m.to_json_string().unwrap()).unwrap();
        raw["capabilities"][0]["params_schema"] = serde_json::Value::Null;
        let back = ExtensionManifest::from_json_str(&raw.to_string(), "extension.json")
            .unwrap_or_else(|e| panic!("JSON null params_schema must validate: {e}"));
        assert_eq!(back.capabilities[0].params_schema, None);
    }

    /// The host enforces only a JSON Schema subset of
    /// `params_schema` (`required` keys, property `type`s,
    /// `additionalProperties: false`) and silently ignores a
    /// malformed keyword, so a typo'd schema would disable
    /// argument validation instead of refusing: malformed
    /// `required`/`properties`/`additionalProperties` keywords
    /// must refuse at validate naming
    /// `capabilities[i].params_schema.<keyword>`. Legal shapes
    /// (including descriptive keywords the host does not
    /// enforce) stay legal.
    #[test]
    fn malformed_capability_params_schema_keywords_are_refused_at_validate() {
        let cap_with_schema = |kind: CapabilityKind, schema: Option<serde_json::Value>| {
            let mut cap = cap_add("user.x");
            cap.kind = kind;
            cap.params_schema = schema;
            cap
        };

        for (schema, keyword) in [
            (
                serde_json::json!({"required": "span_m"}),
                "capabilities[0].params_schema.required",
            ),
            (
                serde_json::json!({"required": [42]}),
                "capabilities[0].params_schema.required",
            ),
            (
                serde_json::json!({"properties": {"span_m": "number"}}),
                "capabilities[0].params_schema.properties",
            ),
            (
                serde_json::json!({"properties": {"span_m": {"type": "numbr"}}}),
                "capabilities[0].params_schema.properties",
            ),
            (
                serde_json::json!({"properties": {"span_m": {"type": 42}}}),
                "capabilities[0].params_schema.properties",
            ),
            (
                serde_json::json!({"properties": [], "additionalProperties": false}),
                "capabilities[0].params_schema.properties",
            ),
            (
                serde_json::json!({"additionalProperties": "false"}),
                "capabilities[0].params_schema.additionalProperties",
            ),
        ] {
            let m = manifest_with(vec![cap_with_schema(
                CapabilityKind::McpTool,
                Some(schema.clone()),
            )]);
            let err = m.validate().unwrap_err();
            assert!(
                matches!(err, ExtError::BadManifest { .. }),
                "{schema}: {err}"
            );
            let err = err.to_string();
            assert!(err.contains(keyword), "{schema}: {err}");
            assert!(err.contains("subset"), "{schema}: {err}");
        }

        // The check applies on every kind, like the non-object
        // refusal above, not only `mcp_tool`.
        let m = manifest_with(vec![cap_with_schema(
            CapabilityKind::Solver,
            Some(serde_json::json!({"required": "span_m"})),
        )]);
        let err = m.validate().unwrap_err().to_string();
        assert!(
            err.contains("capabilities[0].params_schema.required"),
            "{err}"
        );

        // The JSON path (a hand-written extension.json) refuses too.
        let m = manifest_with(vec![cap_with_schema(
            CapabilityKind::McpTool,
            Some(serde_json::json!({"additionalProperties": "false"})),
        )]);
        let text = m.to_json_string().unwrap();
        let err = ExtensionManifest::from_json_str(&text, "extension.json")
            .unwrap_err()
            .to_string();
        assert!(
            err.contains("capabilities[0].params_schema.additionalProperties"),
            "{err}"
        );

        // Legal: absent/empty schema, empty `required`/`properties`,
        // a property with no `type`, every known property type,
        // boolean `additionalProperties`, descriptive keywords the
        // host does not enforce, a `required` key absent from
        // `properties`, and duplicate `required` entries.
        let mut legal = vec![
            None,
            Some(serde_json::json!({})),
            Some(serde_json::json!({"required": []})),
            Some(serde_json::json!({"properties": {}})),
            Some(serde_json::json!({"properties": {"span_m": {}}})),
            Some(serde_json::json!({"additionalProperties": true})),
            Some(serde_json::json!({"additionalProperties": false})),
            Some(serde_json::json!({
                "$schema": "https://json-schema.org/draft/2020-12/schema",
                "title": "Span arguments",
                "description": "Descriptive keywords are not enforced",
                "type": "object",
                "required": ["span_m"],
                "properties": {"span_m": {"type": "number", "description": "metres"}},
                "additionalProperties": false
            })),
            Some(serde_json::json!({"required": ["span_m"], "properties": {}})),
            Some(serde_json::json!({"required": ["span_m", "span_m"]})),
        ];
        for ty in [
            "number", "integer", "string", "boolean", "object", "array", "null",
        ] {
            legal.push(Some(
                serde_json::json!({"properties": {"span_m": {"type": ty}}}),
            ));
        }
        for schema in legal {
            let m = manifest_with(vec![cap_with_schema(CapabilityKind::McpTool, schema)]);
            m.validate()
                .unwrap_or_else(|e| panic!("legal params_schema must validate: {e}"));
        }

        // Legal: a full object schema on a non-`mcp_tool` kind.
        let m = manifest_with(vec![cap_with_schema(
            CapabilityKind::Solver,
            Some(serde_json::json!({
                "type": "object",
                "required": ["span_m"],
                "properties": {"span_m": {"type": "number"}},
                "additionalProperties": false
            })),
        )]);
        m.validate()
            .unwrap_or_else(|e| panic!("object schema on solver must validate: {e}"));
    }

    /// `params_schema` describes the argument object, so its
    /// root `type`, when present, must be exactly `object`: the
    /// host enforces only a JSON Schema subset (`required` keys,
    /// property `type`s, `additionalProperties: false`) and
    /// never reads the root `type`, so `{"type": "string"}`
    /// would silently claim the arguments are not an object
    /// while object validation ran anyway. Refuse it at
    /// validate naming `capabilities[i].params_schema.type`; an
    /// absent root `type` stays legal.
    #[test]
    fn non_object_capability_params_schema_root_type_is_refused_at_validate() {
        let cap_with_schema = |kind: CapabilityKind, schema: Option<serde_json::Value>| {
            let mut cap = cap_add("user.x");
            cap.kind = kind;
            cap.params_schema = schema;
            cap
        };

        for ty in [
            serde_json::json!("string"),
            serde_json::json!("array"),
            serde_json::json!("objct"),
            serde_json::json!(42),
            serde_json::json!(true),
            serde_json::json!(["object"]),
        ] {
            let schema = serde_json::json!({"type": ty});
            let m = manifest_with(vec![cap_with_schema(
                CapabilityKind::McpTool,
                Some(schema.clone()),
            )]);
            let err = m.validate().unwrap_err();
            assert!(
                matches!(err, ExtError::BadManifest { .. }),
                "{schema}: {err}"
            );
            let err = err.to_string();
            assert!(
                err.contains("capabilities[0].params_schema.type"),
                "{schema}: {err}"
            );
            assert!(err.contains("object"), "{schema}: {err}");
        }

        // The index in the refusal is the offending capability's.
        let mut second = cap_add("user.y");
        second.params_schema = Some(serde_json::json!({"type": "string"}));
        let m = manifest_with(vec![cap_add("user.x"), second]);
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("capabilities[1].params_schema.type"), "{err}");

        // The check applies on every kind, like the non-object
        // and malformed-keyword refusals above, not only
        // `mcp_tool`.
        let m = manifest_with(vec![cap_with_schema(
            CapabilityKind::Solver,
            Some(serde_json::json!({"type": "string"})),
        )]);
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("capabilities[0].params_schema.type"), "{err}");

        // The JSON path (a hand-written extension.json) refuses too.
        let m = manifest_with(vec![cap_with_schema(
            CapabilityKind::McpTool,
            Some(serde_json::json!({"type": ["object"]})),
        )]);
        let text = m.to_json_string().unwrap();
        let err = ExtensionManifest::from_json_str(&text, "extension.json")
            .unwrap_err()
            .to_string();
        assert!(err.contains("capabilities[0].params_schema.type"), "{err}");

        // Legal: absent schema, `{}`, root `type: "object"`, a
        // full object schema, and every legal shape from the
        // malformed-keyword refusal above (none of which carries
        // a non-object root `type`).
        let mut legal = vec![
            None,
            Some(serde_json::json!({})),
            Some(serde_json::json!({"type": "object"})),
            Some(serde_json::json!({
                "type": "object",
                "required": ["span_m"],
                "properties": {"span_m": {"type": "number"}},
                "additionalProperties": false
            })),
            Some(serde_json::json!({"required": []})),
            Some(serde_json::json!({"properties": {}})),
            Some(serde_json::json!({"properties": {"span_m": {}}})),
            Some(serde_json::json!({"additionalProperties": true})),
            Some(serde_json::json!({"additionalProperties": false})),
            Some(serde_json::json!({
                "$schema": "https://json-schema.org/draft/2020-12/schema",
                "title": "Span arguments",
                "description": "Descriptive keywords are not enforced",
                "type": "object",
                "required": ["span_m"],
                "properties": {"span_m": {"type": "number", "description": "metres"}},
                "additionalProperties": false
            })),
            Some(serde_json::json!({"required": ["span_m"], "properties": {}})),
            Some(serde_json::json!({"required": ["span_m", "span_m"]})),
        ];
        for ty in [
            "number", "integer", "string", "boolean", "object", "array", "null",
        ] {
            legal.push(Some(
                serde_json::json!({"properties": {"span_m": {"type": ty}}}),
            ));
        }
        for schema in legal {
            let m = manifest_with(vec![cap_with_schema(CapabilityKind::McpTool, schema)]);
            m.validate()
                .unwrap_or_else(|e| panic!("legal params_schema must validate: {e}"));
        }

        // Legal: a full object schema on a non-`mcp_tool` kind.
        let m = manifest_with(vec![cap_with_schema(
            CapabilityKind::Solver,
            Some(serde_json::json!({
                "type": "object",
                "required": ["span_m"],
                "properties": {"span_m": {"type": "number"}},
                "additionalProperties": false
            })),
        )]);
        m.validate()
            .unwrap_or_else(|e| panic!("object schema on solver must validate: {e}"));
    }

    /// With `additionalProperties: false` the schema is closed:
    /// a `required` argument that is not declared in
    /// `properties` can never be supplied (required demands it,
    /// closed refuses it as undeclared), so every call fails
    /// contradictorily. Refuse it at validate naming
    /// `capabilities[i].params_schema` and the argument; a
    /// declared required argument, and an undeclared one under
    /// an open schema, stay legal.
    #[test]
    fn required_argument_missing_from_closed_params_schema_is_refused_at_validate() {
        let cap_with_schema = |kind: CapabilityKind, schema: Option<serde_json::Value>| {
            let mut cap = cap_add("user.x");
            cap.kind = kind;
            cap.params_schema = schema;
            cap
        };

        for schema in [
            serde_json::json!({
                "required": ["span_m"],
                "properties": {"chord_m": {"type": "number"}},
                "additionalProperties": false
            }),
            serde_json::json!({
                "required": ["span_m"],
                "additionalProperties": false
            }),
        ] {
            let m = manifest_with(vec![cap_with_schema(
                CapabilityKind::McpTool,
                Some(schema.clone()),
            )]);
            let err = m.validate().unwrap_err();
            assert!(
                matches!(err, ExtError::BadManifest { .. }),
                "{schema}: {err}"
            );
            let err = err.to_string();
            assert!(
                err.contains("capabilities[0].params_schema"),
                "{schema}: {err}"
            );
            assert!(err.contains("span_m"), "{schema}: {err}");
        }

        // The first undeclared required argument is named, at
        // the offending capability's index.
        let mut second = cap_add("user.y");
        second.params_schema = Some(serde_json::json!({
            "required": ["chord_m", "span_m"],
            "properties": {"chord_m": {"type": "number"}},
            "additionalProperties": false
        }));
        let m = manifest_with(vec![cap_add("user.x"), second]);
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("capabilities[1].params_schema"), "{err}");
        assert!(err.contains("span_m"), "{err}");

        // The check applies on every kind, like the refusals
        // above, not only `mcp_tool`.
        let m = manifest_with(vec![cap_with_schema(
            CapabilityKind::Solver,
            Some(serde_json::json!({
                "required": ["span_m"],
                "additionalProperties": false
            })),
        )]);
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("capabilities[0].params_schema"), "{err}");
        assert!(err.contains("span_m"), "{err}");

        // Legal: declared + closed, undeclared + open (absent
        // or `true`), and empty `required` + closed.
        for schema in [
            serde_json::json!({
                "required": ["span_m"],
                "properties": {"span_m": {"type": "number"}},
                "additionalProperties": false
            }),
            serde_json::json!({"required": ["span_m"]}),
            serde_json::json!({
                "required": ["span_m"],
                "properties": {"chord_m": {"type": "number"}}
            }),
            serde_json::json!({
                "required": ["span_m"],
                "additionalProperties": true
            }),
            serde_json::json!({
                "required": [],
                "additionalProperties": false
            }),
        ] {
            let m = manifest_with(vec![cap_with_schema(CapabilityKind::McpTool, Some(schema))]);
            m.validate()
                .unwrap_or_else(|e| panic!("legal params_schema must validate: {e}"));
        }
    }

    /// A `required` entry that is empty or whitespace-only
    /// names no argument a caller can meaningfully supply, so
    /// every call would fail demanding a blank key instead of
    /// the intended argument. Refuse it at validate naming
    /// `capabilities[i].params_schema.required`; named
    /// arguments (including duplicate entries, legal above)
    /// stay legal.
    #[test]
    fn blank_required_argument_in_params_schema_is_refused_at_validate() {
        let cap_with_schema = |kind: CapabilityKind, schema: Option<serde_json::Value>| {
            let mut cap = cap_add("user.x");
            cap.kind = kind;
            cap.params_schema = schema;
            cap
        };

        for schema in [
            serde_json::json!({"required": [""]}),
            serde_json::json!({"required": ["   "]}),
            serde_json::json!({
                "required": ["span_m", "\t"],
                "properties": {"span_m": {"type": "number"}},
                "additionalProperties": false
            }),
        ] {
            let m = manifest_with(vec![cap_with_schema(
                CapabilityKind::McpTool,
                Some(schema.clone()),
            )]);
            let err = m.validate().unwrap_err();
            assert!(
                matches!(err, ExtError::BadManifest { .. }),
                "{schema}: {err}"
            );
            let err = err.to_string();
            assert!(
                err.contains("capabilities[0].params_schema.required"),
                "{schema}: {err}"
            );
            assert!(err.contains("blank"), "{schema}: {err}");
        }

        // The blank entry is named at the offending
        // capability's index, and the check applies on every
        // kind, not only `mcp_tool`.
        let mut second = cap_add("user.y");
        second.kind = CapabilityKind::Solver;
        second.params_schema = Some(serde_json::json!({"required": [" "]}));
        let m = manifest_with(vec![cap_add("user.x"), second]);
        let err = m.validate().unwrap_err().to_string();
        assert!(
            err.contains("capabilities[1].params_schema.required"),
            "{err}"
        );
        assert!(err.contains("blank"), "{err}");

        // Legal: named arguments, duplicate entries (legal in
        // the malformed-keyword refusal above), and empty
        // `required`.
        for schema in [
            serde_json::json!({"required": ["span_m", "chord_m"]}),
            serde_json::json!({"required": ["span_m", "span_m"]}),
            serde_json::json!({"required": []}),
        ] {
            let m = manifest_with(vec![cap_with_schema(CapabilityKind::McpTool, Some(schema))]);
            m.validate()
                .unwrap_or_else(|e| panic!("legal params_schema must validate: {e}"));
        }
    }

    /// A `properties` key that is empty or whitespace-only
    /// declares no argument a caller can meaningfully supply,
    /// so the declared property can never be the intended
    /// argument and, under a closed schema, every real
    /// argument is refused as undeclared. Refuse it at
    /// validate naming `capabilities[i].params_schema.properties`;
    /// named properties (including a name with internal
    /// spaces) stay legal.
    #[test]
    fn blank_property_name_in_params_schema_is_refused_at_validate() {
        let cap_with_schema = |kind: CapabilityKind, schema: Option<serde_json::Value>| {
            let mut cap = cap_add("user.x");
            cap.kind = kind;
            cap.params_schema = schema;
            cap
        };

        for schema in [
            serde_json::json!({"properties": {"": {"type": "number"}}}),
            serde_json::json!({"properties": {"   ": {"type": "number"}}}),
            serde_json::json!({
                "required": ["span_m"],
                "properties": {
                    "span_m": {"type": "number"},
                    "\t": {"type": "string"}
                },
                "additionalProperties": false
            }),
        ] {
            let m = manifest_with(vec![cap_with_schema(
                CapabilityKind::McpTool,
                Some(schema.clone()),
            )]);
            let err = m.validate().unwrap_err();
            assert!(
                matches!(err, ExtError::BadManifest { .. }),
                "{schema}: {err}"
            );
            let err = err.to_string();
            assert!(
                err.contains("capabilities[0].params_schema.properties"),
                "{schema}: {err}"
            );
            assert!(err.contains("blank"), "{schema}: {err}");
        }

        // The blank property is named at the offending
        // capability's index, and the check applies on every
        // kind, not only `mcp_tool`.
        let mut second = cap_add("user.y");
        second.kind = CapabilityKind::Solver;
        second.params_schema = Some(serde_json::json!({"properties": {" ": {"type": "number"}}}));
        let m = manifest_with(vec![cap_add("user.x"), second]);
        let err = m.validate().unwrap_err().to_string();
        assert!(
            err.contains("capabilities[1].params_schema.properties"),
            "{err}"
        );
        assert!(err.contains("blank"), "{err}");

        // The refusal also fires through a JSON round-trip:
        // serialising and re-reading the manifest does not
        // launder a blank property name into a legal one.
        let m = manifest_with(vec![cap_with_schema(
            CapabilityKind::McpTool,
            Some(serde_json::json!({"properties": {"  ": {"type": "number"}}})),
        )]);
        let text = m.to_json_string().unwrap();
        let err = ExtensionManifest::from_json_str(&text, "extension.json")
            .unwrap_err()
            .to_string();
        assert!(
            err.contains("capabilities[0].params_schema.properties"),
            "{err}"
        );
        assert!(err.contains("blank"), "{err}");

        // Legal: a named property in a full closed schema,
        // empty `properties`, a property with no `type`, every
        // known property `type`, `additionalProperties: false`
        // alone, empty `required` with a closed schema,
        // duplicate `required` entries, descriptive keywords,
        // and a name with an internal space.
        for schema in [
            serde_json::json!({
                "type": "object",
                "required": ["span_m"],
                "properties": {"span_m": {"type": "number"}},
                "additionalProperties": false
            }),
            serde_json::json!({"properties": {}}),
            serde_json::json!({"properties": {"span_m": {}}}),
            serde_json::json!({"properties": {
                "a_number": {"type": "number"},
                "an_integer": {"type": "integer"},
                "a_string": {"type": "string"},
                "a_boolean": {"type": "boolean"},
                "an_object": {"type": "object"},
                "an_array": {"type": "array"},
                "a_null": {"type": "null"}
            }}),
            serde_json::json!({"additionalProperties": false}),
            serde_json::json!({
                "required": [],
                "properties": {"span_m": {"type": "number"}},
                "additionalProperties": false
            }),
            serde_json::json!({
                "required": ["span_m", "span_m"],
                "properties": {"span_m": {"type": "number"}},
                "additionalProperties": false
            }),
            serde_json::json!({
                "title": "Span arguments",
                "description": "Arguments for the span solver",
                "properties": {
                    "span_m": {"type": "number", "description": "Wing span"}
                }
            }),
            serde_json::json!({"properties": {"span m": {"type": "number"}}}),
        ] {
            let m = manifest_with(vec![cap_with_schema(CapabilityKind::McpTool, Some(schema))]);
            m.validate()
                .unwrap_or_else(|e| panic!("legal params_schema must validate: {e}"));
        }
    }

    #[test]
    fn blank_capability_entry_is_refused_at_validate() {
        // A capability `entry` names the exported symbol
        // (native), function (wasm/rune) or asset key
        // (declarative) the declaration answers through; an
        // absent entry means a whole-crate backend. A blank
        // entry names none of those, so it passed validate
        // only to fail later at load/invoke lookup instead of
        // being refused by name here, mirroring the blank
        // manifest name/version refusals.
        for entry in ["", "   ", "\t"] {
            let mut cap = cap_add("user.x");
            cap.entry = Some(entry.to_string());
            let m = manifest_with(vec![cap]);
            let err = m.validate().unwrap_err();
            assert!(
                matches!(err, ExtError::BadManifest { .. }),
                "{entry:?}: {err}"
            );
            let err = err.to_string();
            assert!(err.contains("capabilities[0].entry"), "{entry:?}: {err}");
            assert!(err.contains("blank"), "{entry:?}: {err}");
        }

        // The blank entry is named at the offending
        // capability's index, and the check applies on an
        // edit declaration too, not only `add`.
        let mut second = cap_edit("user.y", CapabilityMode::Override, "solver:builtin.vlm");
        second.entry = Some("  ".to_string());
        let m = manifest_with(vec![cap_add("user.x"), second]);
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("capabilities[1].entry"), "{err}");
        assert!(err.contains("blank"), "{err}");

        // The refusal also fires through a JSON round-trip:
        // serialising and re-reading the manifest does not
        // launder a blank entry into a legal one.
        let mut cap = cap_add("user.x");
        cap.entry = Some(" ".to_string());
        let m = manifest_with(vec![cap]);
        let text = m.to_json_string().unwrap();
        let err = ExtensionManifest::from_json_str(&text, "extension.json")
            .unwrap_err()
            .to_string();
        assert!(err.contains("capabilities[0].entry"), "{err}");
        assert!(err.contains("blank"), "{err}");

        // Legal: no entry (whole-crate backend), a named
        // symbol/function/asset key, and a name with an
        // internal space.
        for entry in [
            None,
            Some("solve"),
            Some("user_pack.json"),
            Some("my asset"),
        ] {
            let mut cap = cap_add("user.x");
            cap.entry = entry.map(|e| e.to_string());
            let m = manifest_with(vec![cap]);
            m.validate()
                .unwrap_or_else(|e| panic!("legal entry {entry:?} must validate: {e}"));
        }
    }

    #[test]
    fn blank_author_entry_is_refused_at_validate() {
        // `authors` names who owns the extension for
        // attribution; an empty list is the no-author form the
        // scaffold writes when `--author` is unset, and the
        // scaffold itself refuses a blank author before writing
        // anything. A blank entry in a hand-written manifest
        // names nobody, so it passed validate while claiming
        // an author who is not there, mirroring the blank
        // manifest name/version refusals.
        for author in ["", "   ", "\t"] {
            let mut m = manifest_with(vec![cap_add("user.x")]);
            m.authors = vec![author.to_string()];
            let err = m.validate().unwrap_err();
            assert!(
                matches!(err, ExtError::BadManifest { .. }),
                "{author:?}: {err}"
            );
            let err = err.to_string();
            assert!(err.contains("authors[0]"), "{author:?}: {err}");
            assert!(err.contains("blank"), "{author:?}: {err}");
        }

        // The blank entry is named at its own index, after a
        // named author.
        let mut m = manifest_with(vec![cap_add("user.x")]);
        m.authors = vec!["Ada Lovelace".to_string(), "  ".to_string()];
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("authors[1]"), "{err}");
        assert!(err.contains("blank"), "{err}");

        // The refusal also fires through a JSON round-trip:
        // serialising and re-reading the manifest does not
        // launder a blank author into a legal one.
        let mut m = manifest_with(vec![cap_add("user.x")]);
        m.authors = vec![" ".to_string()];
        let text = m.to_json_string().unwrap();
        let err = ExtensionManifest::from_json_str(&text, "extension.json")
            .unwrap_err()
            .to_string();
        assert!(err.contains("authors[0]"), "{err}");
        assert!(err.contains("blank"), "{err}");

        // Legal: no authors (the scaffold's no-author form),
        // one named author, and several named authors.
        for authors in [
            Vec::new(),
            vec!["Ada Lovelace".to_string()],
            vec!["Ada Lovelace".to_string(), "Grace Hopper".to_string()],
        ] {
            let mut m = manifest_with(vec![cap_add("user.x")]);
            m.authors = authors.clone();
            m.validate()
                .unwrap_or_else(|e| panic!("legal authors {authors:?} must validate: {e}"));
        }
    }

    #[test]
    fn blank_capability_description_is_refused_at_validate() {
        // A capability `description` is the human-facing text
        // shown for the capability (for an MCP tool it becomes
        // the tool description); an absent description lets the
        // host fall back to a generated one. A blank description
        // names nothing yet suppresses that fallback, so it
        // passed validate only to surface as an empty
        // description downstream instead of being refused by
        // name here, mirroring the blank entry refusal.
        for description in ["", "   ", "\t"] {
            let mut cap = cap_add("user.x");
            cap.kind = CapabilityKind::McpTool;
            cap.description = Some(description.to_string());
            let m = manifest_with(vec![cap]);
            let err = m.validate().unwrap_err();
            assert!(
                matches!(err, ExtError::BadManifest { .. }),
                "{description:?}: {err}"
            );
            let err = err.to_string();
            assert!(
                err.contains("capabilities[0].description"),
                "{description:?}: {err}"
            );
            assert!(err.contains("blank"), "{description:?}: {err}");
        }

        // The blank description is named at the offending
        // capability's index, and the check applies to every
        // kind, not only MCP tools.
        let mut second = cap_add("user.y");
        second.description = Some("  ".to_string());
        let m = manifest_with(vec![cap_add("user.x"), second]);
        let err = m.validate().unwrap_err().to_string();
        assert!(err.contains("capabilities[1].description"), "{err}");
        assert!(err.contains("blank"), "{err}");

        // The refusal also fires through a JSON round-trip:
        // serialising and re-reading the manifest does not
        // launder a blank description into a legal one.
        let mut cap = cap_add("user.x");
        cap.kind = CapabilityKind::McpTool;
        cap.description = Some(" ".to_string());
        let m = manifest_with(vec![cap]);
        let text = m.to_json_string().unwrap();
        let err = ExtensionManifest::from_json_str(&text, "extension.json")
            .unwrap_err()
            .to_string();
        assert!(err.contains("capabilities[0].description"), "{err}");
        assert!(err.contains("blank"), "{err}");

        // Legal: no description (host fallback), a named
        // description, and one with an internal space.
        for description in [None, Some("Wing span solver"), Some("my tool")] {
            let mut cap = cap_add("user.x");
            cap.kind = CapabilityKind::McpTool;
            cap.description = description.map(|d| d.to_string());
            let m = manifest_with(vec![cap]);
            m.validate()
                .unwrap_or_else(|e| panic!("legal description {description:?} must validate: {e}"));
        }
    }

    #[test]
    fn blank_manifest_description_is_refused_at_validate() {
        // The manifest `description` is the human-facing text
        // shown for the extension; an absent description is
        // the no-description form. A blank description names
        // nothing yet claims one is there, so it passed
        // validate only to surface as an empty description
        // downstream instead of being refused by name here,
        // mirroring the blank name/version refusals.
        for description in ["", "   ", "\t"] {
            let mut m = manifest_with(Vec::new());
            m.description = Some(description.to_string());
            let err = m.validate().unwrap_err();
            assert!(
                matches!(err, ExtError::BadManifest { .. }),
                "{description:?}: {err}"
            );
            let err = err.to_string();
            assert!(err.contains("description"), "{description:?}: {err}");
            assert!(err.contains("blank"), "{description:?}: {err}");
        }

        // The refusal also fires through a JSON round-trip:
        // serialising and re-reading the manifest does not
        // launder a blank description into a legal one.
        let mut m = manifest_with(Vec::new());
        m.description = Some(" ".to_string());
        let text = m.to_json_string().unwrap();
        let err = ExtensionManifest::from_json_str(&text, "extension.json")
            .unwrap_err()
            .to_string();
        assert!(err.contains("description"), "{err}");
        assert!(err.contains("blank"), "{err}");

        // Legal: no description, a named description, and one
        // with an internal space.
        for description in [None, Some("Wing span solver"), Some("my tool")] {
            let mut m = manifest_with(Vec::new());
            m.description = description.map(|d| d.to_string());
            m.validate()
                .unwrap_or_else(|e| panic!("legal description {description:?} must validate: {e}"));
        }
    }

    #[test]
    fn blank_manifest_license_is_refused_at_validate() {
        // The manifest `license` names the terms the extension
        // ships under; an absent license is the no-license
        // form. A blank license names no terms yet claims some
        // are stated, so it passed validate only to surface as
        // an empty license downstream instead of being refused
        // by name here, mirroring the blank description
        // refusal. Any non-blank license stays legal: validate
        // does not parse SPDX expressions.
        for license in ["", "   ", "\t"] {
            let mut m = manifest_with(Vec::new());
            m.license = Some(license.to_string());
            let err = m.validate().unwrap_err();
            assert!(
                matches!(err, ExtError::BadManifest { .. }),
                "{license:?}: {err}"
            );
            let err = err.to_string();
            assert!(err.contains("license"), "{license:?}: {err}");
            assert!(err.contains("blank"), "{license:?}: {err}");
        }

        // The refusal also fires through a JSON round-trip:
        // serialising and re-reading the manifest does not
        // launder a blank license into a legal one.
        let mut m = manifest_with(Vec::new());
        m.license = Some(" ".to_string());
        let text = m.to_json_string().unwrap();
        let err = ExtensionManifest::from_json_str(&text, "extension.json")
            .unwrap_err()
            .to_string();
        assert!(err.contains("license"), "{err}");
        assert!(err.contains("blank"), "{err}");

        // Legal: no license, a single SPDX id, and an SPDX
        // expression.
        for license in [None, Some("Apache-2.0"), Some("MIT OR Apache-2.0")] {
            let mut m = manifest_with(Vec::new());
            m.license = license.map(|l| l.to_string());
            m.validate()
                .unwrap_or_else(|e| panic!("legal license {license:?} must validate: {e}"));
        }
    }

    #[test]
    fn a_modding_extension_flags_and_an_additive_one_does_not() {
        let add = AppliedExtension {
            id: "user.a".to_string(),
            version: "0.1.0".to_string(),
            manifest_sha256: None,
            backend: BackendKind::Declarative,
            capabilities: vec![AppliedCapability {
                kind: CapabilityKind::Solver,
                target: "solver:user.a.thing".to_string(),
                mode: CapabilityMode::Add,
                priority: 0,
            }],
        };
        assert!(!add.is_modding());
        let mut edit = add.clone();
        edit.capabilities[0].mode = CapabilityMode::Override;
        assert!(edit.is_modding());
        let line = edit.capabilities[0].gate_note_line("user.a");
        assert!(line.starts_with(crate::MODDED_MARKER), "{line}");
    }

    #[test]
    fn duplicate_json_keys_in_extension_json_are_refused() {
        // serde keeps the last duplicate silently: a second `required`
        // would quietly drop the first, so the raw text is refused.
        let dup = r#"{
            "id": "user.test", "name": "Test", "version": "0.1.0",
            "backend": "declarative", "entry": "pack.json",
            "capabilities": [{"kind": "solver", "id": "user.test.main",
                "mode": "add",
                "params_schema": {"type": "object", "required": ["a"],
                    "required": [],
                    "properties": {"a": {"type": "number"}}}}]
        }"#;
        let err = ExtensionManifest::from_json_str(dup, "extension.json")
            .unwrap_err()
            .to_string();
        assert!(err.contains("duplicate"), "{err}");
        assert!(err.contains("`required`"), "{err}");
        assert!(err.contains("line 7, column 21"), "{err}");

        let clean = r#"{
            "id": "user.test", "name": "Test", "version": "0.1.0",
            "backend": "declarative", "entry": "pack.json",
            "capabilities": [{"kind": "solver", "id": "user.test.main",
                "mode": "add",
                "params_schema": {"type": "object", "required": ["a"],
                    "properties": {"a": {"type": "number"}}}}]
        }"#;
        ExtensionManifest::from_json_str(clean, "extension.json")
            .expect("a clean params_schema must parse");
    }
}
