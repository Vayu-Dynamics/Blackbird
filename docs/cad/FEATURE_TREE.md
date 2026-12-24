# Parametric Feature Tree and Document Model

Module: `crates/blackbird-cad/src/document.rs`
Schema: `DOCUMENT_SCHEMA_VERSION = "0.1.0"`, limits `MAX_FEATURES_PER_PART = 4096`,
`MAX_PARAMETERS = 1024`.
Status: `automated-test-passed` (in-repo tests). Exact B-rep operations still
require the external kernel seam and are refused by name where absent.

## Model

- `CadDocument { name, active_part, parts, topological_names, undo/redo stacks }`
  with deterministic serial IDs (`part-0001`, `feat-0002`, ...).
- `PartDocument { id, name, source: Option<PartSource>, parameters:
  BTreeMap<String, f64>, features: Vec<CadFeature>, rollback_index }`.
- `CadFeature { id, name, suppressed, op: CadOperation, dependencies: Vec<String> }`.
- `PartSource { format, path, sha256, units, note }` preserves imported file
  provenance; attaching a source never rewrites or deletes the original file.
- `EvaluatedShape { positions_m, triangles, closed, evaluator }` is the derived
  triangulated representation; it is never the authoritative CAD solid.

## Operations (`CadOperation`)

`kind_name` strings: `box`, `cylinder`, `sphere`, `cone`, `torus`, `wedge`,
`extrude`, `revolve`, `loft`, `sweep`, `hole`, `cut_extrude`, `pocket`,
`groove`, `slot`, `rib`, `draft`, `fillet`, `chamfer`, `shell`,
`linear_pattern`, `circular_pattern`, `mirror`, `transform`, `boolean`,
`datum_plane`, `datum_axis`, `datum_point`, `surface_extrude`,
`surface_revolve`, `surface_sweep`, `surface_loft`.

Each operation's `support_level()` is either `Implemented` (evaluated by the
in-repo mesh evaluator for parametric history/display) or `DesignOnly`
(refused by name with `design_only_detail()`). `Boolean` is `DesignOnly`: a
mesh boolean is never presented as an exact CAD boolean. Surface ops are
`DesignOnly`.

## Recompute, rollback, suppression, history

- `recompute(part_id)` walks features in order up to the rollback limit, runs
  dependency checks, records `FeatureRecomputeStatus { feature_id, feature_name,
  operation, status, detail }`, and keeps the last valid `shape`/`body_hash`.
  A failed feature does not corrupt the previous valid document state.
- `recompute_all()` returns per-part reports.
- `set_suppressed`, `set_rollback`, `rename_feature`, `set_parameter`,
  `remove_feature` (dependency checks apply), `undo`/`redo` (`can_undo`,
  `can_redo`). Failed `add_feature` consumes no serial and pushes no undo.
- Parameters are stored per part (`set_parameter`) and survive a document
  round-trip (`document_round_trip_preserves_ids_parameters_and_hash`).
  Feature fields currently carry literal SI values: parameter expressions /
  bindings are **not yet implemented** (design-only), so changing a stored
  parameter does not yet drive geometry on recompute.

## Persistent topological naming

- `TopologyFace { rebuild_id, known_name, area_m2, centroid_m, normal,
  adjacent_face_count }`, `FaceAnchor`, `TopologicalNameStore`.
- `anchor_face(name, face)` stores geometric signatures; `resolve_topological_names`
  matches by area/centroid/normal tolerances (`NAME_AREA_REL_TOL = 0.05`,
  `NAME_CENTROID_ABS_TOL_M = 1e-3`, `NAME_NORMAL_ABS_TOL = 0.02`) and returns
  `NameResolution` per name (resolved / ambiguous / lost). Names are
  persisted in document JSON and survive a document save/load round-trip.
- Limitation: matching is signature-based on reported `TopologyFace` data, not
  OCCT history mapping; unresolved names are surfaced, never silently rebound.

## Serialization and tests

- `save_json`/`load_json` refuse unknown fields and a future/unknown
  `schema_version`; `document_hash()` is the SHA-256 of canonical JSON.
- Test coverage in `document.rs` includes: round-trip/hash stability, unknown
  schema/field refusal, closed box solid with exact volume/bounds, suppress/
  rollback, undo/redo, design-only refusal, dependency cycle/unknown reference
  refusal, invalid parameter refusal naming feature/field, sphere/cone/torus/
  wedge positive-volume closed meshes, imported source retention, topological
  name survival/lost reporting and JSON round-trip, and transform geometry.

## Not implemented here

- Wiring `recompute` to the external FreeCAD kernel for genuine B-rep shapes.
- Feature operations refused as `DesignOnly` (booleans, pocket/hole/cut/sweep/
  patterns/mirror/draft/rib/groove/slot and all surface operations).
