# Engineering Material Database

Modules:
- existing `crates/blackbird-structures/src/material.rs` — schema `0.1.0`,
  loader `load_material` / `list_materials` (unchanged).
- additive `crates/blackbird-structures/src/material_v2.rs` — packet
  `bb-material-ext/1` (`MaterialExtension`).

## Existing database (`materials/*.json`, schema `0.1.0`)

Six shipped records only: `al_6061_t6`, `al_7075_t6`, `steel_4130`,
`steel_4340`, `ti_6al_4v` (isotropic metals) and `cfrp_ud` (orthotropic
composite). Each records `source`, density, elastic block, strength block,
thermal block, optional S-N curve, `weakness`, reference temperature
`references_k`, and `appearance`. `MaterialRecord::from_json_str` refuses a
non-`0.1.0` schema, non-finite/non-positive density and invalid appearance
channels; `at_temperature` refuses a shift when `references_k` is absent.

No new material values were added by this programme: the plan's broader
catalogue (6061/2024/5052 variants, stainless, Inconel, polymers, sandwiches,
etc.) is **not populated** because no traceable table was supplied in this
change; inventing numbers is prohibited (plan Part 0 rule 5). Entries can be
added later through the existing validated JSON format plus the extension
packet.

## Additive extension packet (`bb-material-ext/1`)

`MaterialExtension { schema_version, material_name, provenance,
temperature_tables, engineering_curve }`:

- `schema_version` must equal `bb-material-ext/1`; unknown fields and a future
  schema are refused.
- `PropertyProvenance { field, source, standard, table, note, uncertainty }`
  — `field`/`source` non-empty, optional uncertainty finite and non-negative.
- `TemperatureTable { property, unit, points: [{temperature_k, value}] }` —
  at least two strictly-increasing finite points; `lookup(temperature_k)`
  linearly interpolates **only inside the supplied range** and refuses
  extrapolation with `TemperatureOutOfRange` naming the requested value and
  the table range.
- `engineering_curve: Option<Vec<EngineeringPoint>>` and
  `engineering_to_true_plastic(points, e_pa)`:
  `true_stress = sigma_eng * (1 + eps_eng)`,
  `true_strain = ln(1 + eps_eng)`,
  `plastic_strain = true_strain - true_stress / E`.
  Requires finite values, `E > 0`, `eps_eng > -1`, and every point past yield
  (`plastic_strain >= -1e-12`); a pre-yield point is refused by index. This
  conversion is only valid before necking; callers must record that
  assumption.
- `to_json_pretty`/`from_json_str` validate on both paths.

## Appearance vs physical properties

`appearance` (base colour/roughness) is stored separately from physical
properties and is never consumed as a material property.

## Not implemented

- Broadened catalogue with cited values across the plan's categories.
- Composite card extras (ply thickness/layup/failure criteria fields live in
  existing composite module inputs, not in the material JSON).
- Fatigue/fracture/creep data fields beyond the existing `sn_curve` and the
  extension packet's curve/tables.
- Dedicated Material Workbench egui editor and material assignment wizard
  (only the headless schema/loader and workspace descriptors exist).
