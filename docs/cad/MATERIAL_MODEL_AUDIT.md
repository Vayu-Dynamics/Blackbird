# Material Model Audit

- Date: 2026-12-24
- Baseline: `44c835c` (`main`)
- Scope: `materials/*.json`, `blackbird-structures/src/material.rs`,
  `constitutive.rs`, `nonlinear.rs`, `composites.rs`, `thermal.rs`, and the
  UI Materials window.
- Programme reference: plan Parts 6–7 (engineering material database:
  metals/composites/polymers; property schema; per-property provenance;
  stress–strain curves with true/plastic conversion; temperature tables with
  no extrapolation; Material Workbench UI).

---

## 1. Current material database (`materials/`)

Six records, schema version `"0.1.0"`, flat files in `materials/`:

| File | Name | Category | Elastic | Strength | Thermal | S–N | Appearance |
|---|---|---|---|---|---|---|---|
| `al_6061_t6.json` | Al 6061-T6 | `isotropic_metal` | isotropic | isotropic | present | present | present |
| `al_7075_t6.json` | Al 7075-T6 | `isotropic_metal` | isotropic | isotropic | present | present | present |
| `steel_4130.json` | Steel 4130 | `isotropic_metal` | isotropic | isotropic | present (per schema) | present (per schema) | present |
| `steel_4340.json` | Steel 4340 | `isotropic_metal` | isotropic | isotropic | present (per schema) | present (per schema) | present |
| `ti_6al_4v.json` | Ti-6Al-4V | `isotropic_metal` | isotropic | isotropic | present (per schema) | present (per schema) | present |
| `cfrp_ud.json` | CFRP Unidirectional | `orthotropic_composite` | orthotropic | orthotropic | absent in sample | absent in sample | present |

No category directories, no schema directory, no polymers, no other
composites/ceramics/elastomers. There is no validated material database
index.

### 1.1 Actual schema of a record

`MaterialRecord` (`crates/blackbird-structures/src/material.rs`):

- `schema_version: String` (must match the loader's supported version)
- `name: String`, `category: String`, `source: String`
- `rho_kg_m3: f64`
- optional `elastic` (`IsotropicElastic`: `e_pa`, `nu`)
- optional `orthotropic_elastic` (`OrthotropicElastic`: `e1_pa`, `e2_pa`,
  `g12_pa`, `nu12`)
- optional `strength` (`IsotropicStrength`: `yield_pa`, `ultimate_pa`,
  `elongation`, `elongation_source` optional)
- optional `orthotropic_strength` (`OrthotropicStrength`: `xt_pa`, `xc_pa`,
  `yt_pa`, `yc_pa`, `s12_pa`)
- optional `thermal` (`ThermalProperties`: `alpha_per_k`, `k_w_mk`,
  `cp_j_kgk`)
- optional `references_k: Option<f64>` — temperature the recorded properties
  were measured at; `None` means a stated temperature shift has nothing to
  shift from
- `sn_curve: Vec<SnPoint>` (`cycles`, `stress_amplitude_pa`)
- `weakness: String`
- `appearance` (`base_color_rgb`, `roughness`, optional `alpha`)

No unknown-field allowance documented in this audit for material JSON; the
existing loader/validator is the authority for what is accepted.

### 1.2 Example data (Al 7075-T6)

`al_7075_t6.json` lists `source` as "MMPDS-01 (2003) Table 3.7.4.0(b) & ASM
Aerospace Specification Metals Inc. (7075-T6 sheet/plate)" with
`rho_kg_m3 = 2810`, `e_pa = 71.7 GPa`, `nu = 0.33`, yield 503 MPa, ultimate
572 MPa, elongation 0.11 with `elongation_source`, thermal constants, six
S–N points, weakness text, appearance. This is a real citable record with a
single combined source string.

`cfrp_ud.json` lists `source` as "CMH-17-2G Vol 2 & Tsai-Pagano / AS4-3501-6
Carbon/Epoxy Unidirectional Lamina", orthotropic elastic and strength values,
weakness text, appearance. No thermal block or `references_k`, no S–N curve.

## 2. Material loading, validation and temperature handling

- `load_material(name, dir)` and `list_materials(dir)` load from a materials
  directory; `MaterialError` enumerates failures (not-found, parse, schema,
  missing required property for a use, etc.).
- `MaterialRecord::at_temperature` applies a temperature shift only when
  `references_k` is present; otherwise it refuses (`MaterialError` / shift
  refusal) rather than guessing a reference temperature.
- `TemperatureShift` exists; `MATERIAL_SHIFT_MAX_ABS_K` bounds the shift.
- No property may be silently defaulted: strength/elastic blocks are
  `Option`, and callers such as `require_isotropic_elastic()` refuse when the
  needed block is missing.

## 3. Constitutive models and how material data enters them

### 3.1 `constitutive.rs`

- Public types: `StressStrainPoint`, `CurveBranch` (`Elastic`,
  `StrainHardening`), `StressStrainCurve`.
- Builders: `StressStrainCurve::from_material` (derives curve from
  `MaterialRecord` elastic/strength data) and `from_numbers`.
- Model: Ramberg–Osgood with 0.2% offset yield
  (`OFFSET_PLASTIC_STRAIN = 0.002`); chart points and yield line available.
- Not present: arbitrary user-tabulated stress–strain curves, true vs
  engineering strain/stress conversion utilities, cyclic/kinematic hardening
  branches, temperature-indexed curve families, curve provenance metadata.

### 3.2 `nonlinear.rs`

- Bilinear isotropic-hardening 1D von Mises return-mapping
  (`bilinear_plastic_1d`), using elastic modulus + yield + hardening
  parameters.
- Neo-Hookean uniaxial stress (hyperelastic) — parameters passed directly,
  not pulled from the material DB.
- Penalty node-to-surface Coulomb contact (friction coefficient supplied by
  scene/interface, not a material-DB property).
- Large-deflection cantilever gate.
- Not present: multilinear hardening, kinematic hardening (Armstrong–
  Frederick/Chaboche), temperature-dependent plasticity, viscous/creep
  models, general 3D return mapping beyond the 1D verification path.

### 3.3 `composites.rs`

- `PlySpec`, `PlyResult`, `LaminateResult`, `analyze_clt_laminate`.
- Classical laminate theory for in-plane lamina response; per-ply failure
  indices: Max Stress, Max Strain, Tsai-Wu, Hashin 2D (fiber and matrix
  modes); first-ply failure load factor across all implemented criteria.
- Consumes `OrthotropicElastic` and `OrthotropicStrength` from
  `MaterialRecord`.
- Not present: interlaminar/through-thickness failure criteria (2D only),
  delamination, ply-level temperature/moisture knockdown, 3D composite solid
  elements, progressive damage.

### 3.4 Fatigue / fracture / thermal

- `fatigue.rs` uses `sn_curve` points (S–N life gate).
- `fracture.rs` uses centre-crack K_I; fracture toughness is not a field in
  the current material schema.
- `thermal.rs` consumes thermal properties (`alpha_per_k`, `k_w_mk`,
  `cp_j_kgk`) for conduction and thermal-stress paths; no temperature tables.

## 4. Gaps against the programme's material requirements

| Programme requirement | Current state | Label | Gap |
|---|---|---|---|
| Broad engineering material DB across metals, composites, polymers | 6 metals/composite records; schema `0.1.0` | `prototype` | Add categories/directories, polymers and more records with cited sources; validation/index; do not fabricate data |
| Complete property schema (elastic, plastic, strength, thermal, fatigue, fracture, physical, appearance) | Core elastic/strength/thermal/S–N/appearance fields present; fracture toughness, plastic hardening params, physical/electrical/etc. absent | `prototype` | Extend schema with optional blocks; additive schema version; keep old records valid |
| Per-property provenance (source, standard, batch, notes, uncertainty) | One `source` string per material (plus `elongation_source` exception) | `prototype` / `design-only` for per-property | Schema change to allow per-property source objects with citation/notes; migration path for schema 0.1.0; Material Workbench display |
| Stress–strain curves from data | Ramberg–Osgood computed from material or numbers | `prototype` | Tabulated engineering curve input, true stress/strain and plastic strain conversion (with assumptions stated), multilinear isotropic/kinematic hardening cards tied to constitutive models |
| Temperature-dependent property tables | Single `references_k` + bounded temperature shift via `at_temperature`; refusal when no reference temperature | `prototype` | Tables of property vs temperature, interpolation policy, **refusal outside table range** (no extrapolation), per-property temperature provenance |
| Material Workbench UI | Materials window in `main.rs` (list, lines, swatch); appearance shown; no editing/provenance/curve/temperature views evidenced | `prototype` | Read-only or editable Material Workbench showing provenance, units, curves, temperature tables, validity and source |
| Material DB consumed by all CAE paths | Static uses `require_isotropic_elastic`; composite uses orthotropic; fatigue uses S–N; thermal uses thermal; nonlinear uses yield/hardening inputs | `implemented` (subset) | Wire new properties consistently and refuse missing properties by name; avoid appearance→physics confusion |
| Fail loudly on missing/invalid data | `MaterialError`, Option blocks, shift refusal when `references_k` absent | `implemented` | Preserve; new fields must also validate/refuse named fields |
| Units and reproducibility | SI units stored in field names (`_pa`, `_kg_m3`, etc.) | `implemented` | Document unit contract in schema; include material hash in receipts when material changes affect results |

## 5. Distinctions to keep

- **Appearance vs physical material**: `appearance` (`base_color_rgb`,
  `roughness`, optional `alpha`) is for rendering/GLB PBR only. It must never
  be used as a physical property or vice versa.
- **Yield threshold vs elastoplastic law**: `min_safety_factor_yield` in
  `StructResults` is a yield ratio computed from strength; it is not an
  elastoplastic solution. `nonlinear.rs` bilinear plasticity is a separate
  analysis path with its own assumptions.
- **Measured/cited property vs illustrative value**: every record must keep
  a citable `source`; new records must not invent values. Where a source
  does not give a property, leave it absent rather than filling a plausible
  number.
- **Room-temperature value vs temperature interpolation**: the current
  temperature shift is a scalar shift with a bound, not a property table;
  do not describe it as temperature-dependent material data.

## 6. Recommended next step (Milestone 6 in the roadmap)

Additive schema evolution (keep schema 0.1.0 loadable): per-property
provenance objects, optional tabulated temperature dependence with a strict
interpolation/range policy, optional stress–strain curve data with
true/plastic conversion helpers, optional plastic hardening/fracture fields,
and a Material Workbench that shows provenance and refuses out-of-range
lookups. Extend tests for schema round-trip, refusal of extrapolation,
missing-reference-temperature refusal, and curve conversion identities
before adding any new material records.
