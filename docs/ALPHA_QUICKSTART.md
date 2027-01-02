# Blackbird alpha — 5-minute quickstart

Blackbird is a headless physics simulator: most CLI commands print one JSON
object (pretty-printed) to **stdout**, with log lines on **stderr**; some
commands write files instead or as well, and `worker serve` runs a server.
The alpha bundle needs no installer — extract it and run — but features
that use Gmsh, FreeCAD/OCCT, or CalculiX need those external tools
installed separately (see `docs/KNOWN_LIMITATIONS.md`).

## 1. Get the bundle

**Windows (x64, MSVC)**

- Download `blackbird-alpha-0.1.0-win-x64.zip` (built with
  `scripts\package-alpha.ps1`; the same zip is attached to a CI run as the
  `blackbird-alpha-Windows-x64` artifact).
- Right-click → Extract All, then open PowerShell inside the extracted
  `blackbird-alpha-win-x64` folder.

**Linux (x64)**

- Download the `blackbird-alpha-Linux-x64` artifact from the latest
  GitHub Actions CI run (opens as a zip that contains
  `blackbird-alpha-0.1.0-linux-x64.tar.gz`), extract it, and
  `tar xzf blackbird-alpha-0.1.0-linux-x64.tar.gz`.
- Or build it yourself: `./scripts/build-linux.sh headless` puts the
  binary at `target/release/blackbird`; `scripts/package-alpha.sh` makes
  the same tarball.

The bundle contains: `blackbird(.exe)`, `blackbird-ui(.exe)` (the optional
desktop GUI), `QUICKSTART.md` (this file), `README.md`, `VERSION.json`,
`LICENSE` (Apache-2.0), `NOTICE`, `licenses/fonts/OFL.txt` and
`licenses/fonts/NOTICE.md` (bundled UI fonts, SIL OFL 1.1; UI bundles
only), two example scenes in `examples/`, the `materials/*.json` library structures scenes load at runtime, the referenced `docs/` pages (`KNOWN_LIMITATIONS`, `MODULE_MAP`, `VALIDATION_GATES`, `KERNEL_MODS`, `SCRIPTING`), `Mods.md`, and `scripts/examples/polar_sweep.rn`. A `.sha256` sidecar sits next to the archive for download verification. Windows also has `launch-gui.cmd`; Linux has `launch-gui.sh`,
`blackbird.desktop` and `blackbird.svg`.

Running from a source checkout instead of the bundle? The same scenes live at `crates/blackbird-core/templates/first_flight_naca0012.json` and `cases/wing_vlm_re1e6/scene.json` — substitute those paths below.

If the bundle was built CLI-only (`-SkipUi` / `BLACKBIRD_SKIP_UI=1`),
`VERSION.json` says `"ui_included": false` and the GUI binary and launcher
and `licenses/fonts/` are absent; `blackbird-ui` can still be built
from source.

## 2. Check your machine, then run one simulation (about 2 minutes)

First ask the doctor what this machine can run. Plain `doctor` only
reports; `--for <profile>` gates, exiting 4 and naming what is missing
when that workflow cannot run yet:

```bash
./blackbird doctor                  # READY / NOT READY per workflow
./blackbird doctor --for aero       # CPU aerodynamics: no external tools
./blackbird doctor --for bracket    # L-bracket FEA: needs OCCT/FreeCAD + Gmsh
./blackbird doctor --for gpu-lbm    # GPU LBM: needs a wgpu adapter
```

PowerShell (Windows):

```powershell
.\blackbird.exe --version
.\blackbird.exe run examples\first_flight_naca0012.json
```

Linux:

```bash
./blackbird --version
./blackbird run examples/first_flight_naca0012.json
```

You should see `blackbird 0.1.0`, then a JSON object with `receipt` and
`results`. Look for these numbers in `receipt.headline_coefficients`:

- `cl` ≈ **0.4355**, `cd` ≈ **0.00678** (NACA 0012, 2D panel + boundary
  layer, Re = 1e6, attached flow).

Run the 3D wing example and an airfoil polar next:

```powershell
.\blackbird.exe run examples\wing_vlm_re1e6.json
.\blackbird.exe polar --airfoil 0012 --alpha-start 0 --alpha-end 8 --alpha-step 2
```

- `wing_vlm_re1e6` (VLM, 3D wing): `cl` ≈ **0.3769**, `cd` ≈ **0.00735**,
  `attached_flow: true`.
- `polar` prints `points[]` with `alpha_deg`, `cl`, `cd` per angle.

Watch the `receipt` block: `solver`, `status: "completed"`, `scene_hash`
and `results_hash`. The same scene with the same seed always produces the
same hashes — that is the determinism contract.

Optional health check (takes a few minutes):

```powershell
.\blackbird.exe verify --list-groups
.\blackbird.exe verify --group canonical,airfoil,scene
```

### Optional desktop GUI

The GUI opens the same scenes and runs no simulation logic of its own.
It needs a display and a GPU adapter (wgpu/Vulkan/DX12); on a headless
machine use the CLI.

```powershell
.\blackbird-ui.exe --version
.\blackbird-ui.exe --scene examples\first_flight_naca0012.json
# or: .\launch-gui.cmd
```

```bash
./blackbird-ui --version
./blackbird-ui --scene examples/first_flight_naca0012.json
# or: ./launch-gui.sh
```

On Linux, `blackbird.desktop` can be copied to
`~/.local/share/applications/` and `blackbird.svg` to
`~/.local/share/icons/` for a menu entry; keep the bundle folder together
so the desktop entry can find `blackbird-ui` beside it.

## 3. What the numbers mean (honest status)

| Area | State |
|---|---|
| 2D panel + integral boundary layer (airfoil polars) | Built; matches XFoil references within the airfoil gates; attached flow only (around −5°..10°) |
| 3D VLM wing (sweep, dihedral, ground effect, sideslip, gusts), BEMT propwash, unsteady stall | Built; scene gates green |
| Structured / Gmsh-unstructured RANS | Built on demo and imported meshes; **drag-only** headline; **S3** block-in-channel **PASS** (`c2 = 0.834% < 3%`); **S2** (Ladson drag) remains **RED** and documented |
| GPU LBM external flow | Built; accuracy gate **S4** (cylinder drag) is **RED** (resolution limit: ~8,333 cells/D needed) |
| CPU LBM Poiseuille, GPU benchmark | Verification / benchmark only, not a body-flow solver |
| Structures FEA, modal, thermal, buckling, fatigue, fracture, rigid bodies, terrain/contact | Built; crate and `verify` gates |
| Electromagnetics, circuits, optimisation, design studies | Built as library / `struct` / `opt` / `multiphysics` / `study` commands |
| GUI | Optional desktop app (`blackbird-ui`), included in the alpha bundle with `launch-gui` scripts + Linux `.desktop`; built and tested headlessly in CI, not interactively verified in CI |

The full honest breadth map (78 modules, DONE/PARTIAL/MISSING counts,
and which gates are red) is `docs/MODULE_MAP.md` in the repository. Never
treat a red gate as passed.

## 4. If it crashes (crashes are data)

Logs and backtraces go to **stderr**; results go to stdout. The job queue
/ journal runtime state lives in `.blackbird/` and `jobs/` under the
folder you run the command from.

If a command fails or crashes, capture stderr to a file and send it back:

```powershell
$env:RUST_BACKTRACE=1
.\blackbird.exe run examples\wing_vlm_re1e6.json 2> blackbird-crash.log
```

```bash
RUST_BACKTRACE=1 ./blackbird run examples/wing_vlm_re1e6.json 2> blackbird-crash.log
```

Send back: `blackbird-crash.log`, the scene `.json` you ran,
`blackbird --version` output, and your OS (Windows or Linux). Open an
issue on the repository (or hand the files to Kalpajit). Do not include
secrets or credentials.

## 5. Where to go next

- Scene format, solvers and receipts: `README.md` and `AGENTS.md`.
- Module breadth: `docs/MODULE_MAP.md`.
- Extensions (mods) and kernel RAM: `docs/KERNEL_MODS.md`, `Mods.md`.
- Scripting: `docs/SCRIPTING.md`, `scripts/examples/polar_sweep.rn`.
- Validation gates: `docs/VALIDATION_GATES.md`.
