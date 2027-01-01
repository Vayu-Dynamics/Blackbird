# SU2 8.6.0 "Harrier" Clean-Room Engineering Study for Project Blackbird

- **Upstream reference inspected (read-only, gitignored at `/study/SU2/`):** `https://github.com/su2code/SU2`, commit **`f2ebfbe`** (`2026-12-26`), version **8.6.0 "Harrier"**
- **Upstream license:** **GNU LGPL v2.1** (`LICENSE.md`)
- **Clean-room boundary:** Zero SU2 source code is copied, translated line-by-line, linked, or vendored into Blackbird's Apache-2.0 `crates/`. Every design below reimplements **published mathematical algorithms and software architectures** independently in pure Rust.
- **Target Blackbird crates:** `blackbird-solvers`, `blackbird-core`, `blackbird-structures`, `blackbird-opt`, `blackbird-cluster`, `blackbird-gpu`, `blackbird-cli`.
- **Primary goals:**
  1. Close Blackbird's remaining **`S2` (Ladson NACA 0012 `Re = 6e6`)** drag-count gap (`+45.6` counts → `<= 5` counts) and make 2nd-order RANS rock-solid on sharp corners (fixing the `cl` sign flip we just observed on `S3` 2nd-order at 250 iters).
  2. Gain **10×–50× convergence speedups** over segregated SIMPLE via coupled implicit pseudo-time stepping (`FGMRES` / `FGCRODR` + `ILU(0)` + adaptive CFL + agglomeration multigrid).
  3. Extend Blackbird from incompressible/low-Mach laminar/RANS into **compressible transonic/supersonic**, **SA-neg / SST-2003m sustaining**, **discrete adjoint shape optimization**, and **production multizone FSI/CHT**.

---

## 1. Executive Architecture Comparison: SU2 vs. Project Blackbird Today

| Capability | SU2 8.6.0 "Harrier" (`f2ebfbe`) | Blackbird (`b0b8973`) | Gap / Priority |
|---|---|---|---|
| **Mesh topology** | Edge-based **median dual-grid** FVM (`CDualGrid`, `CEdge`, `CPoint`) + optional FEM/DG | Cell-centred FVM (`UnstructuredFluidMesh` in `unstructured_rans.rs`) | **P1:** Edge-based residual assembly cuts flux evals & memory bandwidth |
| **Incompressible low-Mach solver** | Coupled **artificial compressibility** (`CUpwFDSInc_Flow`, `BetaInc2`) + exact block Jacobians | Segregated SIMPLE (pressure-correction Poisson + momentum) | **P0:** Coupled AC or Rhie-Chow implicit speeds up `S2` dramatically |
| **Compressible fluxes** | Roe, Low-Dissipation Roe (`roe_low_dissipation`), HLLC, AUSM+up, SLAU/SLAU2, JST centered | Incompressible / low-Mach FVM only | **P1:** Add clean-room Roe-entropy-fix + SLAU2 for `M = 0..5+` |
| **MUSCL & slope limiters** | Unified `CLimiterDetails` trait: Barth-Jespersen, Venkatakrishnan, Van Albada, Nishikawa **R3/R4/R5** smooth limiters + `kappa`-MUSCL | Basic 2nd-order upwind (oscillated on sharp `S3` block corner!) | **P0:** Venkatakrishnan + Nishikawa R3 immediately stabilizes 2nd-order |
| **Viscous face gradients** | Average Green-Gauss / WLS + **edge-normal non-orthogonal correction** (`CAvgGrad_Base::CorrectGradient`) | Standard face-gradient projection | **P0:** Essential for accurate skin friction `Cf` & `S2` airfoil drag |
| **Turbulence models** | **SA-neg** (`cn1=16`), SA-Edwards, **SST-1994 / SST-2003m** + sustaining ambient terms (`SST-SUST`), Langtry-Menter transition | SA + k-omega SST (no SA-neg, no SST-SUST ambient terms) | **P0:** SA-neg eliminates negative `nu_tilde` clipping stalls in `S2` |
| **Linear solvers** | Block-sparse `CSysMatrix` + **FGMRES**, **FGCRODR** (deflated!), BiCGSTAB, CG, ILU(0)/LU-SGS, nested preconditioning | Dense/direct `faer`, PCG (`SSOR`/`ILU(0)`), WGSL `gpu_pcg_solve_f32` | **P0:** Add block-CSR `FGMRES` + `ILU(0)` (and later `FGCRODR`) |
| **Acceleration** | **FAS agglomeration multigrid** (`CMultiGridIntegration`) with adaptive EMA damping + Full-MG startup promotion (`CONVERGENCE` / `STAGNATION`) | Single-grid pseudo-time / SIMPLE loop | **P1:** Biggest wall-clock win for `S2` (3.9M-cell Ladson!) |
| **Time integration** | Implicit Backward-Euler + Dual-time stepping (`DT_STEPPING_2ND`) + adaptive CFL | Steady SIMPLE / explicit subcycling (`explicit.rs`) | **P1:** Dual-time BDF2 + adaptive CFL for unsteady vortex shedding |
| **Adjoints / Optimization** | Discrete adjoint (`CDiscAdjSolver`) via reverse-mode AD + continuous adjoint (`CAdjNSSolver`) | FD gradient optimizer (`robustness.rs`) + POD ROM (`rom.rs`) | **P2:** Reverse-mode / hand-differentiated adjoint unlocks 100-var shape opt |
| **Mesh deformation** | `SU2_DEF` linear-elasticity + RBF/FFD surface deformation | Wendland C2 RBF volumetric morphing (`morph.rs`) | **P2:** Add linear-elasticity fallback for large boundary-layer rotations |
| **Multizone coupling** | Typed interface layer (`CFlowTractionInterface`, `CDisplacementsInterface`, `CConjugateHeatInterface`, `CSlidingInterface`, `CMixingPlaneInterface`) | Partitioned Aitken FSI (`fsi_coupled.rs`) + CHT helper | **P2:** Unify onto a single `MultizoneInterface` trait |

---

## 2. Deep-Dive Findings: What to Implement & Exact Algorithms

### 2.1 P0 — Slope Limiters & MUSCL Reconstruction (Fixes 2nd-Order `S3` Oscillation & Sharp Shocks)
- **SU2 reference studied:** `SU2_CFD/include/limiters/CLimiterDetails.hpp` (`LimiterHelpers`, `CLimiterDetails<LIMITER::BARTH_JESPERSEN>`).
- **Why Blackbird needs it:** On `S3` (`block_channel`), switching `use_second_order_convection = true` caused `cd` to oscillate (`[7.08, 7.11, 6.78]`) and `cl` to flip sign (`+0.322 → +0.007 → -0.079`) because unbounded 2nd-order reconstruction generates spurious overshoots around the 90° sharp corners of the square block.
- **Mathematical formulation to implement (new module `crates/blackbird-solvers/src/limiters.rs`):**
  1. **$\kappa$-MUSCL reconstruction increment** along edge $i \to j$ with half-edge vector $\mathbf{h}_{ij} = \tfrac{1}{2}(\mathbf{x}_j - \mathbf{x}_i)$:
     $$\Delta_{\text{cent}} = \tfrac{1}{2}(u_j - u_i), \quad p = \nabla u_i \cdot \mathbf{h}_{ij}, \quad \Delta_{\text{upw}} = p - \Delta_{\text{cent}}$$
     $$\delta_{ij}^{(\kappa)} = (1 - \kappa)\,\Delta_{\text{upw}} + (1 + \kappa)\,\Delta_{\text{cent}}, \quad \kappa \in [-1, 1]$$
     Using $\kappa = 0$ (Fromm) or $\kappa = \tfrac{1}{3}$ (3rd-order upwind-biased) reduces numerical diffusion sharply on smooth airfoil boundary layers (`S2`).
  2. **Venkatakrishnan smooth limiter** (for steady convergence without limit-cycle chattering):
     $$\phi(p, \Delta) = \frac{\Delta(\Delta + p) + \varepsilon^2 + \Delta p}{\Delta(\Delta + p) + \varepsilon^2 + 2p^2}$$
     where $\Delta = u_{\max/\min} - u_i$ over the immediate neighbor stencil, and $\varepsilon^2 = (K \cdot h)^3$ with mesh-scale length $h$ and user parameter $K \in [0.3, 5.0]$.
     *Critical anti-floor note:* enforce a **named constant** `LIMITER_SCALE_EPS` only when $|\Delta| = |p| = 0$ (zero gradient returns $\phi = 1.0$ directly without dividing).
  3. **Nishikawa R3/R4/R5 smooth limiters** (higher-order smooth alternatives used in SU2 8.6.0 for steady implicit Newton-Krylov convergence):
     $$D_p = |\Delta|, \quad D_m = |p|; \quad \text{if } D_p > 2 D_m \implies \phi = 1$$
     $$\phi_{R3} = \frac{D_p^3 + \varepsilon_p + D_p(4 D_m^2)}{D_p^3 + \varepsilon_p + D_m(\Delta^2 + 4 D_m^2)}$$
     **Why R3 beats Barth-Jespersen:** $C^1$-continuous everywhere, preventing Newton/Krylov Jacobian stalling at $10^{-4}$ residuals!
- **Blackbird integration:** Wire `LimiterKind::{None, BarthJespersen, Venkatakrishnan, VanAlbada, NishikawaR3}` into `UnstructuredRansConfig` and apply per-cell $\phi_i = \min_{j \in \mathcal{N}(i)} \phi(p_{ij}, \Delta_{i,\text{extremum}})$ before evaluating convective face states.
- **Expected test gate:** `S3` with `use_second_order_convection = true` + `Venkatakrishnan` should converge monotonically with `|cl|/cd < 1%` AND `c2 < 3%` (and no sign flip!).

---

### 2.2 P0 — Non-Orthogonal Viscous Gradient Correction (Fixes `Cf` & `S2` Airfoil Drag)
- **SU2 reference studied:** `SU2_CFD/src/numerics/flow/flow_diffusion.cpp` (`CAvgGrad_Base::CorrectGradient`).
- **Why Blackbird needs it:** On stretched O-grids around NACA 0012 (`S2`), simple arithmetic averaging $\overline{\nabla q} = \tfrac{1}{2}(\nabla q_i + \nabla q_j)$ decouples odd-even nodes (checkerboarding) and under-predicts wall-normal velocity gradients when edges are skewed.
- **Exact algorithm:**
  Let $\mathbf{e}_{ij} = \mathbf{x}_j - \mathbf{x}_i$ and $d_{ij}^2 = \|\mathbf{e}_{ij}\|^2 > 0$. Correct the face gradient along the edge direction with the exact compact two-point difference:
  $$\nabla q_{ij}^{\text{corr}} = \overline{\nabla q} - \left(\overline{\nabla q} \cdot \mathbf{e}_{ij} - (q_j - q_i)\right)\frac{\mathbf{e}_{ij}}{d_{ij}^2}$$
- **Blackbird integration:** Add `correct_face_gradient(mean_grad, q_i, q_j, edge_vec)` inside `blackbird-solvers/src/unstructured_rans.rs` (10 lines, zero allocations, fail loudly if `d_ij^2 <= 0.0`).
- **Validation:** Check Poiseuille/Couette exact linear/quadratic profile on a **skewed** quad mesh (`skewness = 0.6`) — error must match exact analytic `du/dy` within `< 1e-12` (linear) and `< 1e-4` (quadratic).

---

### 2.3 P0 — Coupled Artificial Compressibility Incompressible FDS (`CUpwFDSInc_Flow`)
- **SU2 reference studied:** `SU2_CFD/src/numerics/flow/convection/fds.cpp` (`CUpwFDSInc_Flow`) and `centered.cpp` (`CCentLaxInc_Flow`).
- **Why Blackbird needs it:** Segregated SIMPLE spends most iterations enforcing $\nabla \cdot \mathbf{u} = 0$ weakly through under-relaxed pressure correction (`alpha_p ~ 0.2..0.3`). At high aspect ratio (`S2` boundary layers: `AR ~ 1000`), SIMPLE stalls.
- **Exact mathematical formulation (Chorin–Turkel artificial compressibility + Roe-style FDS):**
  Introduce artificial compressibility parameter $\beta^2$ (scaled locally to $\max(u^2, \varepsilon_\beta U_\infty^2)$) so the incompressible system becomes **hyperbolic in pseudo-time**:
  $$\frac{\partial \mathbf{V}}{\partial \tau} + \Gamma^{-1} \nabla \cdot \mathbf{F}(\mathbf{V}) = \text{viscous} + \text{source}, \quad \mathbf{V} = [p, u, v, (w), (T)]^T$$
  Projected inviscid face flux with area vector $\mathbf{n} = A\hat{\mathbf{n}}$:
  $$\mathbf{F}_n = \begin{bmatrix} \beta^2 (\mathbf{u}\cdot\mathbf{n}) \\ \rho u (\mathbf{u}\cdot\mathbf{n}) + p n_x \\ \rho v (\mathbf{u}\cdot\mathbf{n}) + p n_y \\ \rho w (\mathbf{u}\cdot\mathbf{n}) + p n_z \end{bmatrix}$$
  Preconditioned wave speeds:
  $$\lambda_{0,1(,2)} = U_n, \quad \lambda_{\pm} = U_n \pm c_\beta A, \quad c_\beta = \sqrt{\beta^2 + \text{scaled } U_n^2/4}$$
  (Note: also supports variable-density ideal-gas enthalpy coupling $\partial \rho/\partial h = -\rho / (T c_p)$ for **low-Mach conjugate heat transfer & combustion**!)
- **Blackbird integration:** Create `crates/blackbird-solvers/src/inc_ac_fvm.rs` as an **opt-in coupled solver** behind `UnstructuredRansConfig` (leaving existing SIMPLE untouched until AC passes Poiseuille, lid-driven cavity, `S3`, and `S2` gates!).
- **Expected payoff:** Paired with implicit backward-Euler + `FGMRES` + `ILU(0)`, **10×–30× fewer nonlinear iterations** on `S2` airfoil meshes!

---

### 2.4 P0 — Turbulence Hardening: **SA-neg** & **SST-2003m Sustaining Terms (`SST-SUST`)**
- **SU2 reference studied:** `SU2_CFD/include/numerics/turbulent/turb_sources.hpp` (`CSAVariables`, `CSourceBase_TurbSA`, `CSourcePieceWise_TurbSST`) and `SU2_CFD/src/solvers/CTurbSSTSolver.cpp`.
- **Two critical bugs SU2 solves cleanly that directly affect `S2`:**
  1. **Spalart-Allmaras Negative (`SA-neg`):** In standard SA, transient undershoots push $\tilde{\nu} < 0$; hard clipping `nu_tilde.max(0.0)` destroys smoothness and stalls residuals around `1e-4`. SA-neg allows $\tilde{\nu} < 0$ cleanly using:
     $$\chi = \frac{\tilde{\nu}}{\nu}, \quad f_n = \frac{c_{n1} + \chi^3}{c_{n1} - \chi^3} \ (c_{n1} = 16.0), \quad \nu_{\text{eff}} = \nu + f_n \tilde{\nu}$$
     with negative production/destruction $P_{\text{neg}} = c_{b1}(1 - c_{t3})\Omega \tilde{\nu}$ and $D_{\text{neg}} = -c_{w1}(\tilde{\nu}/d)^2$ (plus implicit diagonal Jacobian contribution!).
  2. **Menter `SST-2003m` with Ambient Sustaining Terms (`SST-SUST`):** Far from bodies in external aerodynamics (`S2`!), free-stream $k$ and $\omega$ decay artificially before reaching the wing leading edge! Adding Spalart–Rumsey sustaining terms:
     $$S_{k,\text{amb}} = +\beta^* k_{\text{amb}} \omega_{\text{amb}}, \quad S_{\omega,\text{amb}} = +\beta_2 \omega_{\text{amb}}^2$$
     keeps freestream eddy viscosity physically constant from the farfield to the airfoil leading edge!
  3. **Exact `SST-1994` vs `SST-2003m` constants** verified in SU2:
     - $\sigma_{k1} = 0.85,\ \sigma_{k2} = 1.0,\ \sigma_{\omega 1} = 0.5,\ \sigma_{\omega 2} = 0.856$
     - $\beta_1 = 0.075,\ \beta_2 = 0.0828,\ \beta^* = 0.09,\ a_1 = 0.31$
     - `V2003`: $\gamma_1 = 5/9,\ \gamma_2 = 0.44$, production limiter $c_{\text{lim}} = 10.0$ (vs $20.0$ in `V1994`).
  4. **Axisymmetric diffusion diagonal-dominance rule:** keep only the `v > 0` Jacobian part (`max(v, 0.0)`) so negative radial velocity does not destroy M-matrix diagonal dominance.
- **Blackbird integration:** Add `SaVariant::Negative` and `sst_sustaining: Option<(f64, f64)>` (`k_amb`, `omega_amb`) directly into `blackbird-solvers/src/unstructured_rans.rs` (small, surgical edit + unit test proving `k`/`omega` stay constant on a uniform freestream mesh!).

---

### 2.5 P0 — Block-Sparse Linear Solver Suite (`FGMRES` + `FGCRODR` + `ILU(0)` + `LU-SGS`)
- **SU2 reference studied:** `Common/include/linear_algebra/CSysSolve.hpp`.
- **Why Blackbird needs it:** Solving coupled `(p, u, v, w, E)` or `(k, omega)` block systems requires a **nonsymmetric Krylov solver** with **variable (flexible) preconditioning** — PCG only works on symmetric positive-definite matrices!
- **Data structures & clean-room Rust implementation (new module `crates/blackbird-solvers/src/krylov.rs`, reusing `blackbird-core::ooc` CSR style):**
  1. **`BlockCsr<const B: usize>`:** row pointers `row_ptr: Vec<usize>`, column indices `col_idx: Vec<usize>`, dense `B×B` blocks `vals: Vec<[[f64; B]; B]>` (for `B=4` 2D AC/Euler, `B=5` 3D AC/Euler, `B=2` SST). Cache-aligned, branchless tiny `B×B` mat-vec.
  2. **`FGMRES(m)`** (Saad 1993): maintains orthonormal basis $V_{m+1}$, preconditioned vectors $Z_m$ (so inner preconditioner may vary nonlinearly!), upper Hessenberg $H$, Givens rotations, and supports **both `Relative` (`tol * ||b - Ax_0||`) and `Absolute` (`tol * ||b||`)** stopping criteria.
  3. **`FGCRODR(m, k)`** (Parks et al. 2006 — SU2's secret weapon for steady convergence!): recycles the `k` smallest harmonic Ritz vectors across consecutive nonlinear Newton/pseudo-time steps, slashing FGMRES iterations by **2×–4×** on stiff high-AR grids!
  4. **Preconditioners:**
     - **Block `ILU(0)`** (exact block LU factorization on the sparsity pattern with `B×B` small pivot inversions).
     - **Symmetric `LU-SGS`** (zero extra memory — sweeps forward `(i = 0..N)` and backward `(i = N..0)` using only diagonal + off-diagonal blocks; ideal for **6 GB RTX 3050 VRAM** or huge 3.9M-cell `S2`!).
  5. **Reuse note:** Can share `BlockCsr` dot/axpy traits with `blackbird-gpu/src/linalg.rs` for future GPU-accelerated `FGMRES`!

---

### 2.6 P1 — Compressible Transonic & Hypersonic Fluxes (Roe, Low-Dissipation Roe, SLAU2)
- **SU2 reference studied:** `SU2_CFD/src/numerics/flow/convection/roe.cpp`, `ausm_slau.cpp`.
- **What to implement (new module `crates/blackbird-solvers/src/compressible_flux.rs`):**
  1. **Roe Flux-Difference Splitting** with Roe-averaged density, velocity, enthalpy, and speed of sound:
     $$R = \sqrt{\rho_R/\rho_L}, \quad \tilde{\rho} = R\rho_L, \quad \tilde{\mathbf{u}} = \frac{R\mathbf{u}_R + \mathbf{u}_L}{R+1}, \quad \tilde{H} = \frac{R H_R + H_L}{R+1}, \quad \tilde{a}^2 = (\gamma-1)(\tilde{H} - \tfrac{1}{2}\|\tilde{\mathbf{u}}\|^2)$$
     Guard loudly if $\tilde{a}^2 \le 0$ (strong rarefaction/vacuum — return structured error instead of `NaN`!). Add **Harten–Hyman entropy fix** near sonic points ($|\lambda| < \delta$) and optional **Ducros / Jameson low-dissipation sensor** (`roe_low_dissipation`) so low-Mach regions ($M < 0.1$) don't suffer $O(1/M)$ acoustic dissipation!
  2. **SLAU2 / AUSM+up** (Shima & Kitamura 2011; Liou 2006):
     - Carbuncle-free at hypersonic bow shocks (`M > 5`) AND smooth down to incompressible (`M = 0.01`) without preconditioning!
     - Use analytical flux Jacobians where available or Roe Jacobian approximation for implicit LHS stability (matches SU2's `ApproximateJacobian` pattern).
  3. **Validation gates:** Sod shock tube (`t = 0.2`), Mach 0.8 NACA 0012 transonic bump, Mach 3.0 oblique shock angle ($\theta$-$\beta$-$M$ relation `< 0.5%`), and $M = 0.01$ incompressible limit recovering `Cl`/`Cd`.

---

### 2.7 P1 — Agglomeration FAS Multigrid + Adaptive Damping & Full-MG Startup
- **SU2 reference studied:** `SU2_CFD/src/integration/CMultiGridIntegration.cpp`.
- **Why Blackbird needs it:** Single-grid solvers drop low-frequency error modes at rate $O(1 - c h^2)$. On the ~3.9M-cell Ladson `S2` mesh, multigrid reduces iteration counts by **10×–30×**.
- **Clean-room design (new module `crates/blackbird-solvers/src/multigrid.rs`):**
  1. **Seeded isotropic/anisotropic face-area agglomeration:** coarsen fine cells into super-cells by pairing each ungrouped seed with its neighbor sharing the **largest face area** (crucial for stretched boundary layers!). Coarsened volume = sum of fine volumes; coarse face area vector = vector sum of constituent fine face vectors (guarantees discrete geometric conservation!).
  2. **FAS (Full Approximation Scheme) V/W-cycle:**
     - Restrict conservative state $\mathbf{U}_H = \sum \frac{V_h}{V_H} \mathbf{U}_h$ and residual $\mathbf{R}_H = \alpha_R \sum \mathbf{R}_h$.
     - Compute forcing term $\mathbf{F}_H = \mathbf{R}_H(\mathbf{U}_H) - \text{restrict}(\mathbf{R}_h)$.
     - Smooth on coarse grid, then prolongate damped correction $\mathbf{U}_h \leftarrow \mathbf{U}_h + \alpha_P (\mathbf{U}_H^{\text{new}} - \mathbf{U}_H)$.
  3. **Adaptive damping via EMA cross-cycle ratio** (directly inspired by SU2's `applyGlobalTrend`):
     - Track exponential moving average of residual ratio $r = \|R_k\| / \|R_{k-1}\|$.
     - If $r \ge 1.05$ (diverging): multiply $\alpha_R, \alpha_P$ by `0.92`; if $r < 0.95$ (converging): multiply by `1.02`; clamp strictly to `[0.10, 0.90]`.
  4. **Full-MG startup promotion** (solve coarse→medium→fine): promote automatically on either `log10(R) <= log10(R_start) - drop` (`CONVERGENCE`) or `N_stall` consecutive iterations with `log10(R_k / R_{k-1}) >= log10(stall_tol)` (`STAGNATION`).

---

### 2.8 P2 — Discrete Adjoint & Sensitivity Architecture (`CDiscAdjSolver` Pattern)
- **SU2 reference studied:** `SU2_CFD/src/solvers/CDiscAdjSolver.cpp`, `CDiscAdjFEASolver.cpp`, `CDiscAdjMeshSolver.cpp`.
- **Why Blackbird needs it:** `blackbird-opt/src/robustness.rs` currently uses finite-difference gradients ($O(N_{\text{dv}})$ full CFD solves per optimization step). With 50 airfoil/wing shape variables, FD costs 51 CFD solves per step; **adjoint costs 1 primal + 1 linear adjoint solve** regardless of $N_{\text{dv}}$!
- **Pure-Rust implementation roadmap (no C++ CoDiPack needed):**
  1. Start with **exact hand-differentiated / tiny reverse-tape dual number** module in `crates/blackbird-opt/src/adjoint.rs` (computes $\left(\frac{\partial R}{\partial U}\right)^T \psi = \left(\frac{\partial J}{\partial U}\right)^T$ reusing our new `BlockCsr` + `FGMRES`!).
  2. Chain shape sensitivity: $\frac{dJ}{d\alpha} = \frac{\partial J}{\partial X}\frac{\partial X}{\partial \alpha} - \psi^T \frac{\partial R}{\partial X}\frac{\partial X}{\partial \alpha}$ using `blackbird-structures::morph` (RBF sensitivity matrix $\partial X / \partial \alpha$ is analytic!).
  3. Validate gradient accuracy against **complex-step** (`Im(f(x + ih))/h`, exact to `1e-13`!) and central finite differences on a 2D airfoil `Cd`/`Cl` objective!

---

### 2.9 P2 — Linear-Elasticity Mesh Deformation & Typed Multizone Interfaces
- **SU2 references studied:** `SU2_DEF/src/SU2_DEF.cpp`, `SU2_CFD/include/interfaces/` (`CFlowTractionInterface`, `CDisplacementsInterface`, `CConjugateHeatInterface`, `CSlidingInterface`, `CMixingPlaneInterface`).
- **What to adopt in Blackbird:**
  1. **Mesh deformation fallback:** Keep fast Wendland C2 RBF (`blackbird-structures/src/morph.rs`) for smooth deformations, and add **inverse-volume-stiffened linear elasticity** (stiffness $E_{\text{cell}} \propto V_{\text{cell}}^{-p}$, $p \in [0.5, 1.0]$) reusing `blackbird-structures::solve_opt` so tiny boundary-layer cells translate rigidly while large farfield cells absorb the strain — preventing inverted boundary-layer cells under large wing deflection / flap rotation!
  2. **Unified `MultizoneInterface` trait** in `crates/blackbird-solvers/src/interface.rs`:
     - `transfer_traction` (CFD → Structures, reusing `fsi_coupled.rs` conservative RBF)
     - `transfer_displacement` (Structures → CFD)
     - `transfer_conjugate_heat` (wall $T$ and $q''$ with Robin relaxation $q_w = h_c (T_{\text{solid}} - T_{\text{fluid}})$ for unconditional stability!)
     - `transfer_mixing_plane` (circumferential averaging between rotor/stator stages for turbomachinery / `VBM`!).

---

## 3. Recommended Clean-Room Implementation Order

| Wave | Module / File | Target Outcome | Effort | Unblocks |
|---:|---|---|---:|---|
| **1 (P0)** | `blackbird-solvers/src/limiters.rs` + `unstructured_rans.rs` | `kappa`-MUSCL + Venkatakrishnan + Nishikawa R3 + `correct_face_gradient` | Small (~300 LOC) | Stabilizes 2nd-order `S3` (`cl` sign flip) & sharp-corner/airfoil `Cf` |
| **2 (P0)** | `blackbird-solvers/src/unstructured_rans.rs` | `SA-neg` (`cn1=16`) + `SST-2003m` ambient sustaining terms (`SST-SUST`) | Small (~200 LOC) | Fixes `nu_tilde` clipping stalls & freestream decay in `S2` |
| **3 (P0)** | `blackbird-solvers/src/krylov.rs` | `BlockCsr<B>`, `FGMRES(m)`, `FGCRODR(m, k)`, block `ILU(0)`, `LU-SGS` | Medium (~700 LOC) | Required backbone for AC, compressible, MG smoothers & adjoints |
| **4 (P0)** | `blackbird-solvers/src/inc_ac_fvm.rs` | Coupled artificial-compressibility incompressible FDS + exact Jacobians | Medium (~600 LOC) | 10×–30× faster convergence on `S2` Ladson airfoil |
| **5 (P1)** | `blackbird-solvers/src/multigrid.rs` | Face-area agglomeration FAS V-cycle + adaptive EMA damping + Full-MG startup | Medium (~600 LOC) | Enables practical 1M–4M-cell `S2` runs on workstation RAM |
| **6 (P1)** | `blackbird-solvers/src/compressible_flux.rs` | Roe (+ Harten-Hyman entropy fix + Ducros sensor) & SLAU2 | Medium (~500 LOC) | Transonic / supersonic / hypersonic capability |
| **7 (P2)** | `blackbird-opt/src/adjoint.rs` + `blackbird-solvers/src/interface.rs` | Discrete adjoint gradients + unified FSI/CHT/mixing-plane interface | Large (~1,000+ LOC) | Fast aerodynamic shape optimization & multiphysics coupling |

---

## 4. Verification Plan for Every New Module (Apache-2.0 Clean-Room Gates)

- **Limiters:** Uniform-field preservation (`phi == 1`), linear-field exactness (`||error|| < 1e-12`), monotonic step/S3 sharp-corner shock/corner capture without overshoot.
- **Gradient correction:** Exact linear velocity gradient recovery on skewed quad/tet meshes (`skewness = 0.6`).
- **SA-neg / SST-SUST:** Zero freestream eddy-viscosity decay over 100 chord lengths; zero stall when initialized with negative `nu_tilde` perturbations.
- **`BlockCsr` + `FGMRES` / `FGCRODR` / `LU-SGS`:** Manufactured nonsymmetric sparse test matrix converging to `||b - Ax|| / ||b|| < 1e-10`; verify `FGCRODR` strictly cuts iteration count vs restarted `FGMRES` across a sequence of perturbed Jacobians.
- **Coupled AC + MG:** Poiseuille (`L2 < 1e-4`), Ghia `Re=100` cavity (`RMS < 0.02`), `S3` block (`c2 < 3%`), then re-run **external `S2` Ladson NACA 0012 (`Re = 6e6`)** targeting `|delta Cd| <= 5` counts without altering the threshold!
- **Compressible Roe/SLAU2:** Sod shock tube, oblique shock $\theta$-$\beta$-$M$ (`< 0.5%`), low-Mach $M = 0.01$ limit.
- **Discrete adjoint:** Complex-step derivative check matching adjoint gradient to `< 1e-8` relative error.

---

## 5. Primary Open Literature References (Independent of LGPL Code)
1. Venkatakrishnan, V. (1995), *Convergence to Steady State Solutions of the Euler Equations on Unstructured Grids with Limiters*, JCP 118(1):120–130.
2. Nishikawa, H. (2022), *New Unstructured-Grid Limiter Functions*, AIAA Aviation 2022-3744.
3. Roe, P. L. (1981), *Approximate Riemann Solvers, Parameter Vectors, and Difference Schemes*, JCP 43(2):357–372.
4. Shima, E. & Kitamura, K. (2011), *Parameter-Free Simple Low-Dissipation AUSM-Family Scheme for All Speeds (SLAU2)*, AIAA J. 49(8):1693–1709.
5. Chorin, A. J. (1967) / Turkel, E. (1987), *Preconditioned Methods for Solving the Incompressible and Low Speed Compressible Equations*, JCP 72:277–298.
6. Allmaras, S. R., Johnson, F. T., & Spalart, P. R. (2012), *Modifications and Clarifications for the Implementation of the Spalart-Allmaras Turbulence Model (SA-neg)*, ICCFD7-1902.
7. Menter, F. R., Kuntz, M., & Langtry, R. (2003), *Ten Years of Industrial Experience with the SST Turbulence Model*, Turbulence, Heat and Mass Transfer 4.
8. Spalart, P. R. & Rumsey, C. L. (2007), *Effective Inflow Conditions for Turbulence Models in Aerodynamic Calculations (SST-SUST)*, AIAA J. 45(10):2544–2553.
9. Saad, Y. (1993), *A Flexible Inner-Outer Preconditioned GMRES Algorithm (FGMRES)*, SISC 14(2):461–469.
10. Parks, M. L. et al. (2006), *Recycling Krylov Subspaces for Sequences of Linear Systems (GCRO-DR)*, SISC 28(5):1651–1674.
11. Jameson, A. (1983), *Solution of the Euler Equations for Two Dimensional Transonic Flow by a Multigrid Method*, Applied Math & Comp 13:327–355.
12. Economon, T. D. et al. (2016), *SU2: An Open-Source Suite for Multiphysics Simulation and Design*, AIAA J. 54(3):828–846.
