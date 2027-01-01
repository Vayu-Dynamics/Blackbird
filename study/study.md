# SU2 8.6.0 "Harrier" (`SU2_CFD`) — Deep Clean-Room Engineering Study for Project Blackbird

- **Upstream reference inspected (read-only, gitignored at `/study/SU2/`):** `https://github.com/su2code/SU2`, commit **`f2ebfbe`** (`2026-12-26`), version **8.6.0 "Harrier"**
- **Upstream license:** **GNU LGPL v2.1** (`LICENSE.md`)
- **Clean-room boundary:** Zero SU2 source code is copied, translated line-by-line, linked, or vendored into Blackbird's Apache-2.0 `crates/`. Everything below documents **published mathematics, numerical algorithms, memory/CPU/GPU optimization techniques, and architectural patterns** to reimplement independently in pure Rust.
- **Target Blackbird crates:** `blackbird-solvers`, `blackbird-core`, `blackbird-structures`, `blackbird-opt`, `blackbird-cluster`, `blackbird-gpu`, `blackbird-cli`.
- **Strategic objectives:**
  1. Close Blackbird's **`S2` (Ladson NACA 0012 `Re = 6e6`)** drag-count gap (`+45.6` counts → `<= 5` counts) without relaxing any threshold.
  2. Eliminate **2nd-order sharp-corner oscillations** (like the `cl` sign flip observed on `S3` `block_channel` at 2nd-order, 250 iterations).
  3. Achieve **10×–50× convergence speedups** via coupled implicit pseudo-time stepping, **Linelet (line-implicit) preconditioning**, **`FGCRODR` Krylov recycling**, **FAS agglomeration multigrid**, and **mixed-precision JFNK**.
  4. Maximize **6 GB RTX 3050 VRAM** and workstation CPU bandwidth via **SIMD edge batching**, **lock-free vertex-centric gradients**, **`Q_LU_SGS` quantized diagonal sweeps**, and **FP32 preconditioners**.
  5. Unlock **compressible transonic/hypersonic CFD**, **Langtry-Menter $\gamma$-$Re_\theta$ transition**, **real-gas EOS**, **discrete adjoint shape optimization**, and **unified multizone FSI/CHT/mixing-plane coupling**.

---

## 1. Complete Architecture Matrix: SU2 8.6.0 vs. Project Blackbird (`b0b8973`)

| Subsystem | SU2 8.6.0 "Harrier" (`SU2_CFD` + `Common`) | Blackbird (`b0b8973`) | Priority |
|---|---|---|---|
| **Grid representation** | Edge-based **median dual-grid** FVM (`CDualGrid`, `CEdge`, `CPoint`) + optional FEM/DG | Cell-centred FVM (`UnstructuredFluidMesh` in `unstructured_rans.rs`) | **P1** |
| **Gradients** | **Lock-free vertex-centric Green-Gauss** + **QR/Cholesky pre-factored Weighted Least Squares** (`S = R^{-1} R^{-T}`) + symmetry correction | Standard cell-based face-gradient averaging | **P0** |
| **Viscous face gradients** | Mean gradient + **edge-normal non-orthogonal correction** (`CAvgGrad_Base::CorrectGradient`) | Basic face-gradient projection | **P0** |
| **MUSCL & slope limiters** | Unified trait: Barth-Jespersen, **Venkatakrishnan**, Van Albada, **Nishikawa R3/R4/R5** smooth limiters, **frozen limiters for adjoints** | Unbounded 2nd-order upwind (oscillates on sharp corners) | **P0** |
| **Incompressible flow** | Coupled **artificial compressibility FDS** (`CUpwFDSInc_Flow`, `BetaInc2`) **and** pressure-based **Rhie-Chow frozen-mass-flux** (`CPBConvection_Base`) | Segregated SIMPLE | **P0** |
| **Compressible fluxes** | Roe, **Low-Dissipation Roe**, **HLLC**, AUSM+up, **SLAU/SLAU2**, JST centered (with shock sensor) | Incompressible / low-Mach FVM only | **P1** |
| **Wall modeling** | **Spalding universal wall law** (Newton + relaxation) with **Nichols & Nelson (2004) `MinYPlus` auto switch-off** | Basic log-law wall function | **P0** |
| **Turbulence** | **SA-neg** (`cn1=16`), SA-Edwards, **SST-1994 / SST-2003m** + **`SST-SUST`** ambient sustaining terms + axisymmetric diagonal-dominance rule | SA + k-omega SST (no SA-neg, no SST-SUST) | **P0** |
| **Transition** | **Langtry-Menter $\gamma$-$Re_\theta$** (`CTransLMSolver`, conservative $\rho\gamma, \rho\widetilde{Re}_{\theta t}$) | None | **P1** |
| **Linear solvers** | Block-CSR `FGMRES`, **`FGCRODR`** (harmonic Ritz recycling), BiCGSTAB, CG, nested preconditioners | `faer` direct, PCG (`SSOR`/`ILU(0)`), WGSL `gpu_pcg_solve_f32` | **P0** |
| **Preconditioners** | Jacobi, Block `ILU(0)`, **`LU-SGS`**, **`Q_LU_SGS` (quantized diagonals)**, **`LINELET` (line-implicit for stretched BLs)**, PaStiX | `SSOR`, `ILU(0)` | **P0** |
| **Time integration / NK** | Implicit backward-Euler, Dual-time BDF2 (`DT_STEPPING_2ND`), **Mixed-precision JFNK** (`CNewtonIntegration`), **adaptive CFL** (`AdaptCFLNumber`) | Steady SIMPLE, explicit subcycling (`explicit.rs`) | **P0/P1** |
| **Multigrid** | **FAS agglomeration MG** (`CMultiGridIntegration`), **EMA adaptive damping** (`applyGlobalTrend`), **Full-MG startup promotion** | Single-grid | **P1** |
| **CPU / GPU optimization** | **`numerics_simd` AoSoA edge batching** with `updateMask`, **lock-free gradient loop**, `ReducerStrategy` (zero atomics in edge loops), **FP32 preconditioner + FP64 outer** | `rayon` row/cell loops, WGSL SpMV/PCG | **P1** |
| **Fluid & EOS models** | Ideal gas, IncIdealGas, Sutherland, Peng-Robinson, van der Waals, CoolProp, Cantera, Flamelet, **Data-driven ML fluid** | Constant/ideal gas properties | **P2** |
| **Adjoints / Optimization** | Discrete adjoint (`CDiscAdjSolver` w/ AD pre-accumulation & frozen limiters) + continuous adjoint (`CAdjNSSolver`) | Finite-difference (`robustness.rs`) + POD ROM (`rom.rs`) | **P2** |
| **Mesh deformation** | `SU2_DEF`: inverse-volume linear elasticity + RBF/FFD | Wendland C2 RBF (`morph.rs`) | **P2** |
| **Multizone coupling** | `CInterface` hierarchy: FSI traction/displacement, **CHT**, sliding mesh, **mixing plane** | Aitken RBF FSI (`fsi_coupled.rs`) + CHT helper | **P2** |

---

## 2. Numerical Discretization Techniques (Exact Math & Clean-Room Blueprints)

### 2.1 Lock-Free Gradient Reconstruction (`computeGradientsGreenGauss.hpp`, `computeGradientsLeastSquares.hpp`)

SU2 supports two gradient engines sharing the same generic interface, both engineered for **zero thread contention** and **minimal FLOPs per iteration**:

1. **Vertex-centric Green-Gauss (zero locks, zero atomics, zero coloring):**
   - Instead of looping over edges and atomically scattering to both endpoints `(i, j)`, loop over each **owned node/cell `i`** and iterate over its incident edges `j ∈ N(i)`:
     $$\nabla u_i = \frac{1}{2 V_i} \sum_{j \in \mathcal{N}(i)} s_{ij}\,(u_i + u_j)\,\mathbf{A}_{ij}, \qquad s_{ij} = \begin{cases} +1 & i < j \\ -1 & i > j \end{cases}$$
   - Factor $\frac{1}{2 V_i}$ once per node outside the neighbor loop.
   - Apply boundary marker contributions in a second pass over boundary faces (`WALL`, `FARFIELD`, `INLET`, `OUTLET`), skipping `INTERNAL`/`PERIODIC`.
   - **Blackbird win:** Zero mutex/atomic traffic on `rayon` threads; deterministic bit-for-bit summation order across thread counts!

2. **Pre-factored Weighted Least Squares (QR / Cholesky-style normal equations):**
   - For a static mesh, the geometry-only $2\times 2$ (2D) or $3\times 3$ (3D) matrix $\mathbf{R}_i$ depends solely on edge vectors $\mathbf{e}_{ij}$ and weights $w_{ij}$ (typically $w_{ij} = 1/\|\mathbf{e}_{ij}\|$ or $1/\|\mathbf{e}_{ij}\|^2$).
   - Factor $\mathbf{R}_i$ into upper triangular form once on mesh load (protecting degenerate stencils with named epsilon `GRAD_LS_SINGULAR_EPS = eps^2`), invert into symmetric $\mathbf{S}_i = \mathbf{R}_i^{-1} \mathbf{R}_i^{-T}$, and store only the 3 (2D) or 6 (3D) upper-triangular entries per node.
   - **Per-iteration gradient cost:** just accumulate $\mathbf{b}_i = \sum_j w_{ij}^2 (u_j - u_i) \mathbf{e}_{ij}$ and multiply $\nabla u_i = \mathbf{S}_i \mathbf{b}_i$ — **no `sqrt`, no division, no matrix inversion inside the iteration loop!**
   - **Why WLS beats Green-Gauss on `S2`:** On highly stretched boundary-layer O-grids (`AR > 500`) and skewed tet meshes, WLS stays exact for all linear fields ($\|\nabla u - \nabla u_{\text{exact}}\| < 10^{-12}$), whereas Green-Gauss degrades sharply.

3. **Edge-normal non-orthogonal viscous gradient correction (`CAvgGrad_Base::CorrectGradient`):**
   - Given arithmetic-average face gradient $\overline{\nabla q} = \tfrac{1}{2}(\nabla q_i + \nabla q_j)$, edge vector $\mathbf{e}_{ij} = \mathbf{x}_j - \mathbf{x}_i$, and $d_{ij}^2 = \|\mathbf{e}_{ij}\|^2 > 0$:
     $$\nabla q_{ij}^{\text{corr}} = \overline{\nabla q} - \left(\overline{\nabla q} \cdot \mathbf{e}_{ij} - (q_j - q_i)\right)\frac{\mathbf{e}_{ij}}{d_{ij}^2}$$
   - Eliminates odd-even checkerboarding and restores exact 2nd-order skin friction `Cf` on skewed O-grids.

---

### 2.2 Unified Slope Limiters & $\kappa$-MUSCL (`CLimiterDetails.hpp`, `computeLimiters_impl.hpp`)

- **$\kappa$-MUSCL half-edge reconstruction increment** with $\mathbf{h}_{ij} = \tfrac{1}{2}(\mathbf{x}_j - \mathbf{x}_i)$:
  $$\Delta_{\text{cent}} = \tfrac{1}{2}(u_j - u_i), \quad p = \nabla u_i \cdot \mathbf{h}_{ij}, \quad \Delta_{\text{upw}} = p - \Delta_{\text{cent}}$$
  $$\delta_{ij}^{(\kappa)} = (1 - \kappa)\Delta_{\text{upw}} + (1 + \kappa)\Delta_{\text{cent}}$$
  Typical values: $\kappa = -1$ (2nd-order fully upwind), $\kappa = 0$ (Fromm, zero leading dispersion), $\kappa = \tfrac{1}{3}$ (3rd-order upwind-biased, ideal for `S2` boundary layers), $\kappa = +1$ (central).
- **Five limiter kernels under one `LimiterFn` trait:**
  1. **Barth-Jespersen:** $\phi = \min(1, \Delta / p)$ — monotone, non-differentiable (can limit-cycle).
  2. **Venkatakrishnan (1995):**
     $$\phi(p, \Delta) = \frac{\Delta(\Delta + p) + \varepsilon^2 + \Delta p}{\Delta(\Delta + p) + \varepsilon^2 + 2p^2}, \quad \varepsilon^2 = (K \cdot h)^3$$
  3. **Van Albada:** $\phi(p, \Delta) = \frac{\Delta(p + \Delta)}{p^2 + \Delta^2 + \varepsilon}$
  4. **Nishikawa R3 (2022):** ($C^1$-smooth, eliminates Newton/Krylov stalling!)
     $$D_p = |\Delta|, \ D_m = |p|; \quad \phi_{R3} = \begin{cases} 1 & D_p > 2 D_m \\ \dfrac{D_p^3 + \varepsilon_p + 4 D_p D_m^2}{D_p^3 + \varepsilon_p + D_m(\Delta^2 + 4 D_m^2)} & \text{otherwise} \end{cases}$$
  5. **Nishikawa R4 / R5:** higher-order variants (`S4 = 2 D_m (D_p^2 - 2 D_m (D_p - 2 D_m))`, `S5 = 8 D_m^2 (D_p^2 - 2 D_m (D_p - D_m))`) preserving smooth convergence up to $10^{-10}$ on sharp shocks and `S3` block corners.
- **Discrete-adjoint optimization trick (`Frozen_Limiter_Disc`):** Once the primal solution converges, **freeze the limiter values** during reverse-mode adjoint sweeps (`AD::BeginPassive()` equivalent in Rust) — avoids noisy limiter derivatives polluting shape gradients!
- **Rotational periodicity trick:** Velocity limiters cannot be compared raw across rotated periodic sectors; store projected edge min/max scalars before comparing across the periodic match.
- **Blackbird target:** `crates/blackbird-solvers/src/limiters.rs`.

---

### 2.3 Convective Flux Schemes: Incompressible & Compressible

1. **Coupled Incompressible Artificial Compressibility FDS (`fds.cpp`):**
   - Variables $\mathbf{V} = [p, u, v, (w), (T)]^T$, artificial compressibility $\beta^2$ scaled locally to $\max(\|\mathbf{u}\|^2, \varepsilon_\beta U_\infty^2)$.
   - Projected flux $\mathbf{F}_n = [\beta^2 U_n, \rho u U_n + p n_x, \rho v U_n + p n_y, \rho w U_n + p n_z]^T$.
   - Wave speeds: $\lambda = [U_n, U_n, (U_n), U_n - c_\beta A, U_n + c_\beta A]$ with $c_\beta = \sqrt{\beta^2 A^2}$.
   - Supports **variable density low-Mach CHT / combustion** via $\partial \rho/\partial h = -\rho / (T c_p)$.
   - Supplies exact analytical face Jacobians (`Jacobian_i`, `Jacobian_j`) to the implicit block matrix.

2. **Pressure-Based Rhie-Chow Frozen Mass Flux (`pressure_based.cpp`):**
   - Crucial insight for segregated solvers: when assembling the implicit momentum matrix, **freeze the Rhie-Chow mass flux $\dot{m}_f$** from the previous iteration!
   - Then `d(m_f * v_adv)/du = w_scheme * m_f * I` (exact diagonal block per velocity component, **zero velocity↔enthalpy cross terms**!), and continuity row 0 is dropped because Poisson pressure correction enforces $\nabla \cdot (\rho \mathbf{u}) = 0$.
   - *Directly maps onto Blackbird's existing SIMPLE solver in `unstructured_rans.rs` for an easy zero-disruption speedup!*

3. **Compressible Roe + Low-Dissipation Roe (`roe.cpp`):**
   - Roe average: $R = \sqrt{\rho_R/\rho_L}$, $\tilde{\rho} = R \rho_L$, $\tilde{\mathbf{u}} = (R\mathbf{u}_R + \mathbf{u}_L)/(R+1)$, $\tilde{H} = (R H_R + H_L)/(R+1)$, $\tilde{a}^2 = (\gamma-1)(\tilde{H} - \tfrac{1}{2}\|\tilde{\mathbf{u}}\|^2)$.
   - Fail loudly if $\tilde{a}^2 \le 0$ (vacuum / extreme expansion).
   - Add **Harten–Hyman entropy fix** near sonic points + **low-dissipation scaling** (damping acoustic dissipation at $M < 0.1$ using a Ducros/shock sensor so low-Mach regions don't suffer excessive drag).

4. **HLLC (`hllc.cpp`):**
   - Three-wave contact-resolving Riemann solver (`S_L`, `S_*`, `S_R`) supporting **dynamic ALE grid velocity** (`ProjVelocity -= ProjInterfaceVel`).
   - Strictly positivity-preserving for density and internal energy on hypersonic expansions and blast waves.

5. **AUSM+up / SLAU2 (`ausm_slau.cpp`):**
   - Carbuncle-free at hypersonic bow shocks (`M > 5`), smooth all the way down to `M = 0.01` without preconditioning!
   - **Pragmatic implicit Jacobian trick (`ApproximateJacobian`):** Even when evaluating SLAU2/AUSM+up residuals, approximate the LHS implicit Jacobian using the cheaper **Roe Jacobian** (or 1st-order FD `step = 1e-4` when `UseAccurateJacobians` is enabled).

6. **Centered JST / Lax (`centered.cpp`):**
   - Blended 2nd-order (shock sensor, Jameson `Param_p = 0.3`) and 4th-order background artificial dissipation; cheapest flux per edge for subsonic/transonic cruising wings.

- **Blackbird targets:** `inc_ac_fvm.rs` (coupled incompressible) + `compressible_flux.rs` (Roe, HLLC, SLAU2, JST).

---

## 3. Wall Modeling, Turbulence & Transition

### 3.1 Spalding Universal Wall Function (`CIncNSSolver.cpp:870-965`)
- **Why it beats simple log-law switching:** Single smooth implicit equation valid across the **entire viscous sublayer ($y^+ < 5$), buffer layer ($5 \le y^+ \le 30$), and log layer ($y^+ > 30$)**:
  $$y^+ = u^+ + e^{-\kappa B}\left(e^{\kappa u^+} - 1 - \kappa u^+ - \frac{(\kappa u^+)^2}{2} - \frac{(\kappa u^+)^3}{6}\right)$$
  with exact turbulent eddy viscosity at the wall:
  $$\mu_{t,w} = \mu_l \kappa e^{-\kappa B}\left(e^{\kappa u^+} - 1 - \kappa u^+ - \frac{(\kappa u^+)^2}{2}\right)$$
- **Exact derivative for Newton solver** (target tolerance `tol = 1e-12`, under-relaxed by `relax`):
  $$\frac{dy^+}{du^+} = 1 + \kappa e^{-\kappa B}\left(e^{\kappa u^+} - 1 - \kappa u^+ - \frac{(\kappa u^+)^2}{2}\right), \qquad \frac{du^+}{du_\tau} = -\frac{u^+}{u_\tau}$$
  Solve $g(u_\tau) = \frac{\rho u_\tau d_w}{\mu_l} - y^+(u_\tau) = 0$ until $|g| \le 10^{-12}$.
- **Nichols & Nelson (2004) automatic switch-off:** If `y+_start < MinYPlus`, disable wall model on that vertex and fall back seamlessly to resolved no-slip viscous sublayer!
- **Blackbird rule note:** Replace SU2's silent fallback on non-convergence (`Y_Plus = 30.0`) with a **named diagnostic warning/error** counting failed wall vertices (never silently fabricate `y+ = 30`!).

### 3.2 Turbulence Models (`turb_sources.hpp`, `CTurbSSTSolver.cpp`)
- **Spalart-Allmaras Negative (`SA-neg`, Allmaras 2012):**
  - Allows $\tilde{\nu} < 0$ cleanly without hard-clipping stalls:
    $$\chi = \frac{\tilde{\nu}}{\nu}, \quad f_n = \frac{c_{n1} + \chi^3}{c_{n1} - \chi^3}\ (c_{n1} = 16.0), \quad \nu_{\text{eff}} = \nu + f_n \tilde{\nu}$$
    Negative branch keeps production $P_{\text{neg}} = c_{b1}(1 - c_{t3})\Omega\tilde{\nu}$ and destruction $D_{\text{neg}} = -c_{w1}(\tilde{\nu}/d)^2$ smooth across zero.
  - Also supports **Edwards (`SA-EDW`)**, **rotation/curvature correction (`cr1=0.5`, `CRot=2.0`)**, and **`ft2` trip term**.
- **Menter `SST-1994` & `SST-2003m` + Ambient Sustaining Terms (`SST-SUST`):**
  - Exact verified constants: $\sigma_{k1}=0.85, \sigma_{k2}=1.0, \sigma_{\omega 1}=0.5, \sigma_{\omega 2}=0.856, \beta_1=0.075, \beta_2=0.0828, \beta^*=0.09, a_1=0.31$.
  - `V2003` uses $\gamma_1 = 5/9, \gamma_2 = 0.44$ and tighter production limiter $10 \beta^* k \omega$ (vs $20$ in `V1994`).
  - **Sustaining ambient terms (`SST-SUST`, Spalart & Rumsey 2007):** add $+\beta^* k_{\text{amb}} \omega_{\text{amb}}$ to $k$ and $+\beta_2 \omega_{\text{amb}}^2$ to $\omega$ so freestream turbulence **never decays** ahead of the airfoil leading edge in `S2`!
- **Axisymmetric diagonal-dominance rule:** When adding radial $1/y$ convection source terms, only place the **`max(v, 0.0)`** part into the implicit Jacobian diagonal — keeping negative radial flow from breaking diagonal dominance.

### 3.3 Langtry-Menter $\gamma$-$Re_\theta$ Transition (`CTransLMSolver.cpp`)
- Solves 2 conservative scalar transport equations ($\rho\gamma$ intermittency, $\rho\widetilde{Re}_{\theta t}$ transition momentum-thickness Reynolds number) coupled to `SST` (`intermittency`, `interDestrFactor` feeding `CSAVariables`/SST production!).
- **Huge payoff for Blackbird:** `S2` (Ladson NACA 0012) and low-Re UAV airfoils (`Re = 1e5..1e6`, Vayu Dynamics drones!) are heavily governed by **laminar-to-turbulent transition** — modeling free transition drops drag error dramatically!

---

## 4. Linear Algebra, Preconditioners, JFNK & Acceleration

### 4.1 Block-Sparse Krylov Suite (`CSysSolve.hpp`)
- **`FGMRES(m)`** (Saad 1993): flexible right-preconditioned GMRES allowing variable/nonlinear inner preconditioners (e.g. Linelet, nested ILU, or even a coarse solve!) with Givens rotations on the Hessenberg matrix.
- **`FGCRODR(m, k)`** (Parks et al. 2006): **deflated recycled Krylov** — retains the `k` smallest harmonic Ritz vectors (`W`, `T`, `VkWk`, `Q`, `PinvR`) between consecutive nonlinear iterations (with `SAME_MAT` fast mode when Jacobian is frozen!). Cuts linear iterations **2×–4×** on stiff airfoil grids!
- **Dual tolerance semantics:** explicit `LinearToleranceType::RELATIVE` (`tol * ||b - Ax_0||`) vs `ABSOLUTE` (`tol * ||b||`).

### 4.2 Elite Preconditioner Stack (`CPreconditioner.hpp`)
1. **Block Jacobi** — cheapest, trivially parallel.
2. **Block `ILU(0)`** — exact block LU on the matrix sparsity graph (great general-purpose default on CPU & GPU).
3. **Symmetric `LU-SGS`** — zero extra fill memory; forward + backward sweeps using only existing diagonal & off-diagonal blocks.
4. **`Q_LU_SGS` (Quantized-Diagonal LU-SGS — cutting-edge 2026 SU2 feature!)** — quantizes the diagonal inverse blocks (e.g. FP16/BF16 or scaled INT8) to slash memory-bandwidth pressure during the triangular sweep! **Direct fit for Blackbird's 6 GB RTX 3050 GPU!**
5. **`LINELET` (Line-Implicit Preconditioner — #1 game-changer for `S2`!)**:
   - On high-aspect-ratio boundary-layer O-grids (`AR = 100..5000`), point smoothers (`Jacobi`/`ILU(0)`/`LU-SGS`) only couple neighbors weakly along the wall-normal direction.
   - Build maximal **wall-normal node chains ("linelets")** starting from every viscous wall vertex, stepping greedily to the neighbor with the **largest aspect-ratio / smallest edge-length ratio** (i.e. across the thin boundary-layer direction!).
   - Solve each linelet as a **direct block-tridiagonal Thomas system** (exact implicit coupling from $y^+ = 1$ all the way through the log layer in ONE sweep!).
   - **Impact:** Typically cuts `S2` airfoil iteration count by **5×–15×**!

### 4.3 Mixed-Precision Matrix-Free Newton-Krylov (`CNewtonIntegration.cpp`)
- **Outer residual & Krylov basis in FP64**, **preconditioner & matrix-vector helper in FP32 (`MixedScalar`)** (`precondIn` / `precondOut` conversion buffers) — cuts preconditioner RAM & bandwidth **in half** with zero loss of final FP64 accuracy!
- **Matrix-free Jacobian-vector product:**
  $$J(u) v \approx \frac{R(u + \varepsilon v) - R(u)}{\varepsilon}, \qquad \varepsilon = \varepsilon_{\text{nd}} \cdot \max\!\left(1.0,\ \sqrt{\frac{\|u\|_2^2}{N_{\text{global}}}}\right)$$
- **3-phase automatic startup & relaxation:**
  1. **Startup phase:** run damped implicit-Euler preconditioner steps until `startupIters` elapses AND residual has dropped by `startupResidual` (prevents Newton divergence from bad initial guesses).
  2. **Adaptive Eisenstat-Walker forcing:** relax inner linear solver tolerance by `toleranceFactor` while nonlinear residual is still high (`tol * tolRelaxFactor`), tightening to exact tolerance once residual crosses `fullTolResidual`.
  3. **Auto-relaxation:** if inner linear residual misses target, multiply `nkRelaxation *= 0.9`; if comfortably below `0.9 * target`, grow `nkRelaxation = clamp(nkRelaxation * 1.05, 0.05, 1.0)`.
- **CFL adaptation (`CSolver::AdaptCFLNumber`):**
  - Increase CFL by `CFLFactorIncrease` when `linRes < linTol`; decrease by `CFLFactorDecrease` when `linRes > 1.2 * linTol` (20% hysteresis band prevents flip-flopping!); reset CFL when `linRes > 0.99`.
  - Optionally disable residual-history stagnation check when outlier mitigation is active.

### 4.4 FAS Agglomeration Multigrid (`CMultiGridIntegration.cpp`)
- **Geometric face-area agglomeration** preserves discrete conservation ($V_H = \sum V_h$, $\mathbf{A}_H = \sum \mathbf{A}_h$).
- **Adaptive EMA damping (`applyGlobalTrend`):** tracks exponential moving average of cross-cycle residual ratio $r = \|R_k\| / \|R_{k-1}\|$:
  - $r \ge 1.05$ → scale damping down (`× 0.92`)
  - $r < 0.95$ → scale damping up (`× 1.02`)
  - Strict clamp to `[0.10, 0.90]`
- **Full-MG startup promotion** (solve coarse → medium → fine) triggered in $\log_{10}$ residual space by either:
  - `CONVERGENCE`: all fields dropped by `MG_Startup_Convergence` below level start.
  - `STAGNATION`: `MG_Startup_Stagnation_Iter` consecutive iterations with $\Delta\log_{10}(R) \ge \log_{10}(\text{stall\_tol})$.

---

## 5. High-Performance Systems & Parallelism Optimizations Found in `SU2_CFD`

| Technique | Where in SU2 | Why It Matters | Pure-Rust / Blackbird Equivalent |
|---|---|---|---|
| **AoSoA SIMD Edge Batching + `updateMask`** | `SU2_CFD/include/numerics_simd/CNumericsSIMD.hpp` | Packs `SIMD_LEN` (4/8) edges per lane, runs branchless vectorized flux kernels, handles tail edges `nEdge % SIMD_LEN` via `0.0/1.0` mask (no scalar tail branch divergence!). | Use `wide` crate (`f64x4` / `f32x8`, **already in `Cargo.lock` via `nalgebra`/`simba`!**) over packed edge slices `[f64x4; N]`. |
| **`ReducerStrategy` (zero atomics in edge loops)** | `CTurbSSTSolver.cpp`, `CTransLMSolver.cpp` | Writes per-edge fluxes into `EdgeFluxes[iEdge]`, then reduces node-by-node deterministically in a second lock-free pass! | Eliminates mutex/atomic contention AND guarantees **bit-for-bit identical deterministic SHA-256 receipts** regardless of `rayon` thread count! |
| **Vertex-centric gradient loops** | `computeGradientsGreenGauss.hpp` | Each thread owns distinct destination nodes `iPoint`; flips edge sign `(i < j) ? +1 : -1`. | Direct `par_iter_mut()` over per-cell gradient slices in `rayon` — zero allocations, zero locks. |
| **Mixed-precision preconditioner** | `CNewtonIntegration.cpp`, `Q_LU_SGS` | FP64 outer state/residual, FP32/quantized inner preconditioner & sweeps. | Pair `f64` residual vectors with `f32` `BlockCsr<f32>` preconditioner + `blackbird-gpu` WGSL `f32` kernels (`gpu_pcg_solve_f32`). |
| **Pre-factored WLS `S = R^{-1} R^{-T}`** | `computeGradientsLeastSquares.hpp` | Pays geometry factorization once per static mesh (or mesh-morph step), saving `sqrt`+div every iteration. | Store `[[f64; 3]; 3]` symmetric inverse per cell in `UnstructuredFluidMesh`. |
| **Per-edge mass-flux cache (`edgeMassFluxes`)** | `CNumericsSIMD.hpp` | Flow solver caches scalar mass flux per edge; turbulence & species solvers **reuse it directly** for bounded scalar advection! | Eliminates duplicate velocity/area dot products across `SA`/`SST`/transition/species/CHT! |
| **Host/Device Preconditioner Bridges** | `CPreconditioner.hpp` | Cleanly routes unsupported GPU preconditioners (`LU-SGS`, `Linelet`, direct) through minimal `DtH`/`HtD` brackets without duplicating solver logic. | Reuse in `blackbird-gpu/src/linalg.rs` so `Linelet` works seamlessly on RTX 3050 hybrid runs. |

---

## 6. Multiphysics, Real-Gas & Optimization Ecosystem

- **Fluid / EOS polymorphism (`SU2_CFD/include/fluid/`):**
  - Clean trait boundary separating solver numerics from thermodynamics: `CIdealGas`, `CIncIdealGas`, `CSutherland` (dynamic viscosity $\mu(T)$), `CPengRobinson` & `CVanDerWaalsGas` (real-gas supercritical/cryogenic LOX/CH4 for rocket propulsion!), `CCoolProp`, `CFluidFlamelet`, and **`CDataDrivenFluid`** (neural/table-interpolated fluid properties — fits neatly with `blackbird-opt::rom`!).
- **Discrete Adjoint (`CDiscAdjSolver.cpp`) & Continuous Adjoint (`CAdjNSSolver.cpp`):**
  - Key design rules to borrow:
    1. Keep adjoint storage sizes matched to direct solver (`nVar`, plus `extra` slots for turbulence/transition).
    2. Use **frozen limiters** (`Frozen_Limiter_Disc`) to stabilize adjoint convergence.
    3. Support **p-norm smooth max objectives** (e.g. `p = 8.0` for `MAXIMUM_HEATFLUX` / peak stress — differentiable everywhere!).
    4. Use **reverse-mode / complex-step validation** against central FD before trusting any shape gradient.
- **Multizone coupling (`SU2_CFD/include/interfaces/`):**
  - Unified interface abstraction covering:
    - `CFlowTractionInterface` + `CDisplacementsInterface` (FSI — maps to `blackbird-solvers/src/fsi_coupled.rs`).
    - `CConjugateHeatInterface` (Robin heat-flux/temperature coupling — maps to CHT in `unstructured_rans.rs`).
    - `CSlidingInterface` & `CMixingPlaneInterface` (rotor/stator circumferential averaging for turbomachinery / `VBM`!).
- **Mesh Deformation (`SU2_DEF`):**
  - Pair existing Wendland C2 RBF (`blackbird-structures/src/morph.rs`) with **inverse-volume-stiffened linear elasticity** ($E_{\text{cell}} \propto V^{-p}$) so thin boundary-layer cells move rigidly under large wing deflection / flap rotation without inverting.

---

## 7. Prioritized Clean-Room Implementation Roadmap for Blackbird

| Wave | Blackbird Target | Exact Deliverable | Effort | Direct Impact |
|---:|---|---|---:|---|
| **1 (P0)** | `blackbird-solvers/src/limiters.rs` + `unstructured_rans.rs` | `kappa`-MUSCL, Barth-Jespersen, Venkatakrishnan, Nishikawa R3/R4/R5, non-orthogonal `correct_face_gradient`, lock-free vertex-centric Green-Gauss + pre-factored WLS | ~400 LOC | Fixes 2nd-order `S3` oscillation, exact skewed `Cf` |
| **2 (P0)** | `blackbird-solvers/src/unstructured_rans.rs` | **`SA-neg`** (`cn1=16`), **`SST-2003m` + `SST-SUST`** ambient sustaining, **Spalding universal wall law** (with Nichols-Nelson switch-off & loud non-convergence counter), **frozen-mass-flux Rhie-Chow** | ~350 LOC | Stops clipping stalls & freestream decay in `S2` |
| **3 (P0)** | `blackbird-solvers/src/krylov.rs` | `BlockCsr<B>`, **`FGMRES(m)`**, **`FGCRODR(m, k)`**, Block `ILU(0)`, **`LU-SGS`**, **`Q_LU_SGS` (FP16/BF16 diag)**, **`LINELET` wall-normal tridiagonal preconditioner** | ~900 LOC | **5×–15× speedup** on stretched O-grids (`S2`!) + fits 6 GB VRAM |
| **4 (P0)** | `blackbird-solvers/src/inc_ac_fvm.rs` | Coupled artificial-compressibility incompressible FDS + adaptive CFL (`20%` hysteresis band) + **mixed-precision JFNK** (`f64` outer, `f32` preconditioner) + cached `edgeMassFluxes` | ~750 LOC | **10×–30× faster `S2` Ladson convergence** |
| **5 (P1)** | `blackbird-solvers/src/multigrid.rs` | Face-area agglomeration FAS V-cycle, EMA adaptive damping (`[0.10, 0.90]`), Full-MG startup promotion (`CONVERGENCE` / `STAGNATION`) | ~600 LOC | Unlocks practical 1M–4M-cell `S2` runs |
| **6 (P1)** | `blackbird-solvers/src/compressible_flux.rs` | Roe (+ Harten-Hyman + low-dissipation sensor), HLLC (ALE dynamic grid), **SLAU2**, JST centered + `Sutherland` & `Peng-Robinson` EOS | ~650 LOC | All-speed transonic/supersonic/rocket nozzle CFD |
| **7 (P1)** | `blackbird-solvers/src/transition_lm.rs` + `simd_edges.rs` | Langtry-Menter $\gamma$-$Re_\theta$ transition + `wide::f64x4` AoSoA edge batching + deterministic **`ReducerStrategy`** | ~650 LOC | Free transition on UAV/Ladson airfoils + 2×–4× CPU throughput |
| **8 (P2)** | `blackbird-opt/src/adjoint.rs` + `blackbird-solvers/src/interface.rs` | Discrete adjoint (frozen limiters, p-norm max objectives, complex-step verified) + unified `MultizoneInterface` (FSI/CHT/sliding/mixing-plane) + inverse-volume elasticity morph fallback | ~1,100 LOC | Gradient-based aero-structural optimization |

---

## 8. Strict Verification Gates (Never Tune Thresholds)

- **Gradients:** exact linear field recovery (`< 1e-12`) on skewed quads (`skewness = 0.6`) and stretched boundary layers (`AR = 1000`).
- **Limiters:** `phi == 1` on constant/linear fields; zero overshoot/sign-flip on `S3` 2nd-order sharp-corner block (`|cl|/cd < 1%`, `c2 < 3%`).
- **Determinism (`ReducerStrategy`):** identical SHA-256 receipts under `RAYON_NUM_THREADS=1` vs `RAYON_NUM_THREADS=8`.
- **Spalding wall model:** exact residual `< 1e-12` across `y+ ∈ [0.5, 500]`; non-convergence counted loudly (never silent `y+ = 30`).
- **SA-neg / SST-SUST:** zero freestream eddy-viscosity decay over 100 chords; smooth recovery from negative `nu_tilde` perturbation.
- **Krylov + Linelet + `Q_LU_SGS`:** `||b - Ax|| / ||b|| < 1e-10`; verify `FGCRODR` beats `FGMRES` in iterations; verify `Linelet` beats `ILU(0)` on `AR = 1000` BL matrix.
- **Coupled AC + MG + JFNK:** Poiseuille (`L2 < 1e-4`), Ghia `Re=100` cavity (`RMS < 0.02`), `S3` block (`c2 < 3%`), then re-run **`S2` Ladson NACA 0012 (`Re = 6e6`)** targeting `|delta Cd| <= 5` counts.
- **Compressible:** Sod shock tube, oblique shock $\theta$-$\beta$-$M$ (`< 0.5%`), hypersonic blunt-body shock (no carbuncle on SLAU2), `M = 0.01` incompressible limit.
- **Adjoint:** complex-step (`Im(f(x+ih))/h`) agreement `< 1e-8` relative error.

---

## 9. Primary Open Literature References (Independent of LGPL Source)
1. Venkatakrishnan, V. (1995), *Convergence to Steady State Solutions of the Euler Equations on Unstructured Grids with Limiters*, JCP 118(1):120–130.
2. Nishikawa, H. (2022), *New Unstructured-Grid Limiter Functions*, AIAA Aviation 2022-3744.
3. Roe, P. L. (1981), *Approximate Riemann Solvers, Parameter Vectors, and Difference Schemes*, JCP 43(2):357–372.
4. Toro, E. F., Spruce, M. & Speares, W. (1994), *Restoration of the Contact Surface in the HLL-Riemann Solver (HLLC)*, Shock Waves 4:25–34.
5. Shima, E. & Kitamura, K. (2011), *Parameter-Free Simple Low-Dissipation AUSM-Family Scheme for All Speeds (SLAU2)*, AIAA J. 49(8):1693–1709.
6. Chorin, A. J. (1967) / Turkel, E. (1987), *Preconditioned Methods for Solving the Incompressible and Low Speed Compressible Equations*, JCP 72:277–298.
7. Spalding, D. B. (1961), *A Single Formula for the "Law of the Wall"*, J. Applied Mechanics 28(3):455–458.
8. Nichols, R. H. & Nelson, C. C. (2004), *Wall Function Boundary Conditions Including Heat Transfer and Compressibility*, AIAA J. 42(6):1107–1114.
9. Allmaras, S. R., Johnson, F. T. & Spalart, P. R. (2012), *Modifications and Clarifications for the Implementation of the Spalart-Allmaras Turbulence Model (SA-neg)*, ICCFD7-1902.
10. Menter, F. R., Kuntz, M. & Langtry, R. (2003), *Ten Years of Industrial Experience with the SST Turbulence Model*, Turbulence, Heat and Mass Transfer 4.
11. Spalart, P. R. & Rumsey, C. L. (2007), *Effective Inflow Conditions for Turbulence Models in Aerodynamic Calculations (SST-SUST)*, AIAA J. 45(10):2544–2553.
12. Langtry, R. B. & Menter, F. R. (2009), *Correlation-Based Transition Modeling for Unstructured Parallelized Computational Fluid Dynamics Codes*, AIAA J. 47(12):2894–2906.
13. Saad, Y. (1993), *A Flexible Inner-Outer Preconditioned GMRES Algorithm (FGMRES)*, SISC 14(2):461–469.
14. Parks, M. L. et al. (2006), *Recycling Krylov Subspaces for Sequences of Linear Systems (GCRO-DR)*, SISC 28(5):1651–1674.
15. Knoll, D. A. & Keyes, D. E. (2004), *Jacobian-Free Newton-Krylov Methods: A Survey of Approaches and Applications*, JCP 193(2):357–397.
16. Mavriplis, D. J. (1999), *Directional Agglomeration Multigrid Techniques for High-Reynolds-Number Viscous Flows*, AIAA J. 37(10):1222–1230.
17. Economon, T. D. et al. (2016), *SU2: An Open-Source Suite for Multiphysics Simulation and Design*, AIAA J. 54(3):828–846.
