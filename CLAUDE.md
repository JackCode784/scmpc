# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this repository is

Scenario-based MPC (SCMPC) for ARX systems with a zonotopic parameter-uncertainty set, solved by MADS (Mesh Adaptive Direct Search) with a progressive barrier, and implemented on an FPGA with Vitis HLS.

- `cpp/ScenarioMPC_ARX/`: the active project. A single C++ source tree is both:
  - the PC closed-loop simulation (`double` types), and
  - the Vitis HLS source (`ap_fixed` types).

  Target: xc7z020-clg484-1, 10 ns clock, top function `controller`.
- `vitis/scmpc-controller2026/`: the Vitis 2026.1 (Unified IDE) HLS component. Only `hls_config.cfg` and `vitis-comp.json` are tracked. The config lists source files by absolute Windows paths on the author's machine. Build outputs live in `vitis/scmpc-controller2026/scmpc-controller2026/` and are gitignored. `vitis/scmpc-arx/` is the old Vitis HLS 2021.1 project.
- `cpp/MADS_ISCAS23/`: an earlier, separate MADS-MPC HLS design, built on its own.
- `matlab/`: reference and prototype implementations (zonotopes, passive learning, SCMPC). They need the CORA toolbox (gitignored), YALMIP and quadprog.

`README.md` (on `main`) states the control problems in mathematical form (MPC, SCMPC, passive and active learning) and keeps the roadmap ("Past, present, future"). Read it for the theory and the planned work.

## Notation: README/paper ↔ code

| README / paper | Code |
|---|---|
| $N_y$ (prediction horizon), $N_u$ (control horizon) | `mpc::predHrzn`, `mpc::ctrlHrzn` (= `nOpt`) |
| $S$ scenarios, $I$ MADS iterations | `scen::nScen` (= `1 << scen::log2nScen`), `mads::iter` |
| $n_a$, $n_b$, $n_d$ (input delay) | `na`, `nb`, `nd` |
| zonotope centre $c$ (= $\theta^{(0)}$, nominal model), generators $G$, $n_g$ | `thetaCenter`, `thetaGens`, `nGens`; only the `nUnc` uncertain parameters have rows (`UNC_MAP`) |
| $\xi$ | `coeffs` (`generateScenarios`, `pseudoRandArx`) |
| $Q$, $R$ | `mpc::weightQ`, `mpc::weightR` (= 2^`mpc::log2Q`, 2^`mpc::log2R` in normalized units; see "Cost weights" below) |
| cost and constraint violation | `cost[0]`, `cost[1]` of `costFunctionArx` |
| MADS (Ravera et al.): Householder scale $2^{\gamma}$, frame update $-\tau$, initial frame exponent | `mads::gamma` (`householderClamp` = 2^−γ), `mads::frameExpStep` (= −τ > 0), `mads::d0` |

Where the code differs from the README's formulation:
- The last prediction step has its own weight, `mpc::weightP` (= 2^`mpc::log2P`).
- The reference is held constant over the horizon: every error is against the current `yref`.
- Constraints are not hard: MADS's progressive barrier ranks candidates by a violation measure, and the nominal model is always constrained.
- With `DELAY_COMPENSATION`, the decision variables are $u_{k+1}..u_{k+N_u}$ and $u_k$ is known; without it they are $u_k..u_{k+N_u-1}$.

## Building and running the simulation

There is no build system and no unit-test framework. The closed-loop test bench `testMain.cpp` is the test: it simulates the controller against a plant, reports constraint violations and RMSE, and writes trajectories.

```bash
cd cpp/ScenarioMPC_ARX
# default setup.h (float + CONVERSIONS_MODE + NRMLZ): plain g++
g++ -std=c++14 -O2 -I . -o sim *.cpp && ./sim
# fixed point (FIXED in setup.h): needs the Xilinx ap_types headers
# (github.com/Xilinx/HLS_arbitrary_Precision_Types, include/) and a stub
# hls_math.h (it is included, nothing from it is used):
#   printf '#pragma once\n#include <cmath>\n' > <stub_dir>/hls_math.h
g++ -std=c++14 -O2 -I <stub_dir> -I <ap_types>/include -I . -o sim *.cpp && ./sim
```

- `passiveLearning/` is not part of the build: it holds unused code. `systems/` holds headers only (one per system, see "Systems and plants" below).
- The default `setup.h` is floating point with `CONVERSIONS_MODE`, `NRMLZ`, `USE_SCENS_COST` and `USE_SCENS_CONSTR`, and `CTRL_MODE_PL` (the current work is passive learning, see "Passive learning" below). For hardware, also uncomment `FIXED`.
- The pendulum in fixed point requires `NRMLZ` (there is an `#error` otherwise).
- **Output location.** Floating-point builds write into `FloatSimulations/` (created if missing). Fixed-point builds write into the working directory, which in Vitis is `.../hls/csim/build`.
  - `testbench_settings::nRuns == 1` writes `output.txt`.
  - `nRuns > 1` writes `runs_<sys>_<ctrl>_<plant>_<NNN>.txt` plus `..._summary.txt`.
  - `plotSim.m` plots both (see its header; `opts.isVitisSim` selects the Vitis folder, per tag). It reads every selected run once into one table, `runs` (one row per run: group, tag, file, summary, metrics), whose cell column `data` holds each run's own table (one row per step); figures loop over runs, and per-group operations use `groupsummary`/`findgroups`. It recomputes the metrics from the run files and checks them against the summaries. For passive learning, `zonotopeDiagnostics.m` computes per run the centre error $e_k=\|D_G^{-1}(c_k-\theta^*)\|_\infty$, the containment $m_k=\min\{\|\xi\|_\infty: G_k\xi=\theta^*-c_k\}$ (one `linprog` per step, rows scaled by $D_G^{-1}$; $\theta^*\in\mathcal Z_k \iff m_k\le1$, `Inf` when infeasible) and the half-widths $d_i(k)$; $D_G$ comes from the run's row $k=0$, which holds $\mathcal Z_0$ (the log is written before each update). It replaces `plotOutputCpp.m` and `plotMultipleOutputsCpp.m`. `plotZonotopes.m` (called by `plotSim` once per PL experiment, `opts.zonotopes`) draws one tile per run: $\mathcal Z_0$, every zonotope produced by an update (solid, coloured by update order within the run), the edges of the strips that produced them that cut $\mathcal Z_{k}$ (dotted, same colour, drawn across the axes box because the cut itself is an edge or face of $\mathcal Z_{k+1}$), strips that missed $\mathcal Z_k$ (dashed red) and θ*; in 3-D for `nUnc` = 3 (polyhedron edges = convex-hull edges between non-coplanar faces), 2-D projections without strips and one figure per run for `nUnc` > 3.
  - `<sys>` is `ACTIVE_SYS_TAG`, set in the dispatch of `system_configs.h` (`simple`, `benchmark`, `milano`, `buck`, `buckloss`, `alberto`, `demo`, `pendulum`; no underscores). `<ctrl>` is `scen`, `scencost`, `scenconstr` or `noscen`, plus `_dc` (delay compensation) or `_latNN` (emulated latency), plus the control mode `_scmpc`, `_pl` or `_al`. `<plant>` is `nl` or `arx`. Example: `runs_pendulum_scen_pl_nl_001.txt`. In `testMain.cpp` the part before `<plant>` is `fileTag`.
  - Float and fixed point are not in the name: they are told apart by the folder.

### Configuration is by editing headers, not compiler flags

Mode flags and selectors are `#define`s; constants are `constexpr`. Only what the preprocessor itself must see stays a macro: what is tested in `#if`, `ACTIVE_SYSTEM` and the system ids, and the arguments of `HLS_PRAGMA(...)`.

- `setup.h`, the "TARGET SELECTION" block and below:
  - mode flags: `FIXED`, `CONVERSIONS_MODE`, `NRMLZ`, `USE_SCENS_COST`, `USE_SCENS_CONSTR`, `DELAY_COMPENSATION`;
  - selectors: `ACTIVE_SYSTEM`, `CTRL_MODE` (SCMPC / passive learning / active-learning stub), `PRAGMA_PROFILE`;
  - hyperparameters, grouped in namespaces and always used qualified (no aliases): `mpc::predHrzn`, `mpc::ctrlHrzn`, `mpc::log2Q/log2P/log2R`; `scen::log2nScen`; `mads::iter`, `mads::frameExpStep`, `mads::gamma`, `mads::frameExpMin`, `mads::d0`. These are global for now, shared by every system.
- `systems/system_<name>.h`, per system: everything listed at the top of `system_configs.h` (dimensions, physical constants, initial values, fixed-point types, optional test-bench section). See "Systems and plants".
- `testbench_config.h` (test bench only): namespace `testbench_settings` (`nRuns`, `nSim`, `randomTruePlant`, `testbenchSeed`, `computeDelayFraction`), and the plant selector `PLANT_MODEL` (`PLANT_MODEL_ARX` or `PLANT_MODEL_PHYSICS`). It is kept out of `setup.h` on purpose: everything in `setup.h` may change the RTL, nothing in the test-bench headers can. `PLANT_MODEL` stays a macro because it selects code with `#if` and the `PLANT_TAG` file-name literal.

### Vitis flow (on the author's machine; not available in this environment)

C simulation, then synthesis, then C/RTL co-simulation. Vitis reports co-simulation "Pass" whenever `main()` returns 0, so the test bench does the real check:

1. C simulation writes `golden_u.txt` (run 0's applied inputs).
2. Co-simulation (`__RTL_SIMULATION__`) compares the RTL's inputs against it and returns 1 on any mismatch, or if the file is missing.

So run C simulation first, and set `testbench_settings::nRuns = 1` for co-simulation: only run 0 is compared, and the RTL's state is not reset between runs.

## Verifying changes

The established check for refactors and pragma changes is that **C simulation output is byte-identical to the previous commit**:

1. Build the old tree (`git archive <rev> cpp/ScenarioMPC_ARX`, which includes `systems/`) and the new tree with the same configuration (`nRuns` reduced, e.g. 3). Set every mode flag explicitly in both trees: the committed defaults have changed over time (before `qol/log2-weights`, `CONVERSIONS_MODE` and `NRMLZ` were off).
   - Fixed-point output changed on purpose with the per-system files (47f89ec and after): the bounds became `constexpr double`, no longer rounded to `output_type`/`input_type` (the pendulum had `yMax` = 0.899994, `deltaY` = 0.010010). Comparisons of fixed point across that point differ; float is identical.
   - Fixed-point output changed on purpose again with the fixed-point fixes (591ca0c..a166a68: rounded strip constants, exact half-code converter bias, symmetric poll steps, integer poll directions). 9635c5a (bias 2047.5) also changes float.
   - The output-file format changed in f15966f (digital columns printed with `%f`, `vol` only in PL/AL) and file names gained the control-mode tag in 4a2f7d2. Across those points, compare the numbers, not the bytes.
   - The test bench moved to `double` in 24b0480..78ee41e. Fixed-point output changes (the plant side is no longer quantized to `output_type`/`input_type`), and so does float: the ADC model now rounds (`std::nearbyint`), where the float build used to truncate. Comparisons across that range differ in both.
2. Run both and `cmp` every output file.
3. Do this across a matrix of configurations: systems (pendulum, buck converters), fixed and float, the three pragma profiles, with and without scenarios, delay compensation, passive learning.

Pragmas never change C simulation, so any difference is a behaviour change. Hardware effects (timing, latency, instance counts) can only be checked from Vitis reports (`csynth.rpt`, `hls_compile.log`, implementation reports), which the user provides.

## Architecture

**Header chain.** `setup.h` → `system_configs.h` → `systems/system_<name>.h`, then `types.h`.
- `system_configs.h`: the registry. System ids (macros, defined before anything tests `ACTIVE_SYSTEM`), `WORD_LENGTH`, the dispatch that sets `SYSTEM_FILE` to the active system's file and includes it, then `types.h`, then `static_assert`s on the system's constants (constraints inside the physical ranges, `DELTAY > 0`, ...). Its header comment lists what every system file must define.
- `systems/system_<name>.h`: the controller's *model* of one system (`system_buck.h` holds `BUCK` and `BUCK_LOSS`). Dimensions (`constexpr int`); physical constants `UMINPHYS`..`YMAX`, `DELTAY`, `SIGMA_UNNORM`, `Ts` and the `*Init` arrays (`constexpr double`); under `#ifdef FIXED`, the fixed-point types whose range depends on the system. A floating-point-only system (`SIMPLE`, `BENCHMARK`, `MILANO`, `GAIN_DEMO`) stops a `FIXED` build with `#error`. A system without a rate limit sets `DELTAY = YMAXPHYS − YMINPHYS`.
  - `Ts` must be the one the ARX model was discretized at (10 µs for the buck converters, 10 ms for the pendulum, a convention for the abstract systems). The test bench logs it as the last column of the output files, and the MATLAB plots use it for the time axis. The pendulum's single source is physical: `PEND_L0`, `PEND_M0`, `PEND_REL_UNC` (±50 % since 07564e7; at ±20 % the strips are wider than the zonotope and PL never learns). Its `Z0` (`thetaNominalInit`, `generatorsInit`, closed-form `constexpr` from `PEND_P1`, `PEND_P2`, `PEND_ALPHA`, `PEND_BETA`) is the minimum-area parallelogram containing the image of the l, m box in (θ₂, θ₃); θ₁ = 2 is certain (zero row, `nUnc` = `nGens` = 2). The test-bench plants draw l, m from the same constants. The zonotope centre is not θ(l₀, m₀) (the map is nonlinear), so never recover l, m from `thetaNominalInit`; `thetaTrueInit` is θ(l₀, m₀).
- `types.h`: the system-independent types (normalized quantities, 12-bit codes, MADS internals) and the aliases that refer to the system's types (`norm_*_type` without `NRMLZ`, `digital_*_type` without `CONVERSIONS_MODE`); everything is `double` without `FIXED`. It must come after the system file.
- `setup.h`: mode flags and selectors, the hyperparameter namespaces `mpc`, `scen`, `mads`, the conversion/normalization constants (namespaces `dig`, `nrmlz`, `conv`, each defined in every mode, as the identity when its mode is off), `StripCoeffs`, pragma profiles, every prototype, and the `extern` declarations of the controller state.
- `plant.h`: the *true* plant for the test bench. It is never synthesized. See "Systems and plants".

**Systems and plants.** One file per system holds both its model (synthesized) and, optionally, its test-bench code. `plant.h` includes the active system file a second time:
- First pass (every file, via `setup.h`): only the model section.
- `plant.h` defines `TbRng` and `ArxPlant` (with `plantSampleTrue`, `plantReset`, `plantNextOutput`, `plantPrintParams`, `plantPush`), then `#define SYSTEM_TESTBENCH_PASS` and `#include SYSTEM_FILE`.
- Second pass: the system's test-bench section, which can build on `ArxPlant`. A system file with such a section has the form `#ifndef SYSTEM_TESTBENCH_PASS` (model) `#else` (test bench) `#endif`, and must not have `#pragma once` (it would skip the second pass: with it, the pendulum silently ran the ARX plant). Each pass happens once because `system_configs.h` and `plant.h` have `#pragma once`. A system with only the ARX plant keeps `#pragma once`; its second pass adds nothing.
- A system file includes nothing. The test-bench section must not be reachable from synthesized files: check with `g++ -E` on a synthesized `.cpp` (no `TbRng`/`ArxPlant`).
- A model other than ARX is a struct derived from `ArxPlant` (`PendulumPlant : ArxPlant`, with l, m and the ODE state) plus overloads of only the functions that differ; overload resolution prefers the derived overload and falls back to the `ArxPlant&` one (`plantPush` is shared). The section sets `using Plant = ...;` and `PLANT_TAG` for each `PLANT_MODEL` it implements; otherwise `plant.h` falls back to `ArxPlant` and `"arx"`. `testMain.cpp` declares `Plant plant;`.
- Computational delay (`computeDelayFraction`): `plantPush` stores the interval's average input in `uHist` (all a discrete-time ARX plant can represent) and `uEarly`/`uLate`/`fEarly` for models that apply the switch exactly (the pendulum's Euler sub-steps hold `uLate`).
- The default ARX plant draws θ from the controller's initial zonotope, a wider population than the pendulum's l, m ± 20 % (input gain 0.22–1.95 vs 0.58–1.95 times nominal); with it, low-gain draws starting at y = −0.78 can be lost.
- ARX plants are equation-error models: they regress on the *measured* outputs (`p.yMeasHist`), i.e. the noise acts as a process disturbance. This is the noise model the passive-learning strip assumes (Bravo, Alamo, Camacho 2006, eq. 1): |y_k − φ_kᵀθ| ≤ σ holds for the true θ. With pure sensor noise (the pendulum's nonlinear plant) the residual bound is σ(1 + Σ|aᵢ|) instead: the system file's `SENSOR_NOISE` selects which one the strip uses.
- The test bench is all `double` outside `controller()`. Hardware types appear only at its boundary: ADC codes in and the DAC code out with `CONVERSIONS_MODE`, the physical values in the system's `output_type`/`input_type` without it. The ADC model (`ADConvertY`, `conversions.cpp`) is `std::nearbyint` (ties to even) plus clamping to the code range: on 10^7 random inputs, ties and out-of-range values included, it gives the same codes as the old `ap_ufixed<12,12,AP_RND_CONV,AP_SAT>` conversion. The converter gains (`dig::yADCGain`, `dig::uDACGain`, ...) are `constexpr double`; there are no converter-gain fixed-point types (`output_adc_coeff_type`/`input_dac_coeff_type` are gone).
- `testMain.cpp` naming: `yTrue` (plant output), `yMeas` = `yTrue` + noise (what the ADC sees), `uCtrl` (what `controller()` returned), `uApplied` (what the DAC holds at the start of the interval).
- Output-file columns, space-separated, read by name by the MATLAB scripts (`readtable(..., VariableNamingRule="preserve", Delimiter=" ")`): `uAppliedLog yMeasLog yref uMin uMax yMin yMax deltaY [uAppliedDigLog yMeasDigLog] [vol thetaCenter thetaGens thetaTrue stripEmpty clipSkip stripPhi stripY stripEps] Ts`.
  - The digital columns exist only with `CONVERSIONS_MODE`.
  - The zonotope columns exist only with `CTRL_MODE_PL`/`CTRL_MODE_AL`. `stripEmpty` is 1 when the update of that step was skipped because the strip missed the zonotope (`plStripEmpty`, a test-bench-only global under `#ifndef __SYNTHESIS__`); `clipSkip` is 1 when it was skipped for ADC clipping (`plClipSkip`, see "Passive learning"); the console prints both counts per run. `vol` is the volume relative to step 0. `thetaCenter` (`nUnc` rows), `thetaGens` (`nUnc` × `nGens`) and `thetaTrue` (the plant's θ, `nUnc` rows) are physical (denormalized with `DgInit.Dg` and `thetaNominalInit` under `NRMLZ`), only the uncertain parameters (`UNC_MAP`), written as MATLAB matrices without spaces (`[a;b]`, `[a,b;c,d]`); the scripts convert them with `cellfun(@str2num, ...)`.
  - `stripPhi` (`[a;b]`, `nUnc` rows), `stripY`, `stripEps`: the strip of step k in the same physical coordinates, |`stripY` − `stripPhi`ᵀθ| ≤ `stripEps` over the uncertain parameters (`stripY` is y(k) minus the certain parameters' known terms; `stripEps` = `EPS_UNNORM` as rounded into `nrmlz::eps`, with the strip scale $2^s$ divided out). `controller.cpp` converts the normalized strip back (test-bench globals `plStripPhi`, `plStripY`, `plStripEps`, derivation in a comment there). Row k holds $\mathcal Z_k$ (before the update) and the strip of step k; the update's result is in row k+1. Check: on ARX plants θ* satisfies every unclipped strip, and every new zonotope's support along `stripPhi` touches the strip edge.
  - In the logging loops, `i` (0..`nUnc`−1) indexes `thetaCenter`/`thetaGens` and the log arrays; `UNC_MAP.full[i]` indexes the `nTheta`-long arrays (`DgInit.Dg`, `thetaNominalInit`, `plant.theta`).
- `testbench_config.h`: the experiment settings (`testbench_settings`), included by `testMain.cpp` only.

**`controller()` (`controller.cpp`)** is the HLS top level, with `ap_ctrl_hs` control, 12-bit ADC inputs `yCurrDig`/`yrefDig`, and the DAC value as return. State persists across calls in file-scope globals defined without `static`: zonotope `thetaCenter`/`thetaGens`, `yHistCtrl`/`uHistCtrl`, `uOptPrev` (warm start), `uAppliedCtrl` (delay compensation). `initControllerState` sets them from the `*Init` arrays; the warm start and `uAppliedCtrl` start from `uHistInit[0]`. The step order documented at the top of the file matters (time k vs k−1 data). A call does:

1. Convert and normalize the inputs.
2. Warm start: shift the previous solution.
3. Passive learning only: strip–zonotope intersection (`boundStripZonotopeIntersectionNew`, see "Passive learning").
4. `generateScenarios`: xorshift32 PRNG, then θᵢ = c + Gξᵢ.
5. `computeArxCoeffs`: fold the normalization into per-model coefficients; row `scen::nScen` is the nominal model.
6. `MADSARX`: `mads::iter` iterations. Each runs `generatePollMatrixArx` (Householder directions), then `progressiveBarrierPollingArx`, which evaluates 2·`mpc::ctrlHrzn` poll points and selects by (violation, cost).
7. Denormalize and convert the output. The input history (`uHistCtrl`, `uAppliedCtrl`) stores the normalized value of the code sent (`dig2ctrlU`), not the unrounded optimum: the regressor then holds the input the plant received, so the strip needs no DAC term.

The starting point is evaluated through the same poll call site, as an iteration −1 (`startOnly`).

**Passive learning** (`CTRL_MODE_PL`; `CTRL_MODE_AL` is a stub). Each call intersects the zonotope with the strip of the new measurement, $|y_k - \varphi_k^\top\theta| \le \varepsilon$ (`nrmlz::eps` = normalized `EPS_UNNORM` times $2^s$, see the strip scale below; `setup.h`: with G = 1 + Σ max over $\mathcal Z_0$ of $|a_i|$ and $q_y$ = `dig::yStep` (the ADC step, 0 without `CONVERSIONS_MODE`): `SIGMA_UNNORM` + $(q_y/2)$·G for equation-error noise, (`SIGMA_UNNORM` + $q_y/2$)·G when the system file sets `SENSOR_NOISE`; derivation in `setup.h`. Model error is not included), with Bravo, Alamo, Camacho 2006 (Algorithm 1), in `boundStripZonotopeIntersection.cpp`:
- The strip is first tightened to the zonotope's support along $\varphi$: tight-strip centre `tsc` and half-width `tsr` (≤ ε).
- If the strip misses the zonotope (`tsr` < 0, tested on the exact sum of the tight offsets) the update is skipped. Under the assumptions ($\theta^*\in\mathcal Z_0$, residual ≤ ε at every step) this never happens, so it marks a violated assumption; without the skip the new zonotope would lie in the gap, outside both, and $\theta^*$ would be lost for the rest of the run.
- For each generator $s$ with $\varphi^\top g_s \ne 0$, a candidate zonotope keeps $n_g$ generators (the ratios $r_c$ = (`tsc` − `cproj`)/$p_s$, $r_s$ = `tsr`/$p_s$, $r_j = p_j/p_s$, $p_s$ = `gproj[s]`, one division each); its volume (`zonotopeVolume`, a determinant over the `nUnc` uncertain parameters) decides the best candidate. The zonotope is replaced only if a candidate is smaller.
- Fast path when `nGens == nUnc` (the pendulum, the buck converters): candidate $s$ scales column $s$ by `tsr`/$p_s$ ($p_s$ = `gproj[s]`) and subtracts multiples of it from the other columns, which leaves the determinant unchanged, so its volume is (`tsr`/$|p_s|$)·vol(Z). The best candidate is the largest $|p_s|$, and it is smaller iff `tsr` < max $|p_s|$: no `zonotopeVolume` call. Same result as the general search (identical on 2·10^5 random 2×2 and 3×3 cases; buck runs byte-identical). The general search differs on exact ties (`tsr` = $|p_s|$, a strip that carries no information): it computes the candidate's volume 1 ULP smaller and replaces Z by the same set with a generator's sign flipped, which changes the scenarios $c + G\xi_i$ and so the trajectory.
- ADC clipping: a code at 0 or 4095 bounds y only on one side, so no ε covers it. The update is skipped while y(k) or any of the `na` outputs in φ(k) is clipped (`clipHold` in `controller.cpp`, set to `na` by a clipped y(k), minus 1 per step). The strip is still computed every call (fixed latency); only the copy into the zonotope is skipped. Inputs need no test: the history holds the sent, saturated u.
- Only the `nUnc` uncertain parameters are in the zonotope (`UNC_MAP`); `controller.cpp` removes the certain parameters' known contribution from the strip centre.
- The update works on the normalized zonotope; normalization and update commute (README).
- **Strip scale.** `controller.cpp` multiplies the strip centre, φ and ε by $2^s$ (`STRIP_LOG2_SCALE`, `setup.h`): the largest integer with $2^s\cdot\max|\varphi_i| < 1$ over $\mathcal Z_0$'s samples (pendulum 6, buck 2, buck_loss 1). The strip is homogeneous, so the set is the same and float output is byte-identical; in fixed point it is a shift that puts every system's strip in the same ranges, so one set of PL types serves all (sizes and measured ranges in the `types.h` comment).
- **Fixed-point PL types** (`types.h`, `NRMLZ` block; validated 2026-12-14, 10 runs × 960 steps per system):
  - `zono_type` (`ap_fixed<32,4>`) stores the zonotope (`thetaCenter`, `thetaGens`) and is used by the update and `zonotopeVolume`. With `theta_type`'s 16 fractional bits the rounding of each update eroded the thin direction of the buck zonotopes until θ* was lost. `controller.cpp` rounds it once into `theta_type` copies for `generateScenarios`/`computeArxCoeffs`, so the scenario datapath keeps its width.
  - `theta_type` has 3 integer bits under PL (2 in SCMPC): Bravo's update need not stay inside $\mathcal Z_k$, and the normalized centre reached |c| = 2.8 (buck).
  - The strip centre is held exactly in `strip_center_type` (`ap_fixed<48,8>`: sample − offset and every product are exact) and rounded once, in sc ± ε.
  - The update divides each ratio straight into `ratio_type` (`ap_fixed<25, I>`, I = `ratioIntBits()`, the smallest with $2^{I-1}$ > `nGens`): $|r_j| \le 1$, $|r_s| < 1$, and $|r_c| \le n_g$ because `tsc` lies in the support strip, of half-width $\sum_j |p_j| \le n_g|p_s|$. Every update product is then 25 × 32 bits (2 DSPs); the former reciprocal `proj_inv_type` and its saturation guard `PROJ_MIN` are gone (the guard never triggered in 40 fixed-point runs of 960 steps: identical output without it). In the fast path the dividend is selected first (`tsr` for j = s, `gproj[j]` otherwise, both with 23 fractional bits, held exactly in `tight_strip_center_type`) and divided once, so there are `nGens` + 1 dividers, not 2·`nGens` + 1 (8cdd84e, bit-identical). HLS builds them as sequential dividers of about 55 cycles each.
  - `setup.h` `static_assert`s that the `StripCoeffs` values fit their per-system types: `stripCoeffsDouble()` is the one formula, rounded by `computeStripCoeffs` and bounded (signed min and max) by `stripCoeffBounds()`; each assert writes its type's range (`ap_ufixed<W,I>`: [0, 2^I), `ap_fixed<W,I>`: [−2^(I−1), 2^(I−1))). Without them the pendulum's θ₃ coefficient saturated after the ±50 % change (strip 3.3× off; this also changed fixed-point SCMPC, whose θ₃ range was 3.3× too narrow) and so did the buck's `qmyInvDmc0` (1.00004 in `ap_ufixed<21,0>`).
  - Results (2026-12-17, with the ratio divisions): θ* kept in every run for pendulum ARX, buck and buck_loss (max residual at θ* 0.56 ε, 0.99 ε, 0.93 ε); pendulum nonlinear 8/10 (runs 4 and 7: model error and a fallen pendulum). RMSE as in float; final volumes close to float (buck_loss up to 0.065 vs 0.027).
  - Hardware (2026-12-18, pendulum PL, BALANCED, Vitis 2026.1, 8cdd84e): DSP 94 → 50 in HLS (`boundStrip` 62 → 18: nine 32 × 25 products), 56 post-route (Vivado maps a few more operations to DSPs); `boundStrip` 80 cycles, controller 34402; post-route LUT 8840, FF 11567, no BRAM; post-route clock 9.644 ns (met). C/RTL co-simulation passed (`nRuns` = 1, about 1 h). HLS still estimates 8.08 ns for `boundStrip` (slack −0.78 ns against the 7.30 ns budget): the schedule alone is 7.208 ns (`verbose.sched.rpt`), the rest is the post-binding wire-delay estimate ("Wire Delay Mode is ON" in `hls_compile.log`), which reports no path. Vivado's critical path is in the support-strip offsets (`boundStripZonotopeIntersection.cpp`, lines 190–198: `supStripOffset` ± `cproj`, the comparisons with the strip offsets and the selects; net delay 4.3 of 8.8 ns, fanout 55).
  - The general path's elimination (`volumeZonotope.cpp`, `A[i][k] / A[k][k]`) is not validated in fixed point: no fixed-point system uses it.

**`costFunctionArx`** is the hot spot: `mpc::predHrzn` prediction steps (a true recurrence) × (`scen::nScen`+1) independent models. It returns `cost[0]` (tracking + input) and `cost[1]` (constraint violation).

With `DELAY_COMPENSATION`, a call at k computes u(k+1) and treats u(k) as known (`DC_STEPS`, `nUKnown`).

## HLS conventions and pitfalls

- **How pragmas are written.**
  - Every pragma sits inside `#ifdef PRAGMAS`, which `FIXED` defines.
  - Profile-dependent pragmas come from the `PRAGMA_*` macros in `setup.h`.
  - A pragma whose argument is a macro must use `HLS_PRAGMA(...)`, because the HLS pragma parser does not expand macros.
  - Each pragma has a comment explaining why it is there; keep that convention and the existing long rationale comments.
- **Profiles.** `PRAGMA_PROFILE` is AREA, BALANCED or LATENCY. All three compute identical numbers; they differ only in the model-loop pipelining, the ARX term unrolling, and the number of `costFunctionArx` instances (`ALLOCATION` in `MADSARX.cpp`). BALANCED is the one used in the paper.
- **Recent Vitis versions pipeline loops and inline functions on their own,** hence the explicit `PIPELINE off` / `INLINE off`. A `PIPELINE` pragma written before a loop applies to the enclosing function, so put it inside the loop body.
- **Timing (10 ns).** In an II=1 loop, every loop-carried value must be a short operation.
  - `yPastCurr` is LUTRAM (partition on dim 2 only) so that `DEPENDENCE ... false` can apply. Complete partitioning into registers created a 21 ns recurrence.
  - The model-loop accumulators `ScenAcc` and `ViolAcc` are single additions, bit-identical to the rounding, saturating `cost_type` sums they replace. Don't revert them to `cost_type +=`.
- **MADS poll steps.** An `ap_fixed` right shift keeps the operand's format and rounds toward −∞, so shifting a direction in its own type made fine steps one-sided. The step $d\,2^{\delta}$ is shifted in `poll_step_type` (`ap_fixed<40,20>`) and rounded once into `norm_input_type` by the addition; directions are integers (`direction_type`, ties away from zero like `round()`); `mesh_exp_type` holds $2\Delta$ down to `2*mads::frameExpMin` (`static_assert`s in `setup.h`). The fill loop in `generatePollMatrixArx` pipelines the columns and unrolls the rows, so only `nOpt` copies of the 40-bit logic exist (BALANCED, 2026-11-11: 13328 LUTs, 34318 cycles; with one copy per entry it was 21088 LUTs).
- **Single call site.** `costFunctionArx` must keep a single call site. Otherwise HLS clones it (`costFunctionArx_1`) and ignores the `ALLOCATION` pragma (warning HLS 214-300).
- **Bit-exactness.** Fixed-point changes must keep C simulation bit-exact, or be deliberately validated. Types use `AP_RND_CONV`/`AP_SAT`, so regrouping additions is not free.
  - Exception: the weighted terms of `cost[0]` (the input term ·2^`log2R`, the output terms ·2^`log2Q`/2^`log2P`). A term is a square times 2^r, so the bits it loses when rounded to `cost_type` can be exactly half an LSB (a tie, where the result depends on the running sum's parity) only if r + (fractional bits of `cost_type`) is odd. With every such sum even, each term rounds on its own, and the saturating sum of non-negative terms is min(total, max) in any order.
  - This is why moving the input term out of the k loop was bit-identical in fixed point: the pendulum has 20 fractional bits and r = 2, 4, 4. With an odd `log2R`, about 1% of random evaluations differ by 1–2 LSB.
  - In floating point the same reordering does change the cost by about 1 ULP (unit in the last place) in about 1% of evaluations. Trajectories change only if that flips a MADS comparison.
- **Cost weights are powers of two, defined by their exponents** (`mpc::log2Q`, `mpc::log2P`, `mpc::log2R` in `setup.h`; `pow2()` also handles negative exponents).
  - Fixed point applies `weightQ`/`weightP` as left shifts. It multiplies by `weightR`: a constant power-of-two multiply is only wiring, whereas an `ap_fixed` right shift keeps the operand's format and drops bits.
  - With `NRMLZ`, `weightR = 2^log2R` is in normalized units. Without it, `weightR` is the equivalent physical weight, 2^`log2R` · ((`YMAXPHYS`−`YMINPHYS`)/(`UMAXPHYS`−`UMINPHYS`))², which makes the two problems differ only by the positive factor g_y² (same minimizer). Use the `*PHYS` (normalization) ranges, not the constraint bounds `YMAX`/`UMAX`.
  - `static_assert`s on `width`/`iwidth` check that each 2^e fits its type (`output_weight_type` in `types.h`, the per-system `input_weight_type` in the system files). Without them an out-of-range weight would silently become 0: before the exponents were introduced, the buck converters had `weightR` = 0 in fixed point.
  - **Current state:** `log2R = 2` is the pendulum's value. The buck converters need −3, so their fixed-point build fails that assert until the exponents become per system.
- **`ap_fixed` division keeps the dividend's fractional bits.** `1 / gproj` (an `int` dividend) returned an integer quotient, which then wrapped: 1/0.0123 gave 17 instead of 81. The dividend must carry the fractional bits the quotient needs (the PL ratios' dividends have 23).
- **The preprocessor cannot see `constexpr` values.** `#if nGens == nUnc` reads two unknown identifiers, which `#if` replaces by 0: it is `#if 0 == 0`, always true. Test `constexpr` values with an ordinary `if`.
- **`#ifdef` vs `constexpr`.** Use `#ifdef` only when the variants cannot both compile (different types, array sizes, or symbols that exist in one mode only). When they differ only in a number, use a `constexpr` value in ordinary code (e.g. `DC_STEPS`): both variants are then compiled in every build, and the folded condition gives the same hardware.
- **No `double` in the datapath.** `double` is legal in HLS but becomes floating-point cores (`dadd`, `dmul`, converters). It is fine on the right-hand side of a global constant's initializer and in functions run only at initialization or in the test bench (`initControllerState`, `computeStripCoeffs`, `plant.h`). Physical constants and the constants derived only to compute others (`nrmlz` gains, `dig::yDACGain`/`uADCGain`) are `constexpr double`; what the datapath reads is a `static const` of its `ap_fixed` type, rounded once from the double value (by that type's quantization mode: `AP_TRN` truncates, up to 1 LSB). Checks: disassemble the synthesized objects in a `FIXED` build (only static initializers and `initControllerState` contain floating point), and the Bind Op section of `csynth.rpt` (2026-11-09, BALANCED: only add, sub, mul, shifts, compares, logic, muxes). `double * ap_fixed` does not compile (ambiguous), but assignments and comparisons with a `double` do.
- **Compile-time constants.** Tables derived from the `*Init` arrays are `constexpr` variables built by `constexpr` functions returning a struct (`UNC_MAP`, `DgInit` in `setup.h`). A `constexpr` variable's initializer must be a constant expression, so these are guaranteed compile-time (C++14 has no `consteval`, and Vitis HLS does not support C++20). `ap_fixed` has no `constexpr` constructor, so `ap_fixed` constants are `static const` and initialized dynamically (see below).
- **Interval hull D_G** of the initial zonotope is `DgInit.Dg[i]` (`nTheta` entries, 0 for certain parameters, so divide only over `UNC_MAP` rows). `initControllerState` and `computeStripCoeffs` both use it. `computeStripCoeffs` works in double from the `*Init` arrays and rounds only into the `StripCoeffs` member types. Never route physical θ through `theta_type`: with `NRMLZ` it is sized for the normalized zonotope (`ap_fixed<18,2>` for the pendulum). Doing so used to saturate θ₁ = 2 and zero G₁₁ = −10⁻⁶, giving the fixed-point controller a model a few percent off the float one (fixed in f313012).
- **Header-defined references need `static`.** A namespace-scope `const`/`constexpr` *object* has internal linkage, but a reference does not: `static constexpr const double (&thetaTrueInit)[nTheta] = thetaNominalInit;` (the pendulum) needs the `static`, or every `.cpp` that includes the header defines the same symbol and the link fails. VS Code IntelliSense flags this line ("expression must have a constant value"); g++ and clang++ accept it, and it is a constant expression.
- **`static const ap_fixed` constants** are initialized dynamically. Vitis HLS 2026.1 co-simulation matched C simulation with them. The older toolchain produced constant-zero RTL, fixed on branch `fix/hw-constants-on-e6e7d01`.

## Conventions

- Commit subjects use prefixes like `feat:`, `fix:`, `refactor:`, `perf:`, `chore:`, `wip:`.
- Development happens on feature branches. `vitis2026-pragmas` carries the Vitis 2026.1 work; `main` holds `README.md`.
