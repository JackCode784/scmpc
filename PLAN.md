# Plan: passive learning (PL) on the inverted pendulum

Hand-off for the next work sessions. Read `CLAUDE.md` first (architecture, conventions, verification). State at the time of writing: branch `refactor/simulation-data-print` at 78ee41e, not yet merged into `main`.

## 0. Where things stand

- The test bench is all `double` outside `controller()`. Hardware types appear only at its boundary (ADC codes in, DAC code out; physical values in the system's types without `CONVERSIONS_MODE`).
- The ADC model is `std::nearbyint` plus clamping. On 10^7 random inputs (including ties and out-of-range values) it gives the same codes as the old `ap_ufixed<12,12,AP_RND_CONV,AP_SAT>` conversion. Float changed: it used to truncate.
- In PL/AL mode the run files log, per step:
  - `vol`: volume relative to step 0;
  - `thetaCenter`: physical, `nUnc` rows;
  - `thetaGens`: physical, `nUnc` × `nGens`;
  - `thetaTrue`: the plant's θ, `nUnc` rows.
  Matrices are written as `[a;b]` / `[a,b;c,d]`, and the MATLAB scripts read them with `readtable(..., Delimiter=" ")` plus `cellfun(@str2num, ...)`.
- Every configuration builds: float and fixed, PL and SCMPC, with or without `NRMLZ`/`CONVERSIONS_MODE`, delay compensation, `DEBUG_PRINT`.
- Pendulum, 2 runs, RMSE:

  | Configuration | Run 1 | Run 2 |
  |---|---|---|
  | float + `NRMLZ` + conversions, PL | 4.40 | 4.44 (diverges) |
  | fixed + `NRMLZ` + conversions, PL | 0.64 | 0.73 |
  | float, no `NRMLZ`, no conversions, PL | 0.79 | 0.52 |

## 1. Small fixes (do first)

1. **`testMain.cpp`, zonotope logging: index the reduced and the full rows correctly.** This is latent: every current system has `nUnc == nTheta`.
   - In the fill loop, `r = UNC_MAP.full[i]` is a *full* index (0..`nTheta`−1). The log arrays and `thetaCenter`/`thetaGens` have `nUnc` rows, so they take `i`. `DgInit.Dg` and `thetaNominalInit` take `r`:
     ```cpp
     const int r = UNC_MAP.full[i];          // full index of the i-th uncertain parameter
     thetaCenterLog[i][k] = DgInit.Dg[r] * double(thetaCenter[i]) + thetaNominalInit[r];   // theta = c0 + D_G * theta~
     for (int j = 0; j < nGens; j++) thetaGensLog[i][j][k] = DgInit.Dg[r] * double(thetaGens[i][j]);
     ```
   - The print loops for `thetaCenter`/`thetaGens` run over `nTheta`: make them run over `nUnc`.
   - The `thetaTrue` separator tests `i != nTheta-1`: it should be `nUnc-1`.
   - Test: temporarily zero one row of a system's `generatorsInit` and check that the files have `nUnc` rows and no garbage.
2. **Log the volume in `double`.** `zonotopeVolume(thetaGens)` returns `vol_type`, which is sized for the buck converter and can underflow for the pendulum in fixed point. Compute it in the test bench from `double(thetaGens)`:
   - `nGens == nUnc`: |det|;
   - otherwise: the sum over column subsets, as `zonotopeVolume` does.

   The relative volume is the same in normalized and physical coordinates, because the two differ by the constant factor $\prod_i D_{G,i}$.
3. **Comments.** The pendulum's `output_type` comment still says the test bench logs in that type ("±4 rad covers a fall"). That's no longer true; see §6.
4. **CLAUDE.md.**
   - The test bench is `double`; the ADC uses `nearbyint`; the converter gains are `constexpr double` (`output_adc_coeff_type`/`input_dac_coeff_type` are gone).
   - The new output-file columns.
   - Regression note: from 7c17dee to 78ee41e fixed-point output changes (no more plant-side quantization), and float changes too (ADC rounding).

## 2. Debug PL on the pendulum (by hand)

Observations to start from (not diagnoses):
- Float PL with `NRMLZ` diverges. Fixed PL with `NRMLZ` and float PL without normalization track.
- In a diverging run, the centre's θ₁ moved to 1.79, although its initial interval is 2 ± 10⁻⁶, and `vol` reached 0.
- The pendulum has `SIGMA_UNNORM = 0`, and its default plant is the nonlinear model, so it does not satisfy the ARX equation exactly.
- Without `CONVERSIONS_MODE`, u leaves [`UMIN`, `UMAX`]. The input bounds are only a soft violation (`costFunctionArx.cpp`); with conversions, it is the DAC code range that clamps u.

The containment measure of §5 is the main debugging tool: for sound bounded-error learning, θ* must stay in $\mathcal Z_k$ whenever the noise bound holds.

## 3. Minimum-volume update for $n = n_g$

In `boundStripZonotopeIntersectionNew`, for `nGens == nUnc`:
- Candidate $s$ has volume $V_s = V\,\mathrm{tsr}/|\varphi^\top g_s|$. The column operations on the other generators don't change the determinant.
- So the best candidate is $s^* = \arg\max_j |\varphi^\top g_j|$, and the zonotope is replaced iff $\mathrm{tsr} < |\varphi^\top g_{s^*}|$.
- **Use `tsr` (the tightened half-width, ≤ σ), not σ:** the code scales $g_s$ by $\mathrm{tsr}/\varphi^\top g_s$.

Implementation:
- Keep the current search for `nGens > nUnc`. Select between the two with a plain `if (nGens == nUnc)` on the `constexpr` values, so both paths compile.
- The fast path has no `zonotopeVolume`, no `tmpGens` candidates, and one division (`1/gproj[s*]`).
- It works in whatever coordinates the update runs in (normalized here).

Verification:
- **Float:** this is the same decision as now, except for ties and determinant rounding, so the outputs should be byte-identical or almost. Check this before anything else.
- **Fixed point:** expect differences. The old determinants went through `vol_type`.
- **Hardware:** the `nGens` loop becomes a max-compare. Check `csynth.rpt` for the area freed by removing `zonotopeVolume` from the update.

## 4. One MATLAB plotting function

Replace `plotOutputCpp.m` and `plotMultipleOutputsCpp.m` with `plotSim(opts)`:
- **Options:**
  - `opts.isVitisSim`;
  - `opts.tags` (one or more experiments, default: every `*_summary.txt` found);
  - `opts.fileName` (a single file, e.g. `"output.txt"` or `"runs_scen_pl_nl_007.txt"`);
  - `opts.detail` (single-run detail figures).
- **Local functions:**
  - `data = readRun(f)`: `readtable(f, VariableNamingRule="preserve", Delimiter=" ")`, then the `str2num` conversions when `ismember('vol', ...)`, then derived matrices `C` (`nUnc` × T), `G` (`nUnc` × `nGens` × T), `thetaTrue` (`nUnc` × T).
  - `plotTracking(ax, data, color)`: y, Δy and u on given axes.
  - `plotZonotopeDiag(ax, data, color)`: the measures of §5.
  - `m = runMetrics(data)`: scalar measures per run, for the comparison figure.
- **Behaviour:**
  - A single file is the one-run case, plus detail figures.
  - Several runs give overlays, with runs that violate a constraint in red.
  - Several tags give a paired comparison: same seed, so the same plants.
- Create the figures and axes once, plot with explicit axes handles (`plot(ax(2), ...)`), and read each file once.
- Drop the CORA dependency (the `zonotope` class is used only for the 3-D plot).

## 5. Zonotope diagnostics

All measures are dimensionless, relative to the initial interval hull $D_G$ (`DgInit.Dg`; from MATLAB, as the row sums of $|G_0|$ of the first logged step).

| Measure | Definition | Plot |
|---|---|---|
| Relative volume | `vol` | `semilogy` |
| Normalized centre error | $e_k = \|D_G^{-1}(c_k-\theta^*)\|_\infty$ (1 = edge of the initial hull) | over time |
| Containment | $m_k = \|G_k^{-1}(\theta^*-c_k)\|_\infty$ for $n=n_g$ (for $n_g>n$: $\min\|\xi\|_\infty$ s.t. $G_k\xi=\theta^*-c_k$, one `linprog`); $\theta^*\in\mathcal Z_k \iff m_k\le 1$ | over time, with a line at 1 |
| Per-parameter band (single run) | one subplot per $\theta_i$: band $c_i\pm d_i$, $d_i=\sum_j|G_{ij}|$, and the line $\theta^*_i$ | replaces the 3-D zonotope plot, works for any $n$ |
| Hull width (several runs) | $d_i(k)/d_i(0)$ per parameter, overlaid, or median + interquartile band | over time |
| Per-run scalars | final relative volume, final $e_k$, fraction of steps with $m_k\le1$, RMSE | in the paired comparison figure next to the `scmpc` tag |

Note: with the nonlinear pendulum plant, θ* is the parameter vector of its Euler-discretized linearization, so containment is not guaranteed even when the update is correct. Showing that is part of the result. With `PLANT_MODEL_ARX`, containment must hold whenever |noise| ≤ σ.

## 6. Optional: the physical types `output_type`/`input_type`/`noise_type`

They are still needed:
- without `CONVERSIONS_MODE` they are the controller's port types (`digital_*_type`);
- without `NRMLZ` they are its internal types (`norm_*_type`, `phi_type`, ...).

In the usual hardware configuration (`CONVERSIONS_MODE` + `NRMLZ`) nothing uses them. Possible clean-up: rename them (e.g. `phys_output_type`), and size their range for what the controller's ports must carry, no longer for test-bench logging.

## 7. After floating and fixed point agree

1. **Size the PL fixed-point types for the pendulum.** `phi_type`, `proj_type`, `proj_inv_type`, `tight_strip_*`, `vol_type`, ... in `types.h` are the buck converter's. Move the system-dependent ones into the system files, as was done for the strip constants. Validate with float vs fixed over many runs: centre error and containment.
2. **Vitis synthesis of `CTRL_MODE_PL`** (BALANCED). Look at the latency added by the update (one call per step, one divider) and at area.
3. **Hyperparameter studies.** `feat/grid-search`:
   - support the `CTRL_MODE` selector (today only `flag X on/off` and `param`);
   - add the PL measures to the CSV (from the summary file).
   - Per-system hyperparameters (`log2R` for the buck converters) are still open.
4. **A benchmark system in place of the pendulum,** chosen from the literature.

## 8. Branches

- `refactor/simulation-data-print` → `main` once §1 is done.
- `feat/hyperparams` (approved, not merged) and `feat/grid-search` (to review) are based on an older `main`: merge `main` into them before use.
- `feat/tests` is unused; it can be deleted.
