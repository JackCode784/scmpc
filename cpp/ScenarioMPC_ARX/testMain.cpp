/**
 * @file  testMain.cpp
 * @brief PC-side closed-loop simulation for SCMPC on an ARX system.
 *
 * This file is a SOFTWARE-ONLY simulation harness.  It is never synthesised
 * by Vitis HLS; it exists to verify controller behaviour before flashing
 * hardware. It serves as the testbench for Vitis HLS.
 *
 * SIMULATION STRUCTURE
 * ---------------------
 * testbench_settings::nRuns independent runs (testbench_config.h). Each run:
 *  - draws its true plant (plantSampleTrue) and measurement noise from the
 *    test-bench generator, and resets the plant, the controller state and
 *    the controller's random generator - as if the hardware had just been
 *    reset, so every run is independent of the previous ones;
 *  - at each time step k:
 *     1. asks the plant for y(k) (plantNextOutput) and adds noise;
 *     2. converts y(k) and yref to digital samples (CONVERSIONS_MODE);
 *     3. calls controller(), which returns the optimal digital input;
 *     4. converts it back to physical units, applies it to the plant
 *        (plantPush) and logs everything.
 * The test bench only lets things "play": what the true system is, and
 * how its output is generated, lives in plant.h.
 *
 * OUTPUT FILES
 * ------------
 * Floating-point builds write into FloatSimulations/ (created if missing),
 * relative to the working directory; fixed-point builds into the working
 * directory itself, i.e. Vitis' csim/build folder, where plot*Cpp.m with
 * isVitisSim and the co-simulation check below look for them (TB_OUT_DIR).
 * testbench_settings::nRuns == 1: "output.txt", one row per step (format unchanged; the
 *              columns depend on the compilation mode) - plotOutputCpp.m.
 * testbench_settings::nRuns  > 1: "runs_<ctrl>_<plant>_<run>.txt", same format, one per run,
 *              plus "runs_<ctrl>_<plant>_summary.txt", one row per run with
 *              the true plant parameters and constraint-violation metrics -
 *              plotMultipleOutputsCpp.m. <ctrl> is scen / scencost /
 *              scenconstr / noscen (from USE_SCENS_COST/USE_SCENS_CONSTR)
 *              and <plant> is PLANT_TAG (plant.h), so builds with and
 *              without scenarios write side by side, never over each other.
 *
 * NOTE ON VARIABLE-LENGTH ARRAYS
 * --------------------------------
 * nSim is a constexpr so that yMeasLog[nSim] and uAppliedLog[nSim] are arrays with
 * compile-time-known sizes, NOT variable-length arrays (VLAs). VLAs are
 * arrays the size of which is a runtime variable. Such data structures
 * are forbidden.
 */

#include "testbench_config.h"
#include "setup.h"
#include "plant.h"
#include <stdio.h>
#ifdef _WIN32
  #include <direct.h>
  #define TB_MKDIR(dir) _mkdir(dir)
#else
  #include <sys/stat.h>
  #define TB_MKDIR(dir) mkdir(dir, 0777)
#endif

/* Folder for every file the test bench writes (see OUTPUT FILES above) */
#ifdef FIXED
  #define TB_OUT_DIR ""
#else
  #define TB_OUT_DIR_NAME "FloatSimulations"
  #define TB_OUT_DIR TB_OUT_DIR_NAME "/"
#endif

#if defined(USE_SCENS_COST) && defined(USE_SCENS_CONSTR)
  #define TB_CTRL_TAG "scen"
#elif defined(USE_SCENS_COST)
  #define TB_CTRL_TAG "scencost"
#elif defined(USE_SCENS_CONSTR)
  #define TB_CTRL_TAG "scenconstr"
#else
  #define TB_CTRL_TAG "noscen"
#endif

inline void generateReference(output_type yref[], int nSim);

int main(void)
{
    printf("\n=== SCMPC ARX simulation  |  system=%d  mode=%d ===\n\n",
           ACTIVE_SYSTEM, CTRL_MODE);
    printf("Operation modes:\n");
    printf("\tFixed point: %s\n", FIXED_PRINT);
    printf("\tADC/DAC: %s\n", CONVERSIONS_MODE_PRINT);
    printf("\tNormalization: %s\n", NRMLZ_PRINT);
    printf("\tUse scenarios in cost: %s\n", USE_SCENS_COST_PRINT);
    printf("\tUse scenarios constraints: %s\n", USE_SCENS_CONSTR_PRINT);
    printf("\tUse rand(): %s\n", PRNG_STDLIB_PRINT);
    printf("Experiment (plant.h):\n");
    printf("\tRuns: %d, true plant: %s, plant model: %s, seed: %u\n",
           testbench_settings::nRuns, testbench_settings::randomTruePlant ? "random" : "thetaTrueInit",
           PLANT_TAG, (unsigned)testbench_settings::testbenchSeed);
    #ifdef DELAY_COMPENSATION
    printf("\tTiming: delay compensation (each input applied at the next sampling instant)\n");
    #else
    printf("\tTiming: no delay compensation, controller latency %.3g of the sampling period%s\n",
           testbench_settings::computeDelayFraction, testbench_settings::computeDelayFraction == 0.0 ? " (ideal)" : "");
    #endif

    /* File tag: TB_CTRL_TAG plus the timing case - "" (ideal), "_latNN" (no
     * compensation, latency NN% of the period) or "_dc" (compensation) - so
     * that the three cases' files sit side by side. */
    char ctrlTag[48];
    #ifdef DELAY_COMPENSATION
    snprintf(ctrlTag, sizeof ctrlTag, "%s_dc", TB_CTRL_TAG);
    #else
    if (testbench_settings::computeDelayFraction == 0.0)
        snprintf(ctrlTag, sizeof ctrlTag, "%s", TB_CTRL_TAG);
    else
        snprintf(ctrlTag, sizeof ctrlTag, "%s_lat%d", TB_CTRL_TAG, int(testbench_settings::computeDelayFraction * 100.0 + 0.5));
    #endif

    /* CTRL_MODE tag */
    size_t n = strlen(ctrlTag);
    #if CTRL_MODE == CTRL_MODE_SCMPC
        snprintf(ctrlTag + n, sizeof ctrlTag - n, "_scmpc");
    #elif CTRL_MODE == CTRL_MODE_PL
        snprintf(ctrlTag + n, sizeof ctrlTag - n, "_pl");
    #elif CTRL_MODE == CTRL_MODE_AL
        snprintf(ctrlTag + n, sizeof ctrlTag - n, "_al");
    #else 
    #error "Unrecognized control mode."
    #endif

    printf("\n\n");

    /* Number of simulations steps, directly from testbench_config.h */
    constexpr int nSim = testbench_settings::nSim;

    /* Arrays to log one run's trajectory (reused by every run). */
    output_type yMeasLog[nSim];
    input_type  uAppliedLog[nSim];
    output_type yref[nSim]; // output follows this
    output_type yTrue;  // noise-free current output sample
    output_type yMeas;  // noisy current output sample
    noise_type noise[nSim];
    #ifdef CONVERSIONS_MODE
    digital_output_type yMeasDigLog[nSim];
    digital_input_type  uAppliedDigLog[nSim];
    #endif
    #if CTRL_MODE == CTRL_MODE_PL || CTRL_MODE == CTRL_MODE_AL
    vol_type volumes[nSim];
    double thetaCenterLog[nTheta][nSim];
    double thetaGensLog[nTheta][nGens][nSim];
    #endif

    /* Reference: the same for every run */
    generateReference(yref, nSim);

    TbRng rng(testbench_settings::testbenchSeed);

    #ifdef TB_OUT_DIR_NAME
    (void)TB_MKDIR(TB_OUT_DIR_NAME);   /* fails harmlessly if it already exists */
    #endif
    FILE* summary = nullptr;
    char fileName[128];
    if (testbench_settings::nRuns > 1)
    {
        snprintf(fileName, sizeof fileName, TB_OUT_DIR "runs_%s_%s_summary.txt", ctrlTag, PLANT_TAG);
        summary = fopen(fileName, "w");
        if (!summary) { printf("ERROR: could not open %s for writing.\n", fileName); return 1; }
    }
    int runsViolY = 0, runsViolDy = 0;

    bool coSimFailed = false;   /* set by the co-simulation check below */
    for (int run = 0; run < testbench_settings::nRuns; run++)
    {
    /* ------------------------------------------------------------------ */
    /*  This run's true system, noise and a freshly reset controller      */
    /* ------------------------------------------------------------------ */
    Plant plant;
    plantSampleTrue(plant, rng, testbench_settings::randomTruePlant);
    plantReset(plant);
    resetControllerState();
    pseudoRandReset();

    /* Input on the DAC when the interval starts (physical units, and its
     * digital code): initially the operating point of uHistInit. 
     * Without DC, uApplied remains for the first testbench_settings::computeDelayFraction
     * percentage of the new interval (then uCtrl takes its place). With DC,
     * uApplied contains u(k) computed by the controller at step k-1.*/
    input_type uApplied = uHistInit[0];
    #if defined(CONVERSIONS_MODE) && defined(DELAY_COMPENSATION)
    digital_input_type uAppliedDig = dig::uADCGain * double(uApplied) + double(dig::uBias);
    #endif

    /* Measurement noise, uniform in [-SIGMA_UNNORM, SIGMA_UNNORM] */
    for (int i = 0; i < nSim; i++) noise[i] = rng.uniform() * double(SIGMA_UNNORM);

    #ifdef DEBUG_PRINT
    double yMeasLog_f[nSim], yref_f[nSim], volumes_f[nSim], noise_f[nSim], yTrue_f, yMeas_f, uCtrl_f;
    for(int i = 0; i < nSim; i++)           noise_f[i] = noise[i].to_double();
    for(int i = 0; i < nSim; i++)           yref_f[i] = yref[i].to_double();
    #endif

    /* ------------------------------------------------------------------ */
    /*  Closed-loop simulation                                            */
    /* ------------------------------------------------------------------ */
    for (int k = 0; k < nSim; k++)
    {
        // Current zonotope volume computation
        /* sum of |det| over nUnc-column subsets: = |det(thetaGens)| when
         * the generator matrix is square, and still defined when it is not */
        #if CTRL_MODE == CTRL_MODE_PL || CTRL_MODE == CTRL_MODE_AL
        volumes[k] = zonotopeVolume(thetaGens);
        for(int i = 0; i < nTheta; i++)
        {
            #ifdef NRMLZ
            thetaCenterLog[i][k] = DgInit.Dg[i] * double(thetaCenter[i]) + thetaNominalInit[i];
            for(int j = 0; j < nGens; j++) thetaGensLog[i][j][k] = DgInit.Dg[i] * thetaGens[i][j] + thetaNominalInit[i];
            #else
            thetaCenterLog[i][k] = double(thetaCenter[i];
            for(int j = 0; j < nGens; j++) thetaGensLog[i][j][k] = double(thetaGens[i][j]);
            #endif
        }
        #endif

        #ifdef DEBUG_PRINT
        volumes_f[k] = volumes[k].to_double();
        #endif

        /* --- True plant output y(k), plus measurement noise ----------- */
        yTrue = plantNextOutput(plant);
        #ifdef DEBUG_PRINT
        yTrue_f = yTrue.to_double();
        #endif
        yMeas = yTrue + noise[k];
        yMeasLog[k] = yMeas;
        #ifdef DEBUG_PRINT
        yMeas_f = yMeas.to_double();
        yMeasLog_f[k] = yMeasLog[k].to_double();
        #endif

        /* --- Convert y(k) to digital ----------------------------------- */
        #ifdef CONVERSIONS_MODE
        digital_output_type yrefDig = ADConvertY(yref[k]);
        digital_output_type yMeasDig = ADConvertY(yMeas);
        yMeasDigLog[k] = yMeasDig;
        #else
        digital_output_type yrefDig = yref[k];
        digital_output_type yMeasDig = yMeas;
        #endif

        /* --- Call controller ------------------------------------------- */
        /*
         * controller() receives y(k) and yref as digital samples.
         * It returns uCtrlDig, which is the (possibly digital version of) 
         * u(k) in the receding-horizon sense.
         * The controller internally updates its own history; we do NOT
         * duplicate that update here.
         */
        digital_input_type uCtrlDig = controller(yMeasDig, yrefDig);

        /* Receding-horizon: only the first input of the solution is applied. */
        #ifdef CONVERSIONS_MODE
        const input_type uCtrl = DAConvertU(uCtrlDig);
        #else
        const input_type uCtrl = uCtrlDig;
        #endif

        #ifdef DEBUG_PRINT
        uCtrl_f = uCtrl.to_double();
        #endif

        /*
         * --- Input of the interval [k*Ts, (k+1)*Ts) --------------------
         * uAppliedLog[k] / uAppliedDigLog[k] log the input in force for (most of) it.
         * With DELAY_COMPENSATION this call returned u(k+1), applied at the
         * NEXT instant: the interval runs on the previous call's result,
         * already on the DAC. Without it, the result takes effect after the
         * latency testbench_settings::computeDelayFraction*Ts, the previous input before
         * that (no latency: the original test bench).
         */
        #ifdef DELAY_COMPENSATION
        uAppliedLog[k] = uApplied;
        #ifdef CONVERSIONS_MODE
        uAppliedDigLog[k] = uAppliedDig;
        uAppliedDig = uCtrlDig;
        #endif
        plantPush(plant, double(yMeasLog[k]), double(uApplied), double(uApplied), 0.0);
        uApplied = uCtrl;
        #else
        uAppliedLog[k] = uCtrl;
        #ifdef CONVERSIONS_MODE
        uAppliedDigLog[k] = uCtrlDig;
        #endif
        plantPush(plant, double(yMeasLog[k]), double(uApplied), double(uCtrl), testbench_settings::computeDelayFraction);
        uApplied = uCtrl;
        #endif
    }

    /* ------------------------------------------------------------------ */
    /*  Write this run's trajectory to file                               */
    /* ------------------------------------------------------------------ */
    if (testbench_settings::nRuns == 1)
        snprintf(fileName, sizeof fileName, TB_OUT_DIR "output.txt");
    else
        snprintf(fileName, sizeof fileName, TB_OUT_DIR "runs_%s_%s_%03d.txt", ctrlTag, PLANT_TAG, run);
    FILE* fp = fopen(fileName, "w");
    if (!fp) {
        printf("ERROR: could not open %s for writing.\n", fileName);
        return 1;
    }

    /* Digital columns only exist with ADC/DAC conversions (FIXED without
     * CONVERSIONS_MODE used to print uAppliedDigLog/yMeasDigLog, which are not
     * declared in that mode, and failed to compile) */
    fprintf(fp, "uAppliedLog yMeasLog yref uMin uMax yMin yMax deltaY");
    #ifdef CONVERSIONS_MODE
    fprintf(fp, " uAppliedDigLog yMeasDigLog");
    #endif
    #if CTRL_MODE == CTRL_MODE_PL || CTRL_MODE == CTRL_MODE_AL
    fprintf(fp, " vol thetaCenter thetaGens");
    if (testbench_settings::nRuns == 1) fprintf(fp, " thetaTrue");
    #endif
    fprintf(fp, " Ts\n");

    for (int k = 0; k < nSim; k++)
    {

        fprintf(fp, "%f %f %f %f %f %f %f %f",
                double(uAppliedLog[k]), double(yMeasLog[k]),
                double(yref[k]),
                double(UMIN), double(UMAX), double(YMIN), double(YMAX),
                double(DELTAY));
                
        #ifdef CONVERSIONS_MODE
        fprintf(fp, " %f %f", double(uAppliedDigLog[k]), double(yMeasDigLog[k]));
        #endif

        /* Print (normalized) nominal theta and generators over time */
        #if CTRL_MODE == CTRL_MODE_PL || CTRL_MODE == CTRL_MODE_AL
        fprintf(fp, " %e [", double(volumes[k])/double(volumes[0]));
        for(int i = 0; i < nTheta; i++) {
            fprintf(fp, "%.9g", double(thetaCenterLog[i][k])); if(i != nTheta-1) fprintf(fp, ";");
        }
        fprintf(fp, "] [");
        for(int i = 0; i < nTheta; i++)
        {
            for(int j = 0; j < nGens; j++) 
            {
                fprintf(fp, "%.9g", double(thetaGensLog[i][j][k]));
                if (j != nGens-1) fprintf(fp, ",");
            }
            if(i != nTheta-1) fprintf(fp, ";");
        }
        fprintf(fp, "]");

        if (testbench_settings::nRuns == 1)
        {
            fprintf(fp, " [");
            for(int i = 0; i < nTheta; i++) {
                /* Compute normalized true theta and record 
                (repeat every row for possible time-variant extension) */
                double thetaTrue_i = (thetaTrueInit[i] - thetaNominalInit[i]) / DgInit.Dg[i];
                fprintf(fp, "%.9g", double(thetaTrue_i)); if(i != nTheta-1) fprintf(fp, ";");
            }
            fprintf(fp, "]");
        }
        #endif

        fprintf(fp, " %e\n", Ts);
    }

    fclose(fp);

    /* ------------------------------------------------------------------ */
    /*  Constraint-violation metrics (physical units)                     */
    /* ------------------------------------------------------------------ */
    /*
     * maxViolY : largest distance of y(k) outside [YMIN, YMAX]  (0 = none)
     * nViolY   : number of samples outside [YMIN, YMAX]
     * maxViolDy, nViolDy: the same for |y(k) - y(k-1)| > DELTAY
     * rmse     : tracking RMSE, sqrt(mean((yref - y)^2))
     */
    double maxViolY = 0.0, maxViolDy = 0.0, sqErr = 0.0;
    int nViolY = 0, nViolDy = 0;
    for (int k = 0; k < nSim; k++)
    {
        const double y = double(yMeasLog[k]);
        const double v = (y > double(YMAX)) ? y - double(YMAX) :
                         (y < double(YMIN)) ? double(YMIN) - y : 0.0;
        if (v > 0.0) { nViolY++; if (v > maxViolY) maxViolY = v; }
        if (k > 0)
        {
            const double dy = y - double(yMeasLog[k - 1]);
            const double vd = ((dy < 0.0) ? -dy : dy) - double(DELTAY);
            if (vd > 0.0) { nViolDy++; if (vd > maxViolDy) maxViolDy = vd; }
        }
        const double e = double(yref[k]) - y;
        sqErr += e * e;
    }
    const double rmse = std::sqrt(sqErr / nSim);
    runsViolY  += (nViolY  > 0);
    runsViolDy += (nViolDy > 0);

    printf("%s run %3d: y outside [yMin,yMax] %3d samples (max %.4g), |dy| > deltaY %3d samples (max %.4g), RMSE %.4g\n",
           fileName, run, nViolY, maxViolY, nViolDy, maxViolDy, rmse);
    fflush(stdout); /* progress is visible during long (e.g. FIXED) multi-run simulations */

    if (summary)
    {
        if (run == 0)
        {
            fprintf(summary, "run");
            plantPrintParams(plant, summary, true);
            fprintf(summary, " maxViolY nViolY maxViolDy nViolDy rmse\n");
        }
        fprintf(summary, "%d", run);
        plantPrintParams(plant, summary, false);
        fprintf(summary, " %.6e %d %.6e %d %.6e\n", maxViolY, nViolY, maxViolDy, nViolDy, rmse);
    }

    /* ------------------------------------------------------------------ */
    /*  C/RTL co-simulation check (run 0)                                 */
    /* ------------------------------------------------------------------ */
    /*
     * Vitis reports co-simulation as passed whenever main() returns 0: it
     * does not compare the RTL with the C model by itself. So C simulation
     * saves run 0's applied inputs as the golden reference, and
     * co-simulation (which Vitis builds with __RTL_SIMULATION__ and runs
     * in <component>/<solution>/sim/wrapc*, two levels below csim/build)
     * compares the RTL's against it: any difference makes main() return 1,
     * i.e. a FAILED co-simulation. Run C simulation first. Only run 0 is
     * compared: the per-run reset only reaches the C copies of the
     * controller's state, not the RTL's, so set testbench_settings::nRuns to 1 (testbench_config.h) for
     * co-simulation to avoid simulating runs that cannot match.
     */
    if (run == 0)
    {
        #ifndef __RTL_SIMULATION__
        FILE* g = fopen(TB_OUT_DIR "golden_u.txt", "w");
        if (g)
        {
            for (int k = 0; k < nSim; k++) fprintf(g, "%.17g\n", double(uAppliedLog[k]));
            fclose(g);
        }
        #else
        /* GOLDEN_U_PATH (e.g. -DGOLDEN_U_PATH=\"/abs/path/golden_u.txt\" in
         * the test bench compile flags) overrides the default locations */
        #ifdef GOLDEN_U_PATH
        FILE* g = fopen(GOLDEN_U_PATH, "r");
        #else
        FILE* g = fopen("../../csim/build/" TB_OUT_DIR "golden_u.txt", "r");
        #endif
        if (!g) g = fopen(TB_OUT_DIR "golden_u.txt", "r");
        if (!g)
        {
            printf("CO-SIM CHECK FAILED: golden_u.txt not found - run C simulation first.\n");
            coSimFailed = true;
        }
        else
        {
            int nMismatch = 0, firstMismatch = -1;
            for (int k = 0; k < nSim; k++)
            {
                double ug;
                if (fscanf(g, "%lf", &ug) != 1 || ug != double(uAppliedLog[k]))
                {
                    if (firstMismatch < 0) firstMismatch = k;
                    nMismatch++;
                }
            }
            fclose(g);
            if (nMismatch)
            {
                printf("CO-SIM CHECK FAILED: the RTL's input u(k) differs from C simulation in %d of %d samples (first at k = %d).\n",
                       nMismatch, nSim, firstMismatch);
                coSimFailed = true;
            }
            else
                printf("CO-SIM CHECK PASSED: the RTL's input u(k) matches C simulation in all %d samples.\n", nSim);
        }
        #endif
    }
    } /* runs */

    if (summary)
    {
        fclose(summary);
        printf("\n%d runs: %d with y outside [yMin,yMax], %d with |dy| > deltaY.\n",
               testbench_settings::nRuns, runsViolY, runsViolDy);
    }
    printf("Simulation complete.\n");
    return coSimFailed ? 1 : 0;
}

/* ======================================================================
   generateReference()
   Fills yref[nSim] with the reference signal for the active
   system and reference type.

   @param yref  [out] Reference array, length nSim.
   ====================================================================== */
inline void generateReference(output_type yref[], int nSim)
{
#if   ACTIVE_SYSTEM == SYSTEM_SIMPLE
    for(int i = 0; i < nSim; i++) yref[i] = (output_type)5;
#elif ACTIVE_SYSTEM == SYSTEM_BENCHMARK
    for(int i = 0; i < nSim; i++) yref[i] = (i <  nSim / 2) ? (output_type)-1.2 : (output_type)1.2;
#elif ACTIVE_SYSTEM == SYSTEM_MILANO
    TbRng rng(testbench_settings::testbenchSeed+1);
    for (int k = 0; k < nSim; k++) yref[k] = (output_type)100.0 * (output_type)rng.uniform();
#elif ACTIVE_SYSTEM == SYSTEM_BUCK
    for(int i = 0; i < nSim; i++) yref[i] = (i < 75) ? 3 :
                                            (i < 150) ? 4 :
                                            (i < 225) ? 5 : 7;
#elif ACTIVE_SYSTEM == SYSTEM_BUCK_LOSS
    for(int i = 0; i < nSim; i++) yref[i] = (i < 75) ? 3 :
                                            (i < 150) ? 4 :
                                            (i < 225) ? 5 : 7;
    // for(int i = 0; i < nSim; i++) yref[i] = (sin(2 * M_PI / 3 * i * 1e-2) > 0 ? 10 * sin(2 * M_PI / 3 * i * 1e-2) : -10 * sin(2 * M_PI / 3 * i * 1e-2));
#elif ACTIVE_SYSTEM == SYSTEM_BUCK_ALBERTO
    for(int i = 0; i < nSim; i++) yref[i] = (i < 75) ? 80 :
                                            (i < 150) ? 60 :
                                            (i < 225) ? 40 : 80;
#elif ACTIVE_SYSTEM == SYSTEM_GAIN_DEMO
    /*
     * Safe/low reference for the first third (both certainty-equivalent
     * and scenario MPC behave identically here - no risk near YMAX),
     * then a step up to 4.9 (just under YMAX=5) for the rest of the run
     * - the regime where the nominal model's underestimated gain (4 vs.
     * the true 6) matters. See system_configs.h's SYSTEM_GAIN_DEMO
     * comment for the full derivation and the measured closed-loop
     * numbers this reference profile produces.
     */
    for(int i = 0; i < nSim; i++) yref[i] = (i < 100) ? 1.0 : 4.9;
#elif ACTIVE_SYSTEM == SYSTEM_INVERTED_PENDULUM
    for(int i = 0; i < nSim; i++) yref[i] = 0.78;
#endif  /* ACTIVE_SYSTEM */
}
