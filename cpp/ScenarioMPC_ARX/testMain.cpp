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
 * directory itself, i.e. Vitis' csim/build folder, where plotSim.m with
 * isVitisSim and the co-simulation check below look for them (TB_OUT_DIR).
 * testbench_settings::nRuns == 1: "output.txt", one row per step (format unchanged; the
 *              columns depend on the compilation mode) - plotSim.m.
 * testbench_settings::nRuns  > 1: "runs_<sys>_<ctrl>_<plant>_<run>.txt", same format, one per run,
 *              plus "runs_<sys>_<ctrl>_<plant>_summary.txt", one row per run with
 *              the true plant parameters and constraint-violation metrics -
 *              plotSim.m. <sys> is ACTIVE_SYS_TAG (system_configs.h);
 *              <ctrl> is scen / scencost / scenconstr / noscen (from
 *              USE_SCENS_COST/USE_SCENS_CONSTR), plus the timing case and
 *              the control mode (see fileTag below); <plant> is PLANT_TAG
 *              (plant.h). So builds of different systems, with and without
 *              scenarios, write side by side, never over each other.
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
#include <cstring>
#include <cmath>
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

inline void generateReference(double yref[], int nSim);
static double zonotopeVolumeTb(const double G[nUnc][nGens]);
static double matDetTb(const double M[nUnc][nUnc]);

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

    /* File tag: ACTIVE_SYS_TAG, then TB_CTRL_TAG plus the timing case - ""
     * (ideal), "_latNN" (no compensation, latency NN% of the period) or "_dc"
     * (compensation) - so that the three cases' files sit side by side, then
     * the control mode. PLANT_TAG is appended with the file names. */
    char fileTag[48];
    snprintf(fileTag, sizeof fileTag, "%s", ACTIVE_SYS_TAG);

    #ifdef DELAY_COMPENSATION
    snprintf(fileTag + strlen(fileTag), sizeof fileTag - strlen(fileTag), "_%s_dc", TB_CTRL_TAG);
    #else
    if (testbench_settings::computeDelayFraction == 0.0)
        snprintf(fileTag + strlen(fileTag), sizeof fileTag - strlen(fileTag), "_%s", TB_CTRL_TAG);
    else
        snprintf(fileTag + strlen(fileTag), sizeof fileTag - strlen(fileTag), "_%s_lat%d", TB_CTRL_TAG, int(testbench_settings::computeDelayFraction * 100.0 + 0.5));
    #endif

    /* CTRL_MODE tag */
    #if CTRL_MODE == CTRL_MODE_SCMPC
        snprintf(fileTag + strlen(fileTag), sizeof fileTag - strlen(fileTag), "_scmpc");
    #elif CTRL_MODE == CTRL_MODE_PL
        snprintf(fileTag + strlen(fileTag), sizeof fileTag - strlen(fileTag), "_pl");
    #elif CTRL_MODE == CTRL_MODE_AL
        snprintf(fileTag + strlen(fileTag), sizeof fileTag - strlen(fileTag), "_al");
    #else 
    #error "Unrecognized control mode."
    #endif

    printf("\n\n");

    /* Number of simulations steps, directly from testbench_config.h */
    constexpr int nSim = testbench_settings::nSim;

    /* Arrays to log one run's trajectory (reused by every run). */
    double yMeasLog[nSim];
    double uAppliedLog[nSim];
    double yref[nSim]; // output follows this
    double yTrue;  // noise-free current output sample
    double yMeas;  // noisy current output sample
    double noise[nSim];
    #ifdef CONVERSIONS_MODE
    int yMeasDigLog[nSim];
    int uAppliedDigLog[nSim];
    #endif
    #if CTRL_MODE == CTRL_MODE_PL || CTRL_MODE == CTRL_MODE_AL
    double volumes[nSim];
    double thetaCenterLog[nUnc][nSim];
    double thetaGensLog[nUnc][nGens][nSim];
    int stripEmptyLog[nSim];   /* 1: the strip of step k missed the zonotope, update skipped */
    int clipSkipLog[nSim];     /* 1: update of step k skipped, ADC-clipped output in y(k) or phi(k) */
    /* strip of step k, physical: |stripYLog - stripPhiLog'theta| <= stripEpsLog
     * over the uncertain parameters; row k's zonotope is Z_k (before this
     * strip), row k+1's is the result of the update */
    double stripPhiLog[nUnc][nSim];
    double stripYLog[nSim];
    double stripEpsLog[nSim];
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
        snprintf(fileName, sizeof fileName, TB_OUT_DIR "runs_%s_%s_summary.txt", fileTag, PLANT_TAG);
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
    double uApplied = uHistInit[0];
    #if defined(CONVERSIONS_MODE) && defined(DELAY_COMPENSATION)
    digital_input_type uAppliedDig = std::nearbyint(dig::uADCGain * uApplied + dig::uBias);
    #endif

    /* Measurement noise, uniform in [-SIGMA_UNNORM, SIGMA_UNNORM] */
    for (int i = 0; i < nSim; i++) noise[i] = rng.uniform() * SIGMA_UNNORM;

    /* ------------------------------------------------------------------ */
    /*  Closed-loop simulation                                            */
    /* ------------------------------------------------------------------ */
    for (int k = 0; k < nSim; k++)
    {
        // Current zonotope volume computation
        /* sum of |det| over nUnc-column subsets: = |det(thetaGens)| when
         * the generator matrix is square, and still defined when it is not */
        #if CTRL_MODE == CTRL_MODE_PL || CTRL_MODE == CTRL_MODE_AL
        double doubleGens[nUnc][nGens];
        for (int i = 0; i < nUnc; i++) for(int j = 0; j < nGens; j++) doubleGens[i][j] = double(thetaGens[i][j]);
        volumes[k] = zonotopeVolumeTb(doubleGens);
        /* Log only uncertain parameters' zonotope */
        for(int i = 0; i < nUnc; i++)
        {
            #ifdef NRMLZ
            int r = UNC_MAP.full[i];
            /* Log physical zonotope - in NRMLZ denormalize controller's */
            thetaCenterLog[i][k] = DgInit.Dg[r] * double(thetaCenter[i]) + thetaNominalInit[r];
            for(int j = 0; j < nGens; j++) thetaGensLog[i][j][k] = DgInit.Dg[r] * double(thetaGens[i][j]);
            #else
            /* Log physical zonotope - stored in controller as is */
            thetaCenterLog[i][k] = double(thetaCenter[i]);
            for(int j = 0; j < nGens; j++) thetaGensLog[i][j][k] = double(thetaGens[i][j]);
            #endif
        }
        #endif

        /* --- True plant output y(k), plus measurement noise ----------- */
        yTrue = plantNextOutput(plant);
        yMeas = yTrue + noise[k];
        yMeasLog[k] = yMeas;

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
        #if CTRL_MODE == CTRL_MODE_PL || CTRL_MODE == CTRL_MODE_AL
        stripEmptyLog[k] = plStripEmpty ? 1 : 0;
        clipSkipLog[k] = plClipSkip ? 1 : 0;
        for (int i = 0; i < nUnc; i++) stripPhiLog[i][k] = plStripPhi[i];
        stripYLog[k] = plStripY;
        stripEpsLog[k] = plStripEps;
        #endif

        /* Receding-horizon: only the first input of the solution is applied. */
        #ifdef CONVERSIONS_MODE
        const double uCtrl = DAConvertU(uCtrlDig);
        #else
        const double uCtrl = uCtrlDig;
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
        plantPush(plant, yMeasLog[k], uApplied, uApplied, 0.0);
        uApplied = uCtrl;
        #else
        uAppliedLog[k] = uCtrl;
        #ifdef CONVERSIONS_MODE
        uAppliedDigLog[k] = uCtrlDig;
        #endif
        plantPush(plant, yMeasLog[k], uApplied, uCtrl, testbench_settings::computeDelayFraction);
        uApplied = uCtrl;
        #endif
    }

    /* ------------------------------------------------------------------ */
    /*  Write this run's trajectory to file                               */
    /* ------------------------------------------------------------------ */
    if (testbench_settings::nRuns == 1)
        snprintf(fileName, sizeof fileName, TB_OUT_DIR "output.txt");
    else
        snprintf(fileName, sizeof fileName, TB_OUT_DIR "runs_%s_%s_%03d.txt", fileTag, PLANT_TAG, run);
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
    fprintf(fp, " vol thetaCenter thetaGens thetaTrue stripEmpty clipSkip stripPhi stripY stripEps");
    #endif
    fprintf(fp, " Ts\n");

    for (int k = 0; k < nSim; k++)
    {

        fprintf(fp, "%f %f %f %f %f %f %f %f",
                uAppliedLog[k], yMeasLog[k],
                yref[k],
                UMIN, UMAX, YMIN, YMAX,
                DELTAY);
                
        #ifdef CONVERSIONS_MODE
        fprintf(fp, " %d %d", uAppliedDigLog[k], yMeasDigLog[k]);
        #endif

        /* Print (physical) nominal theta and generators over time */
        #if CTRL_MODE == CTRL_MODE_PL || CTRL_MODE == CTRL_MODE_AL
        /* Log volumes over time */
        fprintf(fp, " %e [", volumes[k]/volumes[0]);

        /* Log system's model nominal theta over time */
        for(int i = 0; i < nUnc; i++) {
            fprintf(fp, "%.9g", thetaCenterLog[i][k]); if(i != nUnc-1) fprintf(fp, ";");
        }
        fprintf(fp, "] [");
        
        /* Log system's model generators over time */
        for(int i = 0; i < nUnc; i++)
        {
            for(int j = 0; j < nGens; j++) 
            {
                fprintf(fp, "%.9g", thetaGensLog[i][j][k]);
                if (j != nGens-1) fprintf(fp, ",");
            }
            if(i != nUnc-1) fprintf(fp, ";");
        }
        fprintf(fp, "] [");

        /* Log true theta over time */
        for(int i = 0; i < nUnc; i++) {
            int r = UNC_MAP.full[i];
            fprintf(fp, "%.9g", plant.theta[r]); if(i != nUnc-1) fprintf(fp, ";");
        }
        fprintf(fp, "]");
        fprintf(fp, " %d %d [", stripEmptyLog[k], clipSkipLog[k]);

        /* Log the strip of step k (physical) */
        for(int i = 0; i < nUnc; i++) {
            fprintf(fp, "%.9g", stripPhiLog[i][k]); if(i != nUnc-1) fprintf(fp, ";");
        }
        fprintf(fp, "] %.9g %.9g", stripYLog[k], stripEpsLog[k]);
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
    #if CTRL_MODE == CTRL_MODE_PL || CTRL_MODE == CTRL_MODE_AL
    {
        int nEmpty = 0;
        for (int k = 0; k < nSim; k++) nEmpty += stripEmptyLog[k];
        if (nEmpty > 0)
            printf("    PL: the strip missed the zonotope at %d steps (updates skipped): theta* outside Z0 or eps too small\n", nEmpty);
        int nClip = 0;
        for (int k = 0; k < nSim; k++) nClip += clipSkipLog[k];
        if (nClip > 0)
            printf("    PL: update skipped at %d steps for ADC clipping (code 0 or 4095 in y(k) or phi(k))\n", nClip);
    }
    #endif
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
            for (int k = 0; k < nSim; k++) fprintf(g, "%.17g\n", uAppliedLog[k]);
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
                if (fscanf(g, "%lf", &ug) != 1 || ug != uAppliedLog[k])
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
inline void generateReference(double yref[], int nSim)
{
#if   ACTIVE_SYSTEM == SYSTEM_SIMPLE
    for(int i = 0; i < nSim; i++) yref[i] = 5;
#elif ACTIVE_SYSTEM == SYSTEM_BENCHMARK
    for(int i = 0; i < nSim; i++) yref[i] = (i <  nSim / 2) ? -1.2 : 1.2;
#elif ACTIVE_SYSTEM == SYSTEM_MILANO
    TbRng rng(testbench_settings::testbenchSeed+1);
    for (int k = 0; k < nSim; k++) yref[k] = 100.0 * rng.uniform();
#elif ACTIVE_SYSTEM == SYSTEM_BUCK
    for(int i = 0; i < nSim; i++) yref[i] = (i < nSim / 4) ? 3 :
                                            (i < nSim / 2) ? 4 :
                                            (i < 3 * nSim / 4) ? 5 : 7;
#elif ACTIVE_SYSTEM == SYSTEM_BUCK_LOSS
    for(int i = 0; i < nSim; i++) yref[i] = (i < nSim / 4) ? 3 :
                                            (i < nSim / 2) ? 4 :
                                            (i < 3 * nSim / 4) ? 5 : 7;
    // for(int i = 0; i < nSim; i++) yref[i] = (sin(2 * M_PI / 3 * i * 1e-2) > 0 ? 10 * sin(2 * M_PI / 3 * i * 1e-2) : -10 * sin(2 * M_PI / 3 * i * 1e-2));
#elif ACTIVE_SYSTEM == SYSTEM_BUCK_ALBERTO
    for(int i = 0; i < nSim; i++) yref[i] = (i < nSim / 4) ? 80 :
                                            (i < nSim / 2) ? 60 :
                                            (i < 3 * nSim / 4) ? 40 : 80;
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
    for(int i = 0; i < nSim; i++) yref[i] = (i < nSim/2) ? 1.0 : 4.9;
#elif ACTIVE_SYSTEM == SYSTEM_INVERTED_PENDULUM
    // for(int i = 0; i < nSim; i++) yref[i] = 0.78;
    for(int i = 0; i < nSim; i++) yref[i] = (i < nSim / 8) ? -0.4 :
        (i < nSim / 4) ? 0 :
        (i < 3 * nSim / 8) ? 0.4 :
        (i < nSim / 2) ? 0.8 :
        (i < 5 * nSim / 8) ? 0.4 :
        (i < 3 * nSim / 4) ? 0.0 :
        (i < 7 * nSim / 8) ? -0.4 :
        -0.8;
#endif  /* ACTIVE_SYSTEM */
}

/** Testbench only functions, compute volumes that will be logged 
 * Same implementation as the controller's functions.
*/
static double zonotopeVolumeTb(const double G[nUnc][nGens])
{
    double vol = 0;

    /*
     * Iterate over all 2^nGens = 64 bitmasks.
     * A bitmask represents a subset of column indices: bit j is set iff
     * column j is included.  We select only masks with exactly nUnc set
     * bits, all within [0, nGens).
     *
     * popcount and the "valid" check are computed without break/continue.
     */
    for (int mask = 0; mask < (1 << nGens); mask++)
    {
        /* Count set bits */
        int nbits = 0;

        for (int j = 0; j < nGens; j++)
        {
            if (mask & (1 << j)) nbits++;
        }

        /*
         * Only process valid masks (exactly nUnc bits, all in range).
         */
        if (nbits == nUnc)
        {
            /* Extract the nUnc * nUnc submatrix corresponding to mask. */
            double sub[nUnc][nUnc];

            /* Fill active columns in the order they appear in the mask. */
            int col = 0;
            for (int j = 0; j < nGens; j++)
            {
                if (mask & (1 << j))
                {
                    for (int i = 0; i < nUnc; i++)
                        sub[i][col] = G[i][j];
                    col++;
                }
            }
            double d = matDetTb(sub);
            vol += (d < 0) ? -d : d;
        }
    }

    /* The multiplication by 2^nUnc is not included here
        and can be performed by the function caller. */
    return vol;
}

static double matDetTb(const double M[nUnc][nUnc])
{
    /* Working copy */
    double A[nUnc][nUnc];

    for (int i = 0; i < nUnc; i++)
    {
        for (int j = 0; j < nUnc; j++)
        {
            A[i][j] = M[i][j];
        }
    }

    double sign = 1;
    bool singular = false;

    /* ------------------------------------------------------------------ */
    /*  Elimination steps k = 0 ... nUnc - 1                              */
    /* ------------------------------------------------------------------ */
    for (int k = 0; k < nUnc; k++)
    {
        /* --- Partial pivoting: find row with largest |A[i][k]|, i >= k -- */
        int      pivotRow = k;
        double pivotAbs = (A[k][k] < 0) ? (-A[k][k]) : A[k][k];

        for (int i = k + 1; i < nUnc; i++)
        {
            double absVal = (A[i][k] < 0) ? (-A[i][k]) : A[i][k];
            if (absVal > pivotAbs)
            {
                pivotAbs = absVal;
                pivotRow = i;
            }
        }

        /* --- Row swap -------------------------------------------------- */
        if (pivotRow != k)
        {
            for (int j = 0; j < nUnc; j++)
            {
                double tmp  = A[k][j];
                A[k][j]       = A[pivotRow][j];
                A[pivotRow][j] = tmp;
            }
            sign = -sign;
        }

        /* --- Check for singularity ------------------------------------- */
        if (A[k][k] == 0)
            singular = true;

        /* --- Eliminate rows below pivot -------------------------------- */
        // Alternative
        // elim_type partialFactor = 1 / A[k][k];
        for (int i = k + 1; i < nUnc; i++)
        {
            double factor = singular ? (0) : (A[i][k] / A[k][k]);

            // Alternative
            // theta_type factor = partialFactor * A[i][k];
            A[i][k] = 0;

            for (int j = k + 1; j < nUnc; j++)
            {
                A[i][j] -= factor * A[k][j];
            }
        }
    }
    double det = singular ? (0) : (sign);

    for (int i = 0; i < nUnc; i++) det *= A[i][i];
    return det;
}
