/**
 * @file  controller.cpp
 * @brief SCMPC controller for an ARX system - HLS top-level function.
 *
 * SHARED MUTABLE STATE
 * ---------------------
 * The variables below are defined here WITHOUT the "static" keyword, giving
 * them EXTERNAL linkage.  Any other .cpp file that includes setup.h sees
 * the extern declarations and refers to the same physical storage.
 *
 * "static" at file scope would give INTERNAL linkage: every translation
 * unit that included setup.h would get its own private copy, and those
 * copies would silently diverge as soon as one was updated.  That is the
 * wrong behaviour for shared controller state.
 *
 *   thetaCenter[nUnc]          - current zonotope centre c(k)
 *   thetaGens  [nUnc][nGens]   - current generator matrix G(k)
 *   (nUnc = number of uncertain parameters - see setup.h's UNC_MAP)
 *   nGens                      - number of active generator columns
 *   yHistCtrl      [na]        - output history y(k−1), ..., y(k-na)
 *   uHistCtrl      [nb+nd-1]   - input  history u(k−1), ..., u(k-nb-nd+1)
 *   uOptPrev   [mpc::ctrlHrzn]         - last step's MADS solution u*(k−1), ...,
 *                                u*(k−1+NhorU−1), kept ONLY to seed the
 *                                next warm start (see Step 1b/7b below) -
 *                                not part of the ARX regressor, unlike uHistCtrl.
 *
 * ZONOTOPE LIFECYCLE
 * ------------------
 * boundStripZonotopeIntersection() - produces newCenter/newGens with the
 *                             same nGens columns; result is copied back
 *                             into thetaCenter/thetaGens.
 * intervalHull is NOT used - the strip-intersection algorithm used here
 *                             already keeps the generator count constant.
 *
 * ORDERING OF OPERATIONS INSIDE controller()
 * -------------------------------------------
 * The order is critical and must not be changed without careful thought
 * about which data belongs to time k vs k−1.
 *
 *  1. Convert digital inputs -> algorithm types.
 *  1b. Warm-start uOptNorm by shifting uOptPrev (last call's MADS
 *          solution) by one step, repeating its last entry.
 *  2. [PL] Update zonotope using y(k), OLD yHistCtrl, OLD uHistCtrl.
 *          The strip S(k) = {theta : |y(k)−phi(k)^T*theta|<=epsilon} uses the regressor
 *          phi(k) = [y(k−1),..., u(k−1),...] - the OLD histories.
 *  3. [AL] WIP stub.
 *  4. Generate scenarios from the (now updated) thetaCenter / thetaGens.
 *  5. Shift yHistCtrl <- [y(k), y(k−1), ...].
 *  6. Snapshot uHistCtrl into uPast (before it is updated in step 9).
 *  7. Run MADS -> uOpt, warm-started from step 1b.
 *  7b. Save uOpt into uOptPrev, to seed step 1b on the NEXT call.
 *  8. Convert uOpt[0] -> digital, and back to the normalized value sent.
 *  9. Shift uHistCtrl <- [sent u(k), u(k−1), ...].
 */

#include "setup.h"
#include <stdio.h>

/* ======================================================================
   DEFINITION of the shared mutable controller state.
   "extern" declarations for these live in setup.h (included above).
   No "static" - external linkage is required so all translation units
   share the same storage.
   ====================================================================== */
zono_type   thetaCenter[nUnc];
zono_type   thetaGens  [nUnc][nGens];
norm_output_type yHistCtrl[na];
norm_input_type  uHistCtrl[nb + nd - 1];
/*
 * MUST be tied to uHistInit's operating point, not zero: a first
 * MADS call warm-started from a value inconsistent with the assumed
 * equilibrium encoded in yHistInit/uHistInit can return a poor
 * first solution, and - unlike the old flat "uOptNorm[i] = uHistCtrl[0]"
 * warm start, which re-anchored to the REAL applied input every single
 * call - the shifted warm start below carries that solution's quality
 * forward via uOptPrev with no automatic reset to reality in between.
 * A bad cold start can therefore seed a persistent closed-loop problem
 * rather than a one-step transient (confirmed empirically: an earlier
 * all-zero default here caused floating-point simulation to oscillate
 * and never settle for the whole run, not just its first few samples).
 */
norm_input_type  uOptPrev[mpc::ctrlHrzn];

#ifdef DELAY_COMPENSATION
/*
 * Input applied during the current sampling interval, u(k): returned by
 * the PREVIOUS call and applied at instant k (see DELAY_COMPENSATION in
 * setup.h). Initially the same operating point as uHistInit.
 */
norm_input_type  uAppliedCtrl;
#endif

#if CTRL_MODE == CTRL_MODE_PL || CTRL_MODE == CTRL_MODE_AL
/* Steps for which an ADC-clipped output still sits in the PL regressor
 * phi (Step 2): na after a clipped sample, counted down to 0. */
unsigned char clipHold;
#endif
#if (CTRL_MODE == CTRL_MODE_PL || CTRL_MODE == CTRL_MODE_AL) && !defined(__SYNTHESIS__)
/* Test bench only: the last call's strip missed the zonotope, or the update
 * was skipped because of ADC clipping (setup.h). */
bool plStripEmpty = false;
bool plClipSkip = false;
/* Test bench only: the last call's strip |plStripY - plStripPhi'theta| <=
 * plStripEps in physical units, over the uncertain parameters (setup.h). */
double plStripPhi[nUnc] = {};
double plStripY = 0.0;
double plStripEps = 0.0;
#endif

/*
 * Initial values of the five arrays above, derived from the PHYSICAL
 * values in system_configs.h (thetaNominalInit, generatorsInit,
 * yHistInit, uHistInit for previous input samples and warm-start).
 *
 * The zonotope only has rows for the nUnc UNCERTAIN parameters (setup.h's
 * UNC_MAP: parameters whose generatorsInit row is non-zero); row k is
 * full parameter i = UNC_MAP.full[k]. Certain parameters are not part of
 * it at all - they re-enter as known constants in computeArxCoeffs and in
 * the PL strip below.
 *
 * With NRMLZ, the normalized parameter is theta_n[i] = (theta[i] - c0[i])
 * / Dg[i], Dg[i] = sum_j |G[i][j]| (the same Dg as computeStripCoeffs in
 * setup.h), so the initial zonotope {c0 + G*xi : ||xi||inf <= 1} maps to
 *   centre      0                     (c0 - c0 = 0, for every system)
 *   generators  G[i][j] / Dg[i]       (each row scaled by its |row sum|)
 * Dg[i] > 0 for every uncertain row by definition, so this never divides
 * by zero. Every sample maps through the same affine maps as the live
 * signals:  y_n = nrmlz::yNormGain*y + nrmlz::yNormOffset,  u_n = nrmlz::uNormGain*u + nrmlz::uNormOffset.
 * Without NRMLZ, the physical values are copied unchanged.
 *
 * CONSTRUCT: same idea as stripCoeffs in setup.h - an ordinary function
 * evaluated once during static initialization, in double arithmetic.
 * It WRITES the arrays instead of initializing a new object, because a
 * C++ array cannot be initialized from a function's return value, and
 * turning these five into struct members would change every use site
 * and every ARRAY_PARTITION pragma. It is defined after them in this
 * same translation unit, so it runs after their (zero) initialization,
 * and after setup.h's nrmlz::yNormGain/nrmlz::uNormGain/nrmlz::yNormOffset/nrmlz::uNormOffset
 * (same TU, declared earlier) - C++ orders initialization within one
 * translation unit. Vitis HLS has to fold it into the registers' reset
 * values exactly as it already does for every ap_fixed global
 * initializer (ap_fixed has no constexpr constructor, so those are
 * dynamic initialization too) and for stripCoeffs; C/RTL co-simulation
 * is the check that it did - an unfolded initializer would make the RTL
 * start from all-zero state and diverge from C simulation immediately.
 */
static bool initControllerState()
{
    for (int k = 0; k < nUnc; k++)
    {
        const int i = UNC_MAP.full[k];
        #ifdef NRMLZ
        thetaCenter[k] = 0.0;
        for (int j = 0; j < nGens; j++)
            thetaGens[k][j] = generatorsInit[i][j] / DgInit.Dg[i];
        #else
        thetaCenter[k] = thetaNominalInit[i];
        for (int j = 0; j < nGens; j++)
            thetaGens[k][j] = generatorsInit[i][j];
        #endif
    }

    #ifdef NRMLZ
    const double yGain = double(nrmlz::yNormGain), yOff = double(nrmlz::yNormOffset);
    const double uGain = double(nrmlz::uNormGain), uOff = double(nrmlz::uNormOffset);
    #else
    const double yGain = 1.0, yOff = 0.0, uGain = 1.0, uOff = 0.0;
    #endif
    for (int i = 0; i < na; i++)         yHistCtrl[i]    = yGain * yHistInit[i]     + yOff;
    for (int i = 0; i < nb + nd - 1; i++) uHistCtrl[i]    = uGain * uHistInit[i]     + uOff;
    for (int i = 0; i < mpc::ctrlHrzn; i++)      uOptPrev[i] = uGain * uHistInit[0] + uOff;
    #ifdef DELAY_COMPENSATION
    uAppliedCtrl = uGain * uHistInit[0] + uOff;
    #endif
    #if CTRL_MODE == CTRL_MODE_PL || CTRL_MODE == CTRL_MODE_AL
    clipHold = 0;
    #endif
    return true;
}
static const bool controllerStateInitialized = initControllerState();

/* Test-bench support (not called by the synthesized design): put the
 * controller back into its power-on state before a new simulation run. */
void resetControllerState()
{
    initControllerState();
}

/* ======================================================================
   controller()
   ====================================================================== */
digital_input_type controller(const digital_output_type yCurrDig,
                              const digital_output_type yrefDig)
{
	#ifdef PRAGMAS
	#pragma HLS INTERFACE ap_none port=yCurrDig
	#pragma HLS INTERFACE ap_none port=yrefDig
	#pragma HLS INTERFACE ap_ctrl_hs port=return

	/*
	 * thetaCenter/thetaGens/yHistCtrl/uHistCtrl/uOptPrev are FILE-SCOPE globals
	 * (defined above with external linkage) rather than local arrays, so
	 * their memory partitioning must be declared here, inside the
	 * top-level function, where HLS elaborates the design's static
	 * storage. A pragma attached to the point of declaration outside a
	 * function has no effect.
	 *
	 * All five are read/written elementwise by fully-unrolled loops in
	 * computeArxOutput, generateScenarios, matDet/zonotopeVolume,
	 * boundStripZonotopeIntersectionNew (PL/AL mode), and - for uOptPrev -
	 * the warm-start shift/save-back loops below (Step 1b/7b). Complete
	 * partitioning turns each into individual registers instead of a
	 * single-/dual-port BRAM, which is required for those unrolled
	 * accesses to happen in parallel and is affordable here because
	 * nTheta, nGens, na, nb+nd-1 and mpc::ctrlHrzn are all <= 6 for every
	 * ACTIVE_SYSTEM.
	 */
	#pragma HLS ARRAY_PARTITION variable=thetaCenter complete dim=1
	#pragma HLS ARRAY_PARTITION variable=thetaGens   complete dim=0
	#pragma HLS ARRAY_PARTITION variable=yHistCtrl       complete dim=1
	#pragma HLS ARRAY_PARTITION variable=uHistCtrl       complete dim=1
	#pragma HLS ARRAY_PARTITION variable=uOptPrev    complete dim=1
	#endif
    /* ------------------------------------------------------------------ */
    /*  Step 1 - Convert digital inputs to algorithm types                */
    /* ------------------------------------------------------------------ */
    norm_output_type yCurrNorm;
    norm_output_type yrefNorm;
    digital_input_type uOptDig;

    yCurrNorm = dig2ctrlY(yCurrDig);
    yrefNorm = dig2ctrlY(yrefDig);

    #ifdef DEBUG_PRINT
    double center_f[nUnc], gens_f[nUnc][nGens];
    double yCurrDig_f, yrefDig_f;
    double yCurrNorm_f, yrefNorm_f;
    for(int i = 0; i < nUnc; i++) {
        center_f[i] = thetaCenter[i].to_double();
        for(int j = 0; j < nGens; j++) gens_f[i][j] = thetaGens[i][j].to_double();
    }
    yCurrDig_f = yCurrDig.to_double();
    yrefDig_f = yrefDig.to_double();
    yCurrNorm_f = yCurrNorm.to_double();
    yrefNorm_f = yrefNorm.to_double();
    #endif
    
    /* ------------------------------------------------------------------ */
    /*  Step 1b - Warm-start uOptNorm by shifting the previous solution   */
    /* ------------------------------------------------------------------ */
    /*
     * Previously this held uHistCtrl[0] constant across the whole horizon
     * ("freeze current input"), which is a poor guess whenever yref is
     * moving: MADS then spends its limited mads::iter budget fighting its
     * way away from a flat start instead of refining an already-good
     * trajectory, which is one of the reasons nrmlz::deltaYNorm (the output-rate
     * constraint) gets violated on transients - see updateConstraintViolation.cpp.
     *
     * Instead, shift uOptPrev = u*(k-1), ..., u*(k-1+mpc::ctrlHrzn-1) - the full
     * sequence MADS returned on the previous call - by one step: entry i
     * becomes the previous call's entry i+1 (it was one step further into
     * the future, now it is one step closer), and the last entry is
     * repeated (zero-order hold past the end of the previous horizon,
     * the standard choice when no better prediction is available there).
     *
     * Edge case mpc::ctrlHrzn == 1 (nOpt == 1): the shift loop below has trip
     * count mpc::ctrlHrzn-1 == 0, so it never executes (no out-of-bounds access
     * to uOptPrev[i+1]), and the line after it degenerates to
     * uOptNorm[0] = uOptPrev[0], i.e. "reuse last step's only value" -
     * correct and in-bounds.
     */
    norm_input_type uOptNorm[mpc::ctrlHrzn];
    for (int i = 0; i < mpc::ctrlHrzn - 1; i++)
    {
        #ifdef PRAGMAS
        #pragma HLS UNROLL
        #endif
        uOptNorm[i] = uOptPrev[i + 1];
    }
    uOptNorm[mpc::ctrlHrzn - 1] = uOptPrev[mpc::ctrlHrzn - 1]; // repeat last entry

    /* ------------------------------------------------------------------ */
    /*  Step 2 - [PL mode] Zonotope update                                */
    /* ------------------------------------------------------------------ */
    #if CTRL_MODE == CTRL_MODE_PL || CTRL_MODE == CTRL_MODE_AL
    /*
        * Intersect the current zonotope with the strip S(k).
        * The strip uses the OLD yHistCtrl and OLD uHistCtrl - the regressor
        * phi(k) = [y(k−1),..., u(k−1),...] refers to measurements taken
        * BEFORE this time step.
        *
        * newCenter and newGens are temporaries with the same dimensions
        * as thetaCenter and thetaGens.  We cannot pass thetaCenter/
        * thetaGens as both input and output to the same call because
        * the function reads the old values while writing the new ones;
        * aliasing would corrupt the computation.
        * After the call we copy the result back into the globals.
        */
    zono_type newCenter[nUnc];
    zono_type newGens  [nUnc][nGens];
    #ifdef PRAGMAS
    /*
     * Declared here (their point of storage) rather than inside
     * boundStripZonotopeIntersectionNew: that function's own body
     * assigns to newCenter[i] and newGens[i][j] from fully-unrolled
     * loops (both the "changed" and "!changed" branches), so whichever
     * concrete array is bound to those parameters needs to support
     * concurrent, per-element writes. Complete partitioning is cheap
     * here (nUnc*nGens <= 36 elements across every ACTIVE_SYSTEM).
     */
    #pragma HLS ARRAY_PARTITION variable=newCenter complete dim=1
    #pragma HLS ARRAY_PARTITION variable=newGens   complete dim=0
    #endif

    /* In NRMLZ case, the inputs should be:
        * yCurr -> yCurr - nrmlz::yNormOffset - ([yHistCtrl, uHistCtrl] - offsets) * nrmlz::yNormGain * ((i < na) ? 1 : normGainsRatio) * Dg * c0
        * yHistCtrl, uHistCtrl -> ([yHistCtrl, uHistCtrl] - ioOffsets) * nrmlz::yNormGain * (i < na) ? 1 : normGainsRatio * Dg
        * the rest is the same
        In brief, phi should become (phi_norm-q)*my*Dm^-1*Dg
        */
    phi_type phi[nTheta];
    #ifdef PRAGMAS
    /*
     * boundStripZonotopeIntersectionNew reads phi via fully-unrolled
     * loops (the gproj computation), so - same reasoning as
     * newCenter/newGens above - phi is partitioned here, at its point of
     * declaration, rather than only on the callee's parameter.
     */
    #pragma HLS ARRAY_PARTITION variable=phi complete dim=1
    #endif
    strip_center_type stripCenter;
    #ifdef NRMLZ
    /*
     * Strip in the scaled normalized form (setup.h, STRIP_LOG2_SCALE):
     *   x_i = sample_i - offset_i                    (= Dm_i * physical sample)
     *   sc  = 2^s ((yCurrNorm - yNormOffset) - sum_i x_i * myInvDmc0[i])
     *   phi_i = 2^s * x_i * myInvDmDg[i]
     * sc is a small difference of O(1) terms (y(k) - 2y(k-1) + ... for the
     * pendulum), so it is accumulated exactly (strip_acc_type) and rounded
     * once; the multiply by 2^s (nrmlz::stripScale) is a shift.
     */
    strip_sample_type x[nTheta];
    #ifdef PRAGMAS
    #pragma HLS ARRAY_PARTITION variable=x complete dim=1
    #endif
    for(int i = 0; i < na; i++)
    {
        #ifdef PRAGMAS
        /* na<=3 independent elements: cheap to unroll outright, and
         * unrolling (unlike PIPELINE) makes no promise about how many
         * cycles the result takes, so it carries none of the II-Violation
         * risk documented in volumeZonotope.cpp / boundStripZonotope-
         * IntersectionNew - the scheduler is simply left free to place
         * this subtract in as many cycles as the target clock needs. */
        #pragma HLS UNROLL
        #endif
        x[i] = yHistCtrl[i] - nrmlz::yNormOffset;
    }
    for(int i = 0; i < nb; i++)
    {
        #ifdef PRAGMAS
        #pragma HLS UNROLL
        #endif
        x[i+na] = uHistCtrl[i+nd-1] - nrmlz::uNormOffset;
    }

    strip_acc_type scAcc = yCurrNorm - nrmlz::yNormOffset;
    for(int i = 0; i < nTheta; i++)
    {
        #ifdef PRAGMAS
        /*
         * This IS a genuine reduction (scAcc accumulates across i),
         * unlike the elementwise loops above - but nTheta<=6 and the body
         * is a plain multiply+subtract (no division, unlike the matDet/
         * zonotopeVolume/boundStripZonotopeIntersectionNew loops fixed
         * elsewhere in this pass), so unrolling it into a short static
         * dependency chain is safe: there is no PIPELINE/II promise being
         * made here for HLS to fail to keep.
         */
        #pragma HLS UNROLL
        #endif
        scAcc -= x[i] * stripCoeffs.myInvDmc0[i];
    }
    stripCenter = scAcc * nrmlz::stripScale;

    /* Conclude phi computation */
    for(int i = 0; i < nTheta; i++)
    {
        #ifdef PRAGMAS
        #pragma HLS UNROLL
        #endif
        phi[i] = (x[i] * stripCoeffs.myInvDmDg[i]) * nrmlz::stripScale;
    }

    #else /* Unnormalized case */
    /* The strip uses original, unnormalized I/O samples */
    stripCenter = yCurrNorm;
    for(int i = 0; i < na; i++)
    {
        #ifdef PRAGMAS
        #pragma HLS UNROLL
        #endif
        phi[i] = yHistCtrl[i];
    }
    for(int i = 0; i < nb; i++)
    {
        #ifdef PRAGMAS
        #pragma HLS UNROLL
        #endif
        phi[i+na] = uHistCtrl[i+nd-1];
    }

    /*
     * Certain parameters (setup.h's UNC_MAP) are not in the zonotope, so
     * their contribution phi[i]*theta_i is known and moves into the strip
     * centre:  |y - sum_certain phi_i*c0_i - phiUnc^T thetaUnc| <= nrmlz::eps.
     * With NRMLZ this already happened above: the myInvDmc0 loop subtracts
     * every parameter's c0 part, certain ones included, and their
     * myInvDmDg[i] = 0 zeroes their phi entry.
     */
    for(int i = 0; i < nTheta; i++)
    {
        #ifdef PRAGMAS
        #pragma HLS UNROLL
        #endif
        if (UNC_MAP.red[i] < 0)
            stripCenter -= phi[i] * theta_type(thetaNominalInit[i]);
    }

    #endif

    /* Restrict the regressor to the uncertain parameters. */
    phi_type phiUnc[nUnc];
    #ifdef PRAGMAS
    #pragma HLS ARRAY_PARTITION variable=phiUnc complete dim=1
    #endif
    for(int k = 0; k < nUnc; k++)
    {
        #ifdef PRAGMAS
        #pragma HLS UNROLL
        #endif
        phiUnc[k] = phi[UNC_MAP.full[k]];
    }

    /*
     * ADC clipping. A code at 0 or 4095 says only that y(k) is at or beyond
     * the edge of the ADC range: |y(k) - yhat(k)| <= q_y/2 fails, and no
     * finite eps covers the strip (setup.h, EPS_UNNORM). The clipped sample
     * also enters phi for the next na steps (phi(k) = [y(k-1) .. y(k-na),
     * ...]). So the update is skipped while y(k) or any output in phi(k) is
     * clipped: clipHold = na after a clipped y(k), minus 1 per step.
     * Inputs need no test: uHistCtrl holds the sent, already saturated, u.
     */
    #ifdef CONVERSIONS_MODE
    const bool yClipped = (yCurrDig == dig::codeMin) || (yCurrDig == dig::codeMax);
    #else
    const bool yClipped = false;   /* no ADC model: no clipping */
    #endif
    const bool clipSkip = yClipped || (clipHold != 0);
    clipHold = yClipped ? (unsigned char)na
             : (clipHold != 0) ? (unsigned char)(clipHold - 1) : (unsigned char)0;

    /* Computed every call (fixed latency); applied only when not clipped. */
    const bool stripEmpty = boundStripZonotopeIntersectionNew(stripCenter, phiUnc, nrmlz::eps,
                                    thetaCenter, thetaGens,
                                    newCenter, newGens);
    #ifndef __SYNTHESIS__
    plStripEmpty = stripEmpty && !clipSkip;   /* test bench only: logged per step */
    plClipSkip = clipSkip;
    /*
     * The strip in physical units, for the plots. The update works on
     * |sc - p'theta_n| <= e_n with theta_n,i = (theta_i - c0_i)/Dg_i under
     * NRMLZ (c0 = thetaNominalInit, Dg = DgInit.Dg) and theta_n = theta
     * without it (c0 = 0, Dg = 1); sc, p, e are scaled by yNormGain
     * (identity without NRMLZ). Substituting theta_n:
     *   sc - p'theta_n = (sc + sum_i p_i c0_i/Dg_i) - sum_i (p_i/Dg_i) theta_i
     * so, dividing by yNormGain and by the strip scale 2^s (setup.h):
     *   a_i = p_i/(Dg_i yNormGain 2^s)                  (= the regressor entry)
     *   b   = (sc + sum_i p_i c0_i/Dg_i)/(yNormGain 2^s) (= y(k) minus the known
     *                                                      terms of certain params)
     *   eps = e_n/(yNormGain 2^s)                        (= EPS_UNNORM, rounded)
     */
    {
        const double g = nrmlz::yNormGain * pow2(STRIP_LOG2_SCALE);
        double b = double(stripCenter);
        for (int i = 0; i < nUnc; i++)
        {
            #ifdef NRMLZ
            const double dg = DgInit.Dg[UNC_MAP.full[i]];
            const double c0 = thetaNominalInit[UNC_MAP.full[i]];
            #else
            const double dg = 1.0, c0 = 0.0;
            #endif
            plStripPhi[i] = double(phiUnc[i]) / (dg * g);                  /* a_i */
            b += double(phiUnc[i]) * c0 / dg;
        }
        plStripY = b / g;                                                 /* b */
        plStripEps = double(nrmlz::eps) / g;                              /* eps */
    }
    #else
    (void)stripEmpty;            /* no port: the hardware only skips the update */
    #endif

    /* Copy result back into the shared global zonotope state. */
    if (!clipSkip)
    {
        for (int i = 0; i < nUnc; i++) {
            #ifdef PRAGMAS
            #pragma HLS UNROLL
            #endif
            thetaCenter[i] = newCenter[i];
            for (int j = 0; j < nGens; j++)
            {
                #ifdef PRAGMAS
                #pragma HLS UNROLL
                #endif
                thetaGens[i][j] = newGens[i][j];
            }
        }
    }

    #ifdef DEBUG_PRINT
    for(int i = 0; i < nUnc; i++) {
        center_f[i] = thetaCenter[i].to_double();
        for(int j = 0; j < nGens; j++) gens_f[i][j] = thetaGens[i][j].to_double();
    }
    printf("\n--- PL: updated zonotope ---\n");
    printf("thetaCenter: ");
    for (int i = 0; i < nUnc; i++) printf("%f ", (double)thetaCenter[i]);
    printf("\nthetaGens:\n");
    for (int i = 0; i < nUnc; i++) {
        for (int j = 0; j < nGens; j++)
            printf("%8.6f ", (double)thetaGens[i][j]);
        printf("\n");
    }
    #endif
    #endif  /* CTRL_MODE == CTRL_MODE_PL */

    /* ------------------------------------------------------------------ */
    /*  Step 3 - [AL mode] Active learning stub (WIP)                     */
    /* ------------------------------------------------------------------ */
    #if CTRL_MODE == CTRL_MODE_AL
    {
        /* TODO: dual-control probing perturbation on uOpt. */
    }
    #endif

    /* ------------------------------------------------------------------ */
    /*  Step 4 - Generate uncertainty scenarios                            */
    /* ------------------------------------------------------------------ */
    /*
     * generateScenarios reads thetaCenter and thetaGens via the extern
     * globals, but we pass them as explicit arguments to keep the data
     * flow visible to the HLS scheduler.  The values are the most recent
     * ones: updated by step 2 in PL mode, or fixed at init in SCMPC mode.
     */
    /* The zonotope state is zono_type (types.h); the scenario datapath
     * works in theta_type: round it once here (identity in float). */
    theta_type centerT[nUnc];
    theta_type gensT[nUnc][nGens];
    #ifdef PRAGMAS
    /* Read through fully unrolled loops (generateScenarios,
     * computeArxCoeffs), like thetaCenter/thetaGens: registers. */
    #pragma HLS ARRAY_PARTITION variable=centerT complete dim=1
    #pragma HLS ARRAY_PARTITION variable=gensT   complete dim=0
    #endif
    for (int i = 0; i < nUnc; i++)
    {
        #ifdef PRAGMAS
        #pragma HLS UNROLL
        #endif
        centerT[i] = thetaCenter[i];
        for (int j = 0; j < nGens; j++)
        {
            #ifdef PRAGMAS
            #pragma HLS UNROLL
            #endif
            gensT[i][j] = thetaGens[i][j];
        }
    }

    theta_type thetaScenarios[scen::nScen][nUnc];
    #ifdef PRAGMAS
    /*
     * Declared here (its point of storage), not inside generateScenarios
     * or computeArxOutput. costFunctionArx's mpc::predHrzn loop is pipelined below
     * with its inner scen::nScen loop unrolled (see costFunctionArx.cpp), so at
     * every pipeline stage all scen::nScen rows of thetaScenarios are read in
     * the same cycle: complete partitioning in both dimensions is what
     * makes that possible without BRAM port contention.
     */
    #pragma HLS ARRAY_PARTITION variable=thetaScenarios complete dim=0
    #endif
    #if defined(USE_SCENS_COST) || defined(USE_SCENS_CONSTR)
    generateScenarios(thetaScenarios, centerT, gensT);
    #endif

    /* ------------------------------------------------------------------ */
    /*  Step 4b - Effective ARX coefficients for every predictor          */
    /* ------------------------------------------------------------------ */
    /*
     * The scenarios and the centre stay fixed for this whole call, so the
     * normalization is folded into their coefficients once here, instead
     * of inside each of the 43 costFunctionArx calls' predictions (see
     * computeArxCoeffs). Row scen::nScen is the nominal (thetaCenter) predictor.
     */
    arx_coeff_type arxCoeff [scen::nScen+1][nTheta];
    arx_coeff_type arxOffset[scen::nScen+1];
    #ifdef PRAGMAS
    /* Same reason as thetaScenarios above: every row is read in the same
     * cycle by costFunctionArx's unrolled scenario/prediction logic. */
    #pragma HLS ARRAY_PARTITION variable=arxCoeff  complete dim=0
    #pragma HLS ARRAY_PARTITION variable=arxOffset complete dim=1
    #endif
    computeArxCoeffs(thetaScenarios, centerT, arxCoeff, arxOffset);

    /* ------------------------------------------------------------------ */
    /*  Step 5 - Update output history: push y(k) into yHistCtrl             */
    /* ------------------------------------------------------------------ */
    for (int i = na - 1; i > 0; i--)
        yHistCtrl[i] = yHistCtrl[i - 1];
    yHistCtrl[0] = yCurrNorm;   /* yHistCtrl = [y(k), y(k−1), ..., y(k−na+1)] */

    /* ------------------------------------------------------------------ */
    /*  Step 6 - Snapshot input history for MADS                          */
    /* ------------------------------------------------------------------ */
    /*
     * uPast = [u(k-1), ..., u(k−nb−nd+1)] - needed by costFunctionArx to
     * roll out predictions for y(k+1), ..., y(k+N) alongside uOpt.
     * Must be taken BEFORE uHistCtrl is updated with uOpt[0] in step 9.
     */
    /* With DELAY_COMPENSATION, u(k) = uAppliedCtrl is known too and comes first:
     * uPast = [u(k), u(k-1), ...] (nUKnown values, setup.h). */
    norm_input_type uPast[nUKnown];
    #ifdef DELAY_COMPENSATION
    uPast[0] = uAppliedCtrl;
    for (int i = 0; i < nb + nd - 2; i++)
        uPast[i + 1] = uHistCtrl[i];
    #else
    for (int i = 0; i < nb + nd - 2; i++)
        uPast[i] = uHistCtrl[i];
    #endif

    /* ------------------------------------------------------------------ */
    /*  Step 7 - Run MADS optimisation                                    */
    /* ------------------------------------------------------------------ */
    MADSARX(uOptNorm, uPast, yHistCtrl, yrefNorm, arxCoeff, arxOffset);

    /* ------------------------------------------------------------------ */
    /*  Step 7b - Save this solution as next call's warm-start seed       */
    /* ------------------------------------------------------------------ */
    for (int i = 0; i < mpc::ctrlHrzn; i++)
    {
        #ifdef PRAGMAS
        #pragma HLS UNROLL
        #endif
        uOptPrev[i] = uOptNorm[i];
    }

    /* ------------------------------------------------------------------ */
    /*  Step 8 - Convert uOpt[0] to the DAC code                           */
    /* ------------------------------------------------------------------ */
    uOptDig = ctrlU2dig(uOptNorm[0]);
    /* The input the plant receives: the code's value, normalized (rounded
     * and saturated). The history stores it instead of uOptNorm[0], so the
     * PL regressor phi holds exactly the plant's input (setup.h, EPS_UNNORM). */
    const norm_input_type uSent = dig2ctrlU(uOptDig);

    /* ------------------------------------------------------------------ */
    /*  Step 9 - Update input history: push the sent input into uHistCtrl  */
    /* ------------------------------------------------------------------ */
    for (int i = nb + nd - 2; i > 0; i--)
        uHistCtrl[i] = uHistCtrl[i - 1];
    #ifdef DELAY_COMPENSATION
    /* u(k), applied during this interval, becomes the most recent past
     * input; this call's result u(k+1) is applied at the next instant and
     * is the next call's known input. */
    uHistCtrl[0] = uAppliedCtrl;
    uAppliedCtrl = uSent;
    #else
    uHistCtrl[0] = uSent;   /* receding horizon: only u(k) is applied */
    #endif
    
    #ifdef DEBUG_PRINT
    double yHistCtrl_f[na], uHistCtrl_f[nb+nd-1];
    double uOptDig_f = uOptDig.to_double();
    double uOptNorm_f[mpc::ctrlHrzn];
    for(int i = 0; i < mpc::ctrlHrzn; i++) uOptNorm_f[i] = uOptNorm[i].to_double();
    for(int i = 0; i < na; i++) yHistCtrl_f[i] = yHistCtrl[i].to_double();
    for(int i = 0; i < nb+nd-1; i++) uHistCtrl_f[i] = uHistCtrl[i].to_double();
    #endif

    return uOptDig;
}
