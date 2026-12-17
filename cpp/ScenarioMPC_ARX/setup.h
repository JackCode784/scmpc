/**
 * @file  setup.h
 * @brief Single-knob experiment configuration for SCMPC on ARX systems.
 *
 * HOW TO CONFIGURE AN EXPERIMENT
 * --------------------------------
 * 1. Set ACTIVE_SYSTEM to the desired plant         (one #define below).
 * 2. Set CTRL_MODE to the desired algorithm mode  (one #define below).
 * 3. Comment / uncomment FIXED for HW vs SW target  (one #define below).
 * Everything else (dimensions, bounds, ADC/DAC gains, prototypes) is
 * derived automatically.
 *
 * FILE RELATIONSHIPS
 * ------------------
 *   types.h         - data-type aliases (included first)
 *   system_configs.h- system definitions
 *   setup.h         - this file; algorithm-level constants and prototypes
 *
 * VITIS HLS 2026.1 COMPATIBILITY NOTES
 * --------------------------------------
 * * "constexpr int" is fully supported (C++14 mode).  Used for all
 *   integer algorithm parameters (mpc::predHrzn, mpc::ctrlHrzn, na, nb, nTheta, nd, nOpt, etc.).
 * * "static const <type>" is used for fixed-point constants because
 *   ap_fixed<> does not have a constexpr constructor.
 * * static_assert is used for invariant checks; it produces a clean
 *   compile error and has zero RTL impact.
 * * All mutable global state (zonotope centre/generators, output/input
 *   history) is DEFINED in controller.cpp (external linkage - no "static"
 *   keyword) and DECLARED here as "extern".  Any .cpp file that includes
 *   setup.h therefore refers to the same, single, physical storage as
 *   controller.cpp.  This is the standard C/C++ idiom for shared mutable
 *   globals: one definition, one or more extern declarations.
 *   Using "static" in controller.cpp would give each translation unit its
 *   own private copy - the opposite of what is required here.
 */

#pragma once

/* ======================================================================
   HLS pragma helper - macro-argument pragmas
   ======================================================================
   #if/#elif/#define are handled by the ORDINARY C preprocessor, which
   unconditionally macro-expands every identifier in them - this is why
   e.g. `#if PRAGMA_PROFILE == PRAGMA_PROFILE_LATENCY` below works exactly
   as expected. `#pragma HLS ...` lines are different: Vitis HLS 2021.1
   reads their argument text with its OWN, separate pragma-argument
   parser, which does NOT perform the same macro substitution for at
   least numeric fields like ARRAY_PARTITION's `factor=` or UNROLL's
   `factor=` - it expects a literal integer or a real C++ identifier
   there, not a preprocessor macro, and fails with something like
   "use of undeclared identifier <MACRO_NAME>" if given one directly.
   (Confirmed the hard way: `#pragma HLS UNROLL factor=SOME_MACRO` failed
   this way in costFunctionArx.cpp, one line after an #elif that checked
   the very same macro and worked fine - two different parsers.)

   HLS_PRAGMA(...) below is the standard, portable fix, not a Vitis-
   specific workaround: it uses the C99/C++11 _Pragma() OPERATOR (as
   opposed to the #pragma DIRECTIVE) together with the classic two-level
   stringize trick (STR/XSTR). Because the argument to HLS_PRAGMA_XSTR
   is used through an intermediate macro rather than stringized directly,
   the ordinary preprocessor fully macro-expands it BEFORE stringizing,
   so Vitis's pragma-argument parser only ever sees the already-resolved
   literal text (e.g. "HLS UNROLL factor=2"), never the macro name.
   Usage:  HLS_PRAGMA(HLS UNROLL factor=SOME_INT_MACRO)
   in place of:  #pragma HLS UNROLL factor=SOME_INT_MACRO   (broken)
   Only needed when a pragma argument is itself a #define'd macro; a
   pragma written entirely with literal tokens (as almost all of them are
   in this codebase) needs no help and should stay a plain #pragma line.
   ====================================================================== */
#define HLS_PRAGMA_XSTR(x) #x
#define HLS_PRAGMA_STR(x)  HLS_PRAGMA_XSTR(x)
#define HLS_PRAGMA(x)      _Pragma(HLS_PRAGMA_STR(x))

/* ======================================================================
   TARGET SELECTION - edit only these three lines between experiments
   ====================================================================== */

/** Hardware synthesis target.  Comment out for PC simulation. */
//   #define FIXED            /* fixed point representation */
#define CONVERSIONS_MODE /* ADC/DAC conversions */
#define NRMLZ               /* normalization */
#define USE_SCENS_COST      /* Enable scenarios cost contribution */
#define USE_SCENS_CONSTR    /* Enable scenarios constraints contribution */
// #define DELAY_COMPENSATION  /* computational delay compensation (see below) */
// #define PRNG_STDLIB         /* use rand() as prng */

/** Active plant - choose one of:
 * SYSTEM_SIMPLE,
 * SYSTEM_BENCHMARK,
 * SYSTEM_MILANO,
 * SYSTEM_BUCK,
 * SYSTEM_BUCK_LOSS,
 * SYSTEM_BUCK_ALBERTO,
 * SYSTEM_GAIN_DEMO  - "is scenario MPC worth it" demo; also comment out
 *                     NRMLZ and CONVERSIONS_MODE for this one specifically
 *                     (see system_configs.h's SYSTEM_GAIN_DEMO comment) */
#define ACTIVE_SYSTEM   SYSTEM_INVERTED_PENDULUM

/**
 * Controller algorithm mode - choose one of:
 *   CTRL_MODE_SCMPC  : scenario-based robust MPC only (no online learning)
 *   CTRL_MODE_PL     : passive learning  - update uncertainty set from data
 *   CTRL_MODE_AL     : active learning   - actively minimizes uncertainty set size
 */
#define CTRL_MODE_SCMPC  0
#define CTRL_MODE_PL     1
#define CTRL_MODE_AL     2
#define CTRL_MODE        CTRL_MODE_PL

/**
 * HLS pragma profile (Vitis HLS 2026.1, xc7z020-clg484-1, 10 ns clock).
 *
 * Where the time goes. controller() runs MADS: 1 + mads::iter*2*nOpt cost
 * evaluations (61 for the pendulum: mpc::predHrzn 15, mpc::ctrlHrzn 3, scen::nScen 16,
 * mads::iter 10). Each evaluation (costFunctionArx) runs mpc::predHrzn prediction
 * steps, a recurrence, and in each step one prediction per model: the
 * scen::nScen scenarios plus the nominal model, independent of each other. Every
 * other part of controller() runs once per call and is small. So the
 * profiles differ in exactly two places: how the scen::nScen+1 models of a step
 * share a prediction datapath, and how the 2*nOpt poll evaluations of a
 * MADS iteration share costFunctionArx. All three compute the same
 * numbers (C simulation is identical); only the hardware schedule
 * differs.
 *
 *   PRAGMA_PROFILE_AREA     minimum area. One costFunctionArx instance,
 *                           models one after the other (model loop
 *                           PIPELINE off), the nTheta products of a
 *                           prediction on ONE multiplier (term loop rolled).
 *                           Estimate: mpc::predHrzn*(scen::nScen+1)*L evaluation cycles,
 *                           L ~ 10-15 cycles per sequential prediction:
 *                           ~2e5 cycles per call, ~2 ms of the 10 ms period.
 *   PRAGMA_PROFILE_BALANCED one costFunctionArx instance, model loop
 *                           PIPELINE II=1: a new model enters the same
 *                           datapath every cycle, so a step takes about
 *                           scen::nScen+1 cycles plus the pipeline depth D (~10).
 *                           Estimate: 61*mpc::predHrzn*(scen::nScen+1+D) ~ 2.5e4 cycles
 *                           (~0.25 ms), with little more area than AREA:
 *                           pipeline registers and nTheta multipliers.
 *   PRAGMA_PROFILE_LATENCY  minimum latency. As BALANCED, plus the 2*nOpt
 *                           poll evaluations of each MADS iteration run in
 *                           parallel on 2*nOpt costFunctionArx instances:
 *                           (1 + mads::iter) evaluation times per call.
 *                           Estimate: ~5e3 cycles (~50 us), with about
 *                           2*nOpt times BALANCED's cost-function area.
 * The estimates are mine, from the loop structure; replace them with the
 * synthesis report's numbers.
 *
 * Why not the former profiles. They were measured on the buck converter
 * (mpc::predHrzn 5, scen::nScen 4) with Vitis HLS 2021.1. LATENCY fully unrolled both
 * cost-function loops: mpc::predHrzn*(scen::nScen+1) = 255 predictions for the pendulum,
 * ~4 DSPs each, against 220 DSPs on this device, so it cannot fit.
 * BALANCED unrolled the scen::nScen loop, but its scen::nScen+1 results are summed
 * into saturating accumulators one after the other (a saturating add is
 * not associative, so the tool cannot regroup it into a tree): with 17
 * models that chain was slower than streaming them through one
 * pipelined datapath, which is what BALANCED does now.
 *
 * Pragmas, everywhere (PRAGMAS is defined with FIXED):
 *   - profile-dependent, as above: costFunctionArx.cpp (model loop),
 *     progressiveBarrierPollingArx.cpp (poll evaluations), MADSARX.cpp
 *     (ALLOCATION: number of costFunctionArx instances),
 *     computeArxOutput.cpp (ARX term loop; coefficient row loop pipelined
 *     like the model loop).
 *   - the same in every profile, each explained where it is: INTERFACE
 *     (controller.cpp: ap_none scalar ports, ap_ctrl_hs start/done);
 *     ARRAY_PARTITION complete on every small array that unrolled code
 *     reads in parallel; UNROLL on loops over na, nb, nd, nTheta, nGens,
 *     nUnc or nOpt (wiring and a few operators); PIPELINE II=1 on the
 *     random-number loops (generateScenarios, generatePollMatrixArx,
 *     pseudoRandArx); INLINE on small leaf functions and INLINE off on
 *     costFunctionArx (so ALLOCATION, not automatic inlining, sets its
 *     instance count); PIPELINE off on the loops that are recurrences (the
 *     MADS iteration loop, the mpc::predHrzn prediction loop) and LOOP_FLATTEN off
 *     on the model loop. The explicit "off" forms matter with recent tool
 *     versions, which pipeline loops and inline small functions on their
 *     own when nothing says otherwise.
 */
#define PRAGMA_PROFILE_LATENCY         0
#define PRAGMA_PROFILE_BALANCED        1
#define PRAGMA_PROFILE_AREA            2
#define PRAGMA_PROFILE           PRAGMA_PROFILE_BALANCED

/* ======================================================================
   Derived feature flags (do NOT edit)
   ====================================================================== */
#ifdef FIXED
    #define PRAGMAS         /* enable all HLS synthesis pragmas in .cpp files  */
    #include <ap_fixed.h>   /* include fixed point data types */
    #undef PRNG_STDLIB      /* can't use rand() in fixed point */
    // #define DEBUG_PRINT      /* debug printfs */

    /*
     * Translate PRAGMA_PROFILE into the flags and pragma macros the
     * algorithm files use (see the PRAGMA_PROFILE comment above):
     *   PRAGMA_PIPELINE_MODEL_LOOPS  model loop and coefficient row loop pipelined
     *   PRAGMA_PARALLEL_POLLS        poll evaluations unrolled (in parallel)
     *   PRAGMA_COSTFUNC_INSTANCES    costFunctionArx instances (ALLOCATION limit)
     *   PRAGMA_MODEL_LOOP            pragma for the coefficient row loop
     *   PRAGMA_ARX_TERMS             pragma for the ARX nTheta-term loop
     * PRAGMA_COSTFUNC_INSTANCES is a literal because a pragma option must
     * be one: static_assert'ed against 2*nOpt further below.
     */
    #if PRAGMA_PROFILE == PRAGMA_PROFILE_LATENCY
        #define PRAGMA_PIPELINE_MODEL_LOOPS
        #define PRAGMA_PARALLEL_POLLS
        #define PRAGMA_COSTFUNC_INSTANCES  6
        #define PRAGMA_MODEL_LOOP          HLS_PRAGMA(HLS PIPELINE II=1)
        #define PRAGMA_ARX_TERMS           HLS_PRAGMA(HLS UNROLL)
    #elif PRAGMA_PROFILE == PRAGMA_PROFILE_BALANCED
        #define PRAGMA_PIPELINE_MODEL_LOOPS
        #define PRAGMA_COSTFUNC_INSTANCES  1
        #define PRAGMA_MODEL_LOOP          HLS_PRAGMA(HLS PIPELINE II=1)
        #define PRAGMA_ARX_TERMS           HLS_PRAGMA(HLS UNROLL)
    #elif PRAGMA_PROFILE == PRAGMA_PROFILE_AREA
        #define PRAGMA_COSTFUNC_INSTANCES  1
        #define PRAGMA_MODEL_LOOP          HLS_PRAGMA(HLS PIPELINE off)
        #define PRAGMA_ARX_TERMS           HLS_PRAGMA(HLS PIPELINE off)
    #else
        #error "Unrecognized PRAGMA_PROFILE!"
    #endif
#else
    #undef DEBUG_PRINT /* use only in fixed point mode */
#endif

/* ======================================================================
    Macros for printing active modes in main.
    These are automatically derived from the target selection section.
   ====================================================================== */
#ifdef FIXED
    #define FIXED_PRINT "true"
#else 
    #define FIXED_PRINT "false"
#endif
#ifdef CONVERSIONS_MODE
    #define CONVERSIONS_MODE_PRINT "true"
#else 
    #define CONVERSIONS_MODE_PRINT "false"
#endif
#ifdef NRMLZ
    #define NRMLZ_PRINT "true"
#else 
    #define NRMLZ_PRINT "false"
#endif
#ifdef USE_SCENS_COST
    #define USE_SCENS_COST_PRINT "true"
#else
    #define USE_SCENS_COST_PRINT "false"
#endif
#ifdef USE_SCENS_CONSTR
    #define USE_SCENS_CONSTR_PRINT "true"
#else
    #define USE_SCENS_CONSTR_PRINT "false"
#endif
#ifdef PRNG_STDLIB
    #define PRNG_STDLIB_PRINT "true"
#else 
    #define PRNG_STDLIB_PRINT "false"
#endif


/* ======================================================================
   Core headers
   ====================================================================== */
/* types.h is included by system_configs.h itself, AFTER the SYSTEM_* ids
 * it needs - including it here first would bring the always-true
 * "#if ACTIVE_SYSTEM == ..." problem back (see system_configs.h). */
#include "system_configs.h"

/* ======================================================================
   Compile-time consistency checks
   ====================================================================== */
#if (ACTIVE_SYSTEM != SYSTEM_SIMPLE) && \
    (ACTIVE_SYSTEM != SYSTEM_BENCHMARK) && \
    (ACTIVE_SYSTEM != SYSTEM_MILANO) && \
    (ACTIVE_SYSTEM != SYSTEM_BUCK) && \
    (ACTIVE_SYSTEM != SYSTEM_BUCK_LOSS) && \
    (ACTIVE_SYSTEM != SYSTEM_BUCK_ALBERTO) && \
    (ACTIVE_SYSTEM != SYSTEM_GAIN_DEMO) && \
    (ACTIVE_SYSTEM != SYSTEM_INVERTED_PENDULUM)
  #error "Unrecognized ACTIVE_SYSTEM!"
#endif

#if (CTRL_MODE != CTRL_MODE_SCMPC) && \
    (CTRL_MODE != CTRL_MODE_PL) && \
    (CTRL_MODE != CTRL_MODE_AL)
  #error "Unrecognized CTRL_MODE!"
#endif

/* General utility function for comuting powers of two */
constexpr double pow2(int e) { return e >= 0 ? double(1LL << e) : 1.0 / double(1LL << -e); }

/* ======================================================================
   UNCERTAIN PARAMETERS - the zonotope's own dimension nUnc <= nTheta
   ======================================================================
   A parameter whose row of generatorsInit is entirely zero is known
   exactly (theta_i = thetaNominalInit[i] for every point of the
   zonotope). The zonotope, the scenarios and the PL/AL strip update live
   only in the space of the nUnc UNCERTAIN parameters; certain ones are
   re-inserted as known constants wherever the full nTheta-vector is
   needed (computeArxCoeffs for predictions; the PL strip's known part).

   Why not simply keep a zero row in an nTheta-dimensional zonotope: its
   volume is then 0 for every candidate in boundStripZonotopeIntersection-
   New's minimum-volume selection, so "tmpVol < bestVol" is never true
   and PL learning silently stops (measured: PL output identical to
   SCMPC's). In the nUnc-dimensional space the volume is positive and
   meaningful, and generateScenarios/strip update/volume work on nUnc
   rows instead of nTheta.

   Detected at compile time from generatorsInit (C++14 constexpr):
     nUnc                   number of uncertain parameters
     UNC_MAP.full[k]        full index i of the k-th uncertain parameter
     UNC_MAP.red[i]         reduced index k of parameter i, or -1 if certain
   Both tables are compile-time constants: indexed with loop variables of
   fully unrolled loops they fold away completely in hardware.
   ====================================================================== */

struct UncertainMap
{
    int n;              /* number of uncertain parameters                */
    int full[nTheta];   /* [k] -> full index, valid for k < n            */
    int red [nTheta];   /* [i] -> reduced index, or -1 if i is certain   */
};

/* Interval Hull diagonal matrix becomes only the diagonal vector */
struct IntervalHull { double Dg[nTheta]; };

constexpr UncertainMap makeUncertainMap()
{
    UncertainMap m{};
    for (int i = 0; i < nTheta; i++)
    {
        bool uncertain = false;
        for (int j = 0; j < nGens; j++)
            if (generatorsInit[i][j] != 0.0) uncertain = true;
        m.red[i] = uncertain ? m.n : -1;
        if (uncertain) m.full[m.n++] = i;
    }
    return m;
}

constexpr IntervalHull computeIntervalHull()
{
    IntervalHull ih = {};

    for (int i = 0; i < nTheta; i++)
    {
        double Dg = 0.0;
        for (int j = 0; j < nGens; j++)
        {
            const double g = generatorsInit[i][j];
            Dg += (g < 0.0) ? -g : g;
        }
        ih.Dg[i] = Dg;
    }

    return ih;
}

constexpr UncertainMap UNC_MAP = makeUncertainMap();
constexpr int nUnc = UNC_MAP.n;
constexpr IntervalHull DgInit = computeIntervalHull();

static_assert(nUnc >= 1,
    "Every row of generatorsInit is zero: the model is fully known, so there "
    "is no uncertainty for the zonotope/scenario machinery to represent.");
static_assert(nGens >= nUnc,
    "Fewer generators than uncertain parameters: the zonotope is flat (zero "
    "volume) in the uncertain space, which disables PL/AL's volume-based update.");


/* ======================================================================
   CONTROLLER STATE
   ======================================================================
   These variables are DEFINED (storage allocated) in controller.cpp and
   DECLARED here as extern so that every translation unit that includes
   setup.h reads and writes the same physical location.

   Why extern and not static:
     "static" at file scope gives the variable INTERNAL linkage - each
     .cpp file that includes the header gets its own private copy.  Those
     copies are independent and go out of sync the moment any one of them
     is updated.  "extern" gives the variable EXTERNAL linkage: there is
     exactly ONE copy (defined in controller.cpp) and all files share it.

   thetaCenter / thetaGens - the current parameter zonotope
     Z(k) = { thetaCenter + thetaGens*ξ : || ξ ||inf <= 1 },
     over the nUnc UNCERTAIN parameters only (see UNC_MAP above).
     Updated each step by boundStripZonotopeIntersection (PL/AL modes).

   yHistCtrl / uHistCtrl - ARX regressor history buffers
     yHistCtrl[0] = y(k-1), yHistCtrl[1] = y(k-2), ..., yHistCtrl[na-1]  = y(k-na)
     uHistCtrl[0] = u(k-1), uHistCtrl[1] = u(k-2), ..., uHistCtrl[nb+nd-2] = u(k-nb-nd+1)
     Updated each step inside controller().

   uOptPrev - MADS warm-start seed, NOT part of the ARX regressor
     uOptPrev[0..mpc::ctrlHrzn-1] = u*(k-1), ..., u*(k-1+mpc::ctrlHrzn-1), i.e. the full
     control sequence MADS returned on the PREVIOUS call. controller()
     shifts this by one step (dropping the already-applied first entry
     and repeating the last one) to seed uOptNorm for the current call,
     instead of holding uHistCtrl[0] constant across the whole horizon. This
     gives MADS a much better starting point once the plant is tracking
     a moving reference, which reduces (without eliminating) transient
     nrmlz::deltaYNorm violations right after a reference step.

     Initialized from uHistInit[0] (system_configs.h) so it is always 
     the same operating point as the input history.
   ====================================================================== */
extern zono_type   thetaCenter[nUnc];
extern zono_type   thetaGens  [nUnc][nGens];
extern norm_output_type yHistCtrl[na];
extern norm_input_type  uHistCtrl[nb + nd - 1];
/* uOptPrev[mpc::ctrlHrzn] is declared extern further below, once mpc::ctrlHrzn itself
 * has been defined (see "MPC PARAMETERS" section). */


/* ======================================================================
   MPC PARAMETERS
   ====================================================================== */
namespace mpc
{
    /** Prediction horizon N: controller optimises over the next N steps. */
    constexpr int predHrzn = 15;

    /**
     * Control horizon Nu <= N: the input sequence u(k), ..., u(k+Nu-1) is
     * optimised; u is held constant from step Nu to N ("input blocking").
     */
    constexpr int ctrlHrzn = 3;

    /* ======================================================================
        MPC COST-FUNCTION WEIGHTS
        ======================================================================
        Stage cost per step:  l(y, u) = mpc::weightQ*(y - y_ref)^2 + mpc::weightR*(u(k)-u(k-1))^2
        Terminal cost:        V_f(y)   = mpc::weightP*(y(k+N) - y_ref)^2
        ====================================================================== */
    constexpr int log2Q = 4;
    constexpr int log2P = 4;
    constexpr int log2R = 2;
    static const output_weight_type weightQ = pow2(log2Q);   /* stage   output weight  */
    static const output_weight_type weightP = pow2(log2P);   /* terminal output weight */

    #ifdef NRMLZ
    static const input_weight_type weightR = pow2(mpc::log2R);
    #else
    static const input_weight_type weightR = pow2(mpc::log2R) * ((double(YMAXPHYS) - double(YMINPHYS)) * (double(YMAXPHYS) - double(YMINPHYS))) / ((double(UMAXPHYS) - double(UMINPHYS)) * (double(UMAXPHYS) - double(UMINPHYS))); /* unnormalized stage input weight */
    #endif
}

#ifdef FIXED
static_assert(mpc::log2Q < output_weight_type::iwidth && output_weight_type::iwidth - output_weight_type::width <= mpc::log2Q, "weightQ weight matrix does not fit fixed point type.");
static_assert(mpc::log2P < output_weight_type::iwidth && output_weight_type::iwidth - output_weight_type::width <= mpc::log2P, "weightP weight matrix does not fit fixed point type.");
static_assert(mpc::log2R < input_weight_type::iwidth && input_weight_type::iwidth - input_weight_type::width <= mpc::log2R, "weightR weight matrix does not fit fixed point type.");
#endif

namespace scen
{
    /**
     * Number of uncertainty scenarios scen::nScen, EXCLUDING the nominal system.
     * The cost is evaluated on scen::nScen + 1 models simultaneously.
     * Must be a power of 2 (enables bit-shift index arithmetic in hardware).
     */
    constexpr int log2nScen = 4;
    constexpr int nScen = 1 << log2nScen;
}

static_assert(scen::log2nScen >= 0,
    "Number of scenarios must be a positive integer.");
static_assert(mpc::ctrlHrzn <= mpc::predHrzn,
    "Control horizon mpc::ctrlHrzn must not exceed prediction horizon mpc::predHrzn.");
static_assert(mpc::predHrzn >= nd, 
    "Prediction horizon must be at least system delay.");
static_assert(mpc::predHrzn - nd >= mpc::ctrlHrzn - 1,
    "Control horizon is longer than maximum.");

/*
 * COMPUTATIONAL DELAY COMPENSATION (DELAY_COMPENSATION, selected above)
 *
 * Without it, the call at instant k returns u(k), computed from y(k), and
 * the model assumes u(k) is applied AT instant k. In real time it only
 * exists at k*Ts + dt (dt = the controller's latency): until then the DAC
 * still holds u(k-1), which the model does not know.
 *
 * With it, the call at instant k returns u(k+1), to be applied at instant
 * k+1 (the DAC is written on the next sampling tick, not when the result
 * is ready: works for any latency dt < Ts). The input applied during the
 * current interval, u(k), was returned by the previous call and is known:
 * the prediction uses it, and the decision variables become u(k+1),
 * u(k+2), ... One extra sample of loop delay, but exact and modelled,
 * and the input changes exactly at the sampling instants. The test bench
 * applies each output one sample later (plant.h); without compensation,
 * testbench_settings::computeDelayFraction emulates the latency dt instead.
 *
 * DC_STEPS is the number of known future inputs at each call (0 or 1),
 * nUKnown the length of the known-input array passed to the optimizer:
 *   without: [u(k-1), ..., u(k-nb-nd+2)]          (nb+nd-2 values)
 *   with:    [u(k), u(k-1), ..., u(k-nb-nd+2)]    (nb+nd-1 values)
 */
#ifdef DELAY_COMPENSATION
constexpr int DC_STEPS = 1;
#else
constexpr int DC_STEPS = 0;
#endif
constexpr int nUKnown = nb + nd - 2 + DC_STEPS;
static_assert(mpc::predHrzn - nd - DC_STEPS >= mpc::ctrlHrzn - 1,
    "With DELAY_COMPENSATION the last decision u(k+mpc::ctrlHrzn) must still reach the horizon: mpc::predHrzn >= mpc::ctrlHrzn + nd.");

/** Number of scalar optimisation variables (= Nu for a SISO system). */
constexpr int nOpt = mpc::ctrlHrzn;

#if defined(PRAGMAS) && defined(PRAGMA_PARALLEL_POLLS)
static_assert(PRAGMA_COSTFUNC_INSTANCES == 2 * nOpt,
    "PRAGMA_PROFILE_LATENCY: set PRAGMA_COSTFUNC_INSTANCES (setup.h) to 2*mpc::ctrlHrzn, one costFunctionArx per poll point.");
#endif

/** MADS warm-start seed - see "CONTROLLER STATE" comment above.
 *  Declared here, rather than alongside thetaCenter/yHistCtrl/uHistCtrl, because
 *  its size depends on mpc::ctrlHrzn, which is only just defined above. */
extern norm_input_type uOptPrev[mpc::ctrlHrzn];

/* ======================================================================
   MADS SOLVER PARAMETERS
   ======================================================================
   The Mesh Adaptive Direct Search (MADS) algorithm manages a frame size
   updated multiple times in a single time step(success: mads::+frameExpStep, 
   failure: -mads::frameExpStep).
   Sizes are stored in log-scale (frameExp, meshExp) as integers for
   efficient hardware arithmetic.
   ====================================================================== */
namespace mads
{
    constexpr int iter = 10;        /* MADS iterations per controller call     */
    constexpr int frameExpStep = 1; /* frame-size update step. frameExp += frameExpStep on success, frameExpStep > 0 */

    /**
    * householderClamp = 2^{-gamma}: pre-computed saturation bound for the
    * housholder matrix With the 2^gamma factor in the poll step it matches 
    * the paper’s [−1, 1].
    * If gamma changes, householderClamp updates.
    */
    constexpr int gamma = 1;        /* (integer >= 0) */
    static const householder_type householderClamp = householder_type(pow2(-gamma));
    
    constexpr int frameExpMin = -20;   /* frameExp minimum value */

    /** D0[j]: initial log2 frame-size exponent for optimisation variable j.
     * Initial frame size = 2^d0.  More negative -> finer initial mesh.
     */
    constexpr int d0 = -8;              
}

static_assert(mads::gamma >= 0, "gamma must be non negative.");
#ifdef FIXED
static_assert(mads::d0 >= -(1 << (mesh_exp_type::width - 1)) && mads::frameExpMin >= -(1 << (mesh_exp_type::width - 1)),
                "MADS exponents do not fit mesh_exp_type.");
/* frameExp moves by frameExpStep per iteration from d0, at most mads::iter
 * times in a call; the mesh exponent is 2*frameExp for frameExp >= frameExpMin */
static_assert(mads::d0 - mads::iter * mads::frameExpStep >= -(1 << (mesh_exp_type::width - 1)) &&
              mads::d0 + mads::iter * mads::frameExpStep <  (1 << (mesh_exp_type::width - 1)) &&
              2 * mads::frameExpMin >= -(1 << (mesh_exp_type::width - 1)),
                "MADS frame/mesh exponents (d0 +- iter*frameExpStep, 2*frameExpMin) do not fit mesh_exp_type.");
/* a poll step is at most 2^frameExp, at most 2^(d0 + iter*frameExpStep) */
static_assert(mads::d0 + mads::iter * mads::frameExpStep < poll_step_type::iwidth - 1,
                "The largest MADS poll step does not fit poll_step_type.");
#endif

/* ======================================================================
   ADC / DAC CONVERTER PARAMETERS
   ======================================================================
   Linear conversion between the 12-bit integer domain ({0,...,4095}) and
   the physical domain used by the algorithm.

   Output channel:
     y_dig = dig::yADCGain * (y_an) + dig::yBias         [ADC: analogue -> digital]
     y_an  = dig::yDACGain * (y_dig - dig::yBias)        [DAC: digital -> analogue]

   Input channel:
     u_dig = dig::uADCGain * (u_an) + UBias       (dig::uBias maps midscale -> 0)
     u_an  = dig::uDACGain * (u_dig - UBias)

   In software mode the gains are derived from UMINPHYS/UMAXPHYS/YMINPHYS/YMAXPHYS.
   ====================================================================== */
namespace dig
{
    #ifdef CONVERSIONS_MODE
    constexpr int nBits = 12;                   // dig converter number of bits
    constexpr int codeMax   = (1 << nBits) - 1;  // maximum digital code value
    constexpr int codeMin   = 0;                 // minimum digital code value
    constexpr int codeRange = codeMax - codeMin;   // max - min digital codes

    constexpr double yADCGain = codeRange / (YMAXPHYS - YMINPHYS);
    /* The biases are exact doubles: for a symmetric range they are a half
     * code (4095/2 = 2047.5), which an integer code type would round. They
     * are rounded once, where a code is produced (ADConvertY, ctrlU2dig). */
    constexpr double yBias = (codeMin*YMAXPHYS - codeMax*YMINPHYS) / (YMAXPHYS - YMINPHYS);
    constexpr double yDACGain = (YMAXPHYS - YMINPHYS) / codeRange;
    constexpr double uADCGain = codeRange / (UMAXPHYS - UMINPHYS);
    constexpr double uDACGain = (UMAXPHYS - UMINPHYS) / codeRange;
    constexpr double uBias = (codeMin*UMAXPHYS - codeMax*UMINPHYS) / (UMAXPHYS - UMINPHYS);
    constexpr double yStep = (YMAXPHYS - YMINPHYS) / codeRange;   /* ADC step q_y (PL strip, EPS_UNNORM) */
    #else
    constexpr double yADCGain = 1.0;
    constexpr double yDACGain = 1.0;
    constexpr double yBias = 0.0;
    constexpr double uADCGain = 1.0;
    constexpr double uDACGain = 1.0;
    constexpr double uBias = 0.0;
    constexpr double yStep = 0.0;   /* no ADC model: no quantization */
    #endif
}

/* ======================================================================
   PL STRIP HALF-WIDTH  EPS_UNNORM  (physical output units)
   ======================================================================
   The PL strip |y(k) - phi(k)^T theta| <= eps must hold for the TRUE theta
   at every step (Bravo, Alamo, Camacho, Assumption 1: eps bounds every
   error in the regression equation, not only the noise). Derivation from
   what the controller actually records:

   - Plant (true theta = a, b; u = the DAC's output; noise |n(k)| <= SIGMA_UNNORM):
       equation error (SENSOR_NOISE false):
         y(k) = sum_i a_i y(k-i) + sum_j b_j u(k-nd-j+1) + n(k)
       sensor noise (SENSOR_NOISE true): the same recursion, without n(k),
         on the true output; the ADC sees y(k) + n(k).
   - Controller: yhat(k) = (what the ADC sees) + d(k), |d(k)| <= q_y/2
     (ADC rounding, q_y = dig::yStep; no clipping assumed), and uHistCtrl
     holds the normalized value of the code it sent (controller.cpp,
     step 9), i.e. exactly the u the plant received: no DAC term.
   - Residual at the true theta, regressor phi(k) built from yhat and u:
       equation error: n(k) + d(k) - sum_i a_i d(k-i)
       sensor noise:   (n(k) + d(k)) - sum_i a_i (n(k-i) + d(k-i))
     so, by the triangle inequality (attained when every term has the
     worst sign), with G = 1 + sum_{i=1..na} |a_i|:
       eps = SIGMA_UNNORM + (q_y/2) G       (equation error)
       eps = (SIGMA_UNNORM + q_y/2) G       (sensor noise)
     theta is unknown: |a_i| <= |c0_i| + Dg_i over the initial zonotope
     (c0 = thetaNominalInit, Dg = DgInit.Dg), which contains it by assumption.
   q_y = 0 without CONVERSIONS_MODE (no ADC model). Not included: ADC
   clipping (the code then misses y by more than q_y/2), model mismatch
   (e.g. the nonlinear pendulum against its ARX model), the fixed-point
   rounding of the regressor and of the stored input (fractions of an LSB
   of norm_*_type).
   ====================================================================== */
constexpr double sensorNoiseGain()
{
    double g = 1.0;   /* G = 1 + sum_{i<na} max_{theta in Z0} |a_i| */
    for (int i = 0; i < na; i++)
        g += ((thetaNominalInit[i] < 0.0) ? -thetaNominalInit[i] : thetaNominalInit[i]) + DgInit.Dg[i];
    return g;
}
constexpr double EPS_UNNORM = SENSOR_NOISE
    ? (SIGMA_UNNORM + 0.5 * dig::yStep) * sensorNoiseGain()    /* sensor noise   */
    : SIGMA_UNNORM + 0.5 * dig::yStep * sensorNoiseGain();     /* equation error */

namespace nrmlz
{
    #ifdef NRMLZ
    /* Set these from user? */
    constexpr double yNormMaxPhys = 1;
    constexpr double yNormMinPhys = -1;
    constexpr double uNormMaxPhys = 1;
    constexpr double uNormMinPhys = -1;
    #else
    constexpr double yNormMaxPhys = YMAXPHYS;
    constexpr double yNormMinPhys = YMINPHYS;
    constexpr double uNormMaxPhys = UMAXPHYS;
    constexpr double uNormMinPhys = UMINPHYS;
    #endif
    
    constexpr double yNormGain = (yNormMaxPhys - yNormMinPhys) / (YMAXPHYS - YMINPHYS);
    constexpr double uNormGain = (uNormMaxPhys - uNormMinPhys) / (UMAXPHYS - UMINPHYS);
    constexpr double uNormGainInverse = (UMAXPHYS - UMINPHYS) / (uNormMaxPhys - uNormMinPhys);

    static const norm_output_type yNormOffset = (yNormMinPhys*YMAXPHYS - yNormMaxPhys*YMINPHYS) / (YMAXPHYS - YMINPHYS);
    static const norm_input_type uNormOffset = (uNormMinPhys*UMAXPHYS - uNormMaxPhys*UMINPHYS) / (UMAXPHYS - UMINPHYS);

    static const norm_output_type yNormMax = yNormGain*YMAX + double(yNormOffset);
    static const norm_output_type yNormMin = yNormGain*YMIN + double(yNormOffset);
    static const norm_input_type uNormMax = uNormGain*UMAX + double(uNormOffset);
    static const norm_input_type uNormMin = uNormGain*UMIN + double(uNormOffset);
    
    static const norm_output_type deltaYNorm = yNormGain * DELTAY;
}

/* ======================================================================
   PL STRIP SCALE  2^STRIP_LOG2_SCALE
   ======================================================================
   Goal: one set of fixed-point strip types for every system. The strip
   |sc - phi' theta_n| <= eps (controller.cpp, normalized zonotope
   coordinates theta_n) has entries of very different size per system:
   phi_i = yNormGain * Dg_i * x_i (x_i the physical sample) is at most
   0.0128 for the pendulum (its uncertainty Dg is small) and 0.3 for
   buck_loss, so a type sized for one wastes most of its bits on the other.
   - The strip is homogeneous: multiplying sc, phi and eps by 2^s gives the
     same set. Every quantity of the update (boundStripZonotopeIntersection.cpp)
     then scales by 2^s, or by 2^-s for 1/gproj, and the products that build
     the new zonotope ((tsc - cproj)/gproj, tsr/gproj, gproj_j/gproj_s) do not
     change. So the new zonotope is the same.
   - In floating point a power-of-two scaling is exact: outputs are bit for
     bit those without it. In fixed point it is a shift (wiring).
   - s is the largest integer with phiMax * 2^s < 1, where
       phiMax = max_i yNormGain * Dg_i * max|x_i|
     over the physical ranges [YMINPHYS, YMAXPHYS], [UMINPHYS, UMAXPHYS]
     (the ADC/DAC codes cannot leave them). This is a bound, not a
     measurement, so phi_type (range [-1, 1)) never saturates.
   - Without NRMLZ, s = 0 (the strip is in physical units, sized per system).
   ====================================================================== */
constexpr double stripPhiMax()
{
    double m = 0.0;
    for (int i = 0; i < nTheta; i++)
    {
        const double lo = (i < na) ? YMINPHYS : UMINPHYS;
        const double hi = (i < na) ? YMAXPHYS : UMAXPHYS;
        const double xMax = (-lo > hi) ? -lo : hi;
        const double p = nrmlz::yNormGain * DgInit.Dg[i] * xMax;   /* max |phi_i| */
        if (p > m) m = p;
    }
    return m;
}
constexpr int stripLog2Scale()
{
#ifdef NRMLZ
    const double m = stripPhiMax();
    if (m <= 0.0) return 0;                       /* no uncertain parameter */
    int s = 0;
    while (s < 30 && m * pow2(s + 1) < 1.0) s++;  /* largest s with m 2^s < 1 */
    while (s > -30 && m * pow2(s) >= 1.0) s--;
    return s;
#else
    return 0;
#endif
}
constexpr int STRIP_LOG2_SCALE = stripLog2Scale();

#ifdef FIXED
/* exactly 2^s: one bit of weight 2^s, so a multiply by it is a shift */
typedef ap_ufixed<1, STRIP_LOG2_SCALE + 1> strip_scale_type;
#else
typedef double strip_scale_type;
#endif

namespace nrmlz
{
    static const strip_scale_type stripScale = pow2(STRIP_LOG2_SCALE);
    /* PL strip half-width in the strip's units: EPS_UNNORM above, times
     * yNormGain (every output, so every residual, is scaled by it) and
     * the strip scale 2^s */
    static const norm_noise_type eps = yNormGain * EPS_UNNORM * pow2(STRIP_LOG2_SCALE);
}

#ifdef FIXED
static_assert(nrmlz::yNormGain * EPS_UNNORM * pow2(STRIP_LOG2_SCALE) < pow2(norm_noise_type::iwidth - 1),
    "The PL strip half-width yNormGain*EPS_UNNORM*2^s does not fit norm_noise_type.");
static_assert(stripPhiMax() * pow2(STRIP_LOG2_SCALE) < pow2(phi_type::iwidth - 1),
    "The scaled PL regressor does not fit phi_type.");
#endif

/*
 * Strip-intersection normalization constants (Bravo et al. zonotope
 * update - only actually READ by controller.cpp's CTRL_MODE_PL/AL
 * branch, but declared unconditionally here like everything else in
 * this file's NRMLZ block).
 *
 * DERIVATION (see matlab/testNormalizationEquivalence.m for the
 * reference MATLAB version this reproduces - verified against
 * SYSTEM_BUCK_LOSS's previously hand-pasted MATLAB output to 12+
 * significant digits):
 *
 *   Z0 = (thetaNominalInit, generatorsInit), the INITIAL zonotope
 *        in UNNORMALIZED (physical parameter) space - deliberately NOT
 *        thetaCenter/thetaGens (see the note below for why).
 *   Dg[i] = sum_j |generatorsInit[i][j]| - Z0's interval-hull
 *           half-width in parameter i (row-sum of |generators|).
 *   Dm[i] = nrmlz::yNormGain for i<na, nrmlz::uNormGain for i>=na - per-parameter
 *           I/O normalization gain (block-diagonal in the MATLAB).
 *   q[i]  = nrmlz::yNormOffset for i<na, nrmlz::uNormOffset for i>=na.
 *
 *   myInvDmDg[i]  = (nrmlz::yNormGain/Dm[i]) * Dg[i]
 *   myInvDmc0[i]  = (nrmlz::yNormGain/Dm[i]) * thetaNominalInit[i]
 *   qmyInvDmDg[i] = -q[i] * myInvDmDg[i]
 *   qmyInvDmc0    = -sum_i q[i] * myInvDmc0[i]
 *
 * For i<na, nrmlz::yNormGain/Dm[i] = nrmlz::yNormGain/nrmlz::yNormGain = 1, so those entries
 * collapse to exactly Dg[i] / thetaNominalInit[i] with no gain
 * factor at all - which is why SYSTEM_BUCK_LOSS's first two (na=2)
 * hardcoded myInvDmDg/myInvDmc0 entries above used to just BE the
 * row-sum and the center component, unscaled.
 *
 * WHY NOT thetaCenter/thetaGens: Z0 above is the INITIAL zonotope, not
 * whatever PL/AL mode has since updated thetaCenter/thetaGens to -
 * reading the mutable extern globals here would silently give the
 * wrong answer after the first update.
 * It also sidesteps a real hazard: theta_type's ap_fixed constructor is
 * not constexpr (see this file's own header comment), so
 * thetaCenter/thetaGens's initialization in controller.cpp is DYNAMIC
 * initialization, and C++ gives NO ordering guarantee between dynamic
 * initializers in different translation units - reading them from HERE
 * (a different .cpp file, via the extern declaration) could observe
 * them still zero, depending on link order. The function below instead
 * builds its own FUNCTION-LOCAL c0/G straight from the macros, so the
 * only things it depends on (nrmlz::yNormGain, nrmlz::uNormGain, nrmlz::yNormOffset,
 * nrmlz::uNormOffset, na) are ordinary same-translation-unit globals declared
 * earlier in THIS file - C++ guarantees in-order initialization within
 * one translation unit, so that dependency is always safe.
 *
 * CONSTRUCT: an ordinary (non-constexpr - ap_fixed<> still has no
 * constexpr constructor) function, called exactly once, its result
 * assigned into "static const" variables - the same "compute via a
 * double expression at static-initialization time" idiom nrmlz::yNormGain/
 * nrmlz::uNormGain above already use, just generalised from one scalar to a
 * small aggregate of arrays by bundling them in a plain struct (structs
 * with array members ARE returnable/copyable by value in C++, unlike
 * bare arrays, so no std::array or other container is needed - keeping
 * this to the same plain-C-array style as everywhere else in the
 * codebase). All arithmetic is done in double via explicit casts,
 * exactly like nrmlz::yNormGain/nrmlz::uNormGain, so no ap_fixed rounding mode acts
 * on any INTERMEDIATE step, only on the final assignment into each
 * struct member. The '<0.0 ? - : ' absolute value (rather than
 * std::abs, which would need a new #include) matches the same by-hand
 * pattern testMain.cpp/volumeZonotope.cpp already use for an
 * ap_fixed-typed sign flip (matDet's result).
 *
 * computeArxCoeffs (computeArxOutput.cpp - folds them into per-scenario
 * effective ARX coefficients once per controller() call) and
 * controller.cpp's PL/AL strip update read these as
 * stripCoeffs.myInvDmDg[i] etc. directly, rather than through a "static const auto&" reference alias to
 * each member: a reference-to-array-of-ap_fixed is no different, in
 * principle, from a reference-to-array-of-double (reference binding
 * doesn't depend on the element type - it resolves to the underlying
 * storage before any element-type arithmetic comes into play), but
 * that claim was only checked numerically here in double/host-
 * simulation mode (no Vitis HLS/ap_fixed.h available in this
 * environment) - accessing the struct directly removes the need to
 * rely on that reasoning at all, leaving only the same "static const
 * computed via a non-constexpr function" mechanism this file's
 * existing scalar constants (nrmlz::yNormGain, nrmlz::uNormGain, mpc::weightR, nrmlz::deltaYNorm, ...)
 * already depend on successfully.
 */
struct StripCoeffs
{
    strip_coeff_type      myInvDmDg[nTheta];
    strip_q_coeff_type    qmyInvDmDg[nTheta];
    strip_coeff_c0_type   myInvDmc0[nTheta];
    strip_q_coeff_c0_type qmyInvDmc0;
};

/* The same coefficients in double, for given I/O offsets q_y, q_u: the one
 * formula behind both the constants the datapath reads (computeStripCoeffs,
 * with the offsets as rounded into the normalized types) and the range
 * checks below (exact offsets, at compile time). */
struct StripCoeffsDouble
{
    double myInvDmDg[nTheta];
    double qmyInvDmDg[nTheta];
    double myInvDmc0[nTheta];
    double qmyInvDmc0;
};

constexpr StripCoeffsDouble stripCoeffsDouble(double qy, double qu)
{
    StripCoeffsDouble d{};
    for (int i = 0; i < nTheta; i++)
    {
        const bool   isY       = (i < na);
        const double gainRatio = isY ? 1.0 : nrmlz::yNormGain / nrmlz::uNormGain;
        const double qi        = isY ? qy : qu;

        d.myInvDmDg[i]  = gainRatio * DgInit.Dg[i];
        d.qmyInvDmDg[i] = -qi * d.myInvDmDg[i];
        d.myInvDmc0[i]  = gainRatio * thetaNominalInit[i];
        d.qmyInvDmc0   -= qi * d.myInvDmc0[i];
    }
    return d;
}

/* Rounds the double values into the StripCoeffs member types (ap_fixed in
 * FIXED, double otherwise), once, at initialization */
static StripCoeffs computeStripCoeffs()
{
    const StripCoeffsDouble d = stripCoeffsDouble(double(nrmlz::yNormOffset), double(nrmlz::uNormOffset));
    StripCoeffs out{};
    for (int i = 0; i < nTheta; i++)
    {
        out.myInvDmDg[i]  = d.myInvDmDg[i];
        out.qmyInvDmDg[i] = d.qmyInvDmDg[i];
        out.myInvDmc0[i]  = d.myInvDmc0[i];
    }
    out.qmyInvDmc0 = d.qmyInvDmc0;
    return out;
}

static const StripCoeffs stripCoeffs = computeStripCoeffs();

#ifdef FIXED
/*
 * The strip coefficients are rounded into per-system types (system file):
 * check at compile time that none saturates. The pendulum's myInvDmDg type,
 * sized for the +-20 % zonotope, held 2^-8 while the +-50 % one needs
 * 0.0128: the fixed-point strip was off by a factor 3.3 in its theta3 entry
 * and cut theta* out.
 * Smallest and largest signed value of each coefficient, from the same
 * formula (stripCoeffsDouble) with the exact offsets. Each check below
 * writes its type's range by hand: ap_ufixed<W,I> holds [0, 2^I) (every
 * system's strip_coeff_type, strip_q_coeff_type, strip_q_coeff_c0_type),
 * ap_fixed<W,I> holds [-2^(I-1), 2^(I-1)) (strip_coeff_c0_type).
 */
struct StripCoeffBounds { double dgMin, dgMax, qdgMin, qdgMax, c0Min, c0Max, qc0; };
constexpr StripCoeffBounds stripCoeffBounds()
{
    const StripCoeffsDouble d = stripCoeffsDouble(
        (nrmlz::yNormMinPhys*YMAXPHYS - nrmlz::yNormMaxPhys*YMINPHYS) / (YMAXPHYS - YMINPHYS),
        (nrmlz::uNormMinPhys*UMAXPHYS - nrmlz::uNormMaxPhys*UMINPHYS) / (UMAXPHYS - UMINPHYS));
    StripCoeffBounds b{d.myInvDmDg[0], d.myInvDmDg[0], d.qmyInvDmDg[0], d.qmyInvDmDg[0],
                       d.myInvDmc0[0], d.myInvDmc0[0], d.qmyInvDmc0};
    for (int i = 1; i < nTheta; i++)
    {
        if (d.myInvDmDg[i]  < b.dgMin)  b.dgMin  = d.myInvDmDg[i];
        if (d.myInvDmDg[i]  > b.dgMax)  b.dgMax  = d.myInvDmDg[i];
        if (d.qmyInvDmDg[i] < b.qdgMin) b.qdgMin = d.qmyInvDmDg[i];
        if (d.qmyInvDmDg[i] > b.qdgMax) b.qdgMax = d.qmyInvDmDg[i];
        if (d.myInvDmc0[i]  < b.c0Min)  b.c0Min  = d.myInvDmc0[i];
        if (d.myInvDmc0[i]  > b.c0Max)  b.c0Max  = d.myInvDmc0[i];
    }
    return b;
}
static_assert(stripCoeffBounds().dgMin >= 0.0 && stripCoeffBounds().dgMax < pow2(strip_coeff_type::iwidth),
    "myInvDmDg does not fit strip_coeff_type (system file).");
static_assert(stripCoeffBounds().qdgMin >= 0.0 && stripCoeffBounds().qdgMax < pow2(strip_q_coeff_type::iwidth),
    "qmyInvDmDg does not fit strip_q_coeff_type (system file).");
static_assert(stripCoeffBounds().c0Min >= -pow2(strip_coeff_c0_type::iwidth - 1) && stripCoeffBounds().c0Max < pow2(strip_coeff_c0_type::iwidth - 1),
    "myInvDmc0 does not fit strip_coeff_c0_type (system file).");
static_assert(stripCoeffBounds().qc0 >= 0.0 && stripCoeffBounds().qc0 < pow2(strip_q_coeff_c0_type::iwidth),
    "qmyInvDmc0 does not fit strip_q_coeff_c0_type (system file).");
#endif

/* Smallest |gproj| the PL update divides by (boundStripZonotopeIntersection.cpp):
 * 1/|gproj| must fit proj_inv_type. A saturated reciprocal would shrink the
 * new zonotope by more than the strip allows and could cut theta* out, so
 * such a strip is not used (it is nearly orthogonal to every generator and
 * carries little information). 0 in floating point: nothing changes there. */
#ifdef FIXED
constexpr double PROJ_MIN = 1.0 / pow2(proj_inv_type::iwidth - 1);
#else
constexpr double PROJ_MIN = 0.0;
#endif

/* Choose appropriate coefficients based on the operation modes.
    These serve as coefficients and offsets for computing
    conversions functions. */
namespace conv
{
    static const dig2ctrl_type yConvCoeff = double(nrmlz::yNormGain)*double(dig::yDACGain);
    static const ctrl2dig_type uConvCoeff = double(dig::uADCGain)*double(nrmlz::uNormGainInverse);
    static const norm_output_type yConvOffset = double(nrmlz::yNormOffset) - double(dig::yDACGain)*double(dig::yBias)*double(nrmlz::yNormGain);
    static const ctrl2dig_offset_type uConvOffset = double(dig::uBias) - double(nrmlz::uNormOffset)*double(nrmlz::uNormGainInverse)*double(dig::uADCGain);
    /* code sent -> normalized input (dig2ctrlU): u = uNormGain*(code - uBias)*uDACGain + uNormOffset */
    static const udig2ctrl_type uBackCoeff = double(nrmlz::uNormGain)*double(dig::uDACGain);
    static const norm_input_type uBackOffset = double(nrmlz::uNormOffset) - double(dig::uDACGain)*double(dig::uBias)*double(nrmlz::uNormGain);
}
/* ======================================================================
   FUNCTION PROTOTYPES
   ====================================================================== */

/* --- Controller lifecycle -------------------------------------------- */

/** Top-level controller step (HLS top function).
 *  Accepts the current output and reference as 12-bit digital samples;
 *  returns the optimal input sequence as 12-bit digital samples.
 *
 *  HLS interface pragmas (add in controller.cpp, not here):
 *    #pragma HLS INTERFACE ap_none port=yCurrDig
 *    #pragma HLS INTERFACE ap_none port=yrefDig
 *    #pragma HLS INTERFACE ap_ctrl_hs port=return
 */
digital_input_type controller(const digital_output_type yCurrDig,
                              const digital_output_type yrefDig);

/* --- ARX model -------------------------------------------------------- */

/** One-step-ahead prediction:
 *  ypred(k) = offset + coeff^T * [y(k-1),...,y(k-na), u(k-nd),...,u(k-nd-nb+1)]^T
 *  with coeff/offset from computeArxCoeffs (coeff = theta, offset = 0
 *  without NRMLZ). */
norm_output_type computeArxOutput(const norm_output_type yPast[na],
                                  const norm_input_type  uSamples[nb+nd-1],
                                  const arx_coeff_type   coeff[nTheta],
                                  const arx_coeff_type   offset);

/** Effective ARX coefficients/offset (normalization folded in) for the
 *  scen::nScen scenarios (rows 0..scen::nScen-1) and the zonotope centre (row scen::nScen);
 *  computed once per controller() call. */
void computeArxCoeffs(const theta_type thetaScenarios[scen::nScen][nUnc],
                      const theta_type thetaNominal  [nUnc],
                      arx_coeff_type   coeff         [scen::nScen+1][nTheta],
                      arx_coeff_type   offset        [scen::nScen+1]);

/* --- MPC cost function ------------------------------------------------ */

/** Evaluate scenario-based MPC cost over the control horizon.
 *  cost[0] = objective value;  cost[1] = constraint violation. */
void costFunctionArx(cost_type              cost[2],
                     const norm_output_type yPast          [na],
                     const norm_input_type  currU          [nOpt],
                     const norm_input_type  uPast          [nUKnown],
                     const norm_output_type yref,
                     const arx_coeff_type   arxCoeff       [scen::nScen+1][nTheta],
                     const arx_coeff_type   arxOffset      [scen::nScen+1]);

/* --- MADS poll-step --------------------------------------------------- */

/** Build 2*nOpt poll directions from a random unit vector and the
 *  current mesh/frame exponent vectors. */
void generatePollDirectionsArx(const rand_type     randomVector[nOpt],
                                const mesh_exp_type frameExp    [nOpt],
                                const mesh_exp_type meshExp     [nOpt],
                                direction_type      directions  [nOpt][2*nOpt]);

/** Scale the poll directions into a full poll matrix. */
void generatePollMatrixArx(const norm_input_type currU[nOpt], 
                            const mesh_exp_type frameExp[nOpt], 
                            const mesh_exp_type meshExp[nOpt],
                            norm_input_type pollMatrix[nOpt][2 * nOpt]);

/* --- Scenario generation --------------------------------------------- */

/**
 * Fill thetaScenarios[0..scen::nScen-1] with scen::nScen parameter vectors drawn
 * uniformly at random from  Z = { center + gens*ξ  :  ||ξ||inf <= 1 }.
 *
 * @param thetaScenarios [out] scen::nScen * nTheta array of scenario vectors.
 * @param center         [in]  Zonotope centre, length nTheta.
 * @param gens           [in]  Generator matrix, nTheta * nGens
 *                              (row-major); only the first nGen columns
 *                              are read.
 * @param nGen           [in]  Number of active generator columns
 *                              (= nTheta after interval-hull reduction;
 *                              may be larger for the initial zonotope).
 */
void generateScenarios(theta_type       thetaScenarios[scen::nScen][nUnc],
                       const theta_type center        [nUnc],
                       const theta_type gens          [nUnc][nGens]);

/* --- MADS main loop --------------------------------------------------- */

/** Run mads::iter iterations and return the optimal input sequence. */
void MADSARX(norm_input_type uOpt[nOpt], 
            const norm_input_type uInit[nUKnown], 
            const norm_output_type yInit[na], 
            const norm_output_type yref, 
            const arx_coeff_type arxCoeff[scen::nScen+1][nTheta],
            const arx_coeff_type arxOffset[scen::nScen+1]);

/** Evaluate all 2*nOpt poll candidates; update the best feasible point
 *  via the progressive barrier strategy. startOnly: evaluate only
 *  pollMatrix column 0 (MADSARX's starting point) into bestCost, and
 *  return - see MADSARX.cpp. */
void progressiveBarrierPollingArx(cost_type bestCost[2], 
                                    norm_input_type bestPoint[nOpt], 
                                    const norm_output_type yPast[na], 
                                    const norm_input_type uPast[nUKnown], 
                                    const norm_output_type yref, 
                                    const norm_input_type pollMatrix[nOpt][2 * nOpt], 
                                    mesh_exp_type frameExp[nOpt], 
                                    const arx_coeff_type arxCoeff[scen::nScen+1][nTheta],
                                    const arx_coeff_type arxOffset[scen::nScen+1],
                                    const bool startOnly);

/* --- Pseudo-random generation (three overloads) ----------------------- */
/** Random number in [-1, 1] */
rand_type pseudoRandArx();

/** nGens random coefficients in [-1, 1] for zonotope scenario sampling. */
void pseudoRandArx(rand_type coeffs[nGens]);

/* --- Test-bench support (never called by the synthesized design) ------ */
/** Controller state (zonotope, I/O histories, warm start) and its random
 *  generator back to their power-on values - one call each per new
 *  simulation run, so runs are independent (see testMain.cpp). */
void resetControllerState();
void pseudoRandReset();

/* --- Constraint violation --------------------------------------------- */

/** Add to acc the constraint violation of one predicted output yCurr (box and rate
 *  constraints): costFunctionArx accumulates it into cost[1], the
 *  progressive-barrier violation term. */
void addConstraintViolation(cost_type &acc, const norm_output_type yCurr, const norm_output_type yPast);

/* --- ADC / DAC conversions -------------------------------------------- */
#ifdef CONVERSIONS_MODE
digital_output_type ADConvertY(const double       yAn);
double          DAConvertU(const digital_input_type  uDig);
#endif

/* Conversion functions to/from type used in controller */
norm_output_type dig2ctrlY(const digital_output_type yDig);
digital_input_type ctrlU2dig(const norm_input_type uCtrl);
norm_input_type dig2ctrlU(const digital_input_type uDig);

/* --- Passive learning (PL mode only) ---------------------------------- */
#if CTRL_MODE == CTRL_MODE_PL || CTRL_MODE == CTRL_MODE_AL

/**
 * Intersect the current parameter zonotope with the measurement strip
 *   S(k) = { theta : |y(k) - phi(k)^T theta| <= epsilon }
 * where phi(k) = [y(k-1),...,y(k-na), u(k-nd),...]^T is the ARX regressor.
 *
 * The algorithm used here preserves the number of generator columns, so
 * the output zonotope has the same shape as the input (no reduction 
 * step is required).
 *
 * Inputs:
 *   yCurr         - current measurement y(k)
 *   yPast         - output history  [y(k-1), ..., y(k-na)]
 *   uSamplesIn    - input  history  [u(k-1), ..., u(k-nb-nd+1)]
 *   phi           - regressor restricted to the nUnc uncertain
 *                   parameters; stripCenter already has the certain
 *                   parameters' known contribution removed (controller.cpp)
 *   oldCenter     - current zonotope centre  (length nUnc)
 *   oldGens       - current generator matrix (nUnc * nGens);
 *                   only the first nGen columns are read
 *   nGen          - number of active generator columns
 *
 * Outputs:
 *   newCenter     - updated zonotope centre  (length nUnc)
 *   newGens       - updated generator matrix (nUnc * nGens);
 *                   exactly nGen columns are written (same as input)
 *
 * Returns true when the strip misses the zonotope (empty intersection):
 * the update is then skipped and newCenter/newGens are the old zonotope.
 */
bool boundStripZonotopeIntersectionNew(const strip_center_type stripCenter, 
                                    const phi_type phi[nUnc],
                                    const norm_noise_type stripRadius,
                                    const zono_type oldCenter[nUnc],
                                    const zono_type oldGens[nUnc][nGens], 
                                    zono_type newCenter[nUnc], 
                                    zono_type newGens[nUnc][nGens]);

#ifndef __SYNTHESIS__
/* Test bench only (__SYNTHESIS__ is defined by Vitis HLS during synthesis,
 * not in C simulation): true when this call's strip missed the zonotope and
 * the update was skipped (controller.cpp). */
/* true when this call skipped the update because of ADC clipping. */
extern bool plClipSkip;
extern bool plStripEmpty;
/* the last call's strip, physical units: |plStripY - plStripPhi'theta| <= plStripEps
 * over the nUnc uncertain parameters (controller.cpp) */
extern double plStripPhi[nUnc];
extern double plStripY;
extern double plStripEps;
#endif
#endif  /* CTRL_MODE == CTRL_MODE_PL */
// Zonotope volume computation
vol_type zonotopeVolume(const zono_type G[nUnc][nGens]);

// (Generators) matrix determinant computation
det_type matDet(const zono_type M[nUnc][nUnc]);

