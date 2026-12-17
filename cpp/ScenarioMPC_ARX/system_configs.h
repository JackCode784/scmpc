/**
 * @file  system_configs.h
 * @brief System registry: system ids, the active system's file, its types.
 *
 * System registry (one file per system in systems/)
 * ---------------------------------------------------
 *  SYSTEM_SIMPLE            (id 0)  na=2, nb=1, nd=2  original non-CMPLSYS ARX       system_simple.h
 *  SYSTEM_BENCHMARK         (id 1)  na=2, nb=2, nd=1  benchmark ARX (selectSys.m)     system_benchmark.h
 *  SYSTEM_MILANO            (id 2)  na=3, nb=3, nd=1  original CMPLSYS (BESS)         system_milano.h
 *  SYSTEM_BUCK              (id 3)  na=2, nb=1, nd=2  buck power converter            system_buck.h
 *  SYSTEM_BUCK_LOSS         (id 4)  na=2, nb=1, nd=2  buck with loss resistance       system_buck.h
 *  SYSTEM_BUCK_ALBERTO      (id 5)  na=2, nb=1, nd=2  buck, 0-100 V output            system_alberto.h
 *  SYSTEM_GAIN_DEMO         (id 6)  na=1, nb=1, nd=2  "is scenario MPC worth it" demo system_gain_demo.h
 *  SYSTEM_INVERTED_PENDULUM (id 7)  na=2, nb=1, nd=2  inverted pendulum               system_pendulum.h
 *
 * WHAT EVERY SYSTEM FILE DEFINES - the controller's MODEL of the system,
 * compiled into the hardware (the true plant is test-bench code, plant.h):
 *
 *   Dimensions (constexpr int)
 *     na, nb, nd, nGens, nTheta = na + nb
 *
 *   Physical constants (constexpr double), checked below
 *     UMINPHYS, UMAXPHYS, YMINPHYS, YMAXPHYS
 *                    range of the converters and of the normalization
 *     UMIN, UMAX, YMIN, YMAX
 *                    box constraints, inside the ranges above
 *     DELTAY         rate constraint |y(k) - y(k-1)| <= DELTAY. A system
 *                    without a rate limit sets the whole output range
 *                    YMAXPHYS - YMINPHYS: a larger step would leave
 *                    [YMINPHYS, YMAXPHYS] anyway.
 *     SIGMA_UNNORM   bound of the output noise |n(k)| (the test bench's noise amplitude)
 *     SENSOR_NOISE   (constexpr bool) where the noise enters, which sets the PL
 *                    strip half-width EPS_UNNORM (setup.h): false = equation
 *                    error (eps = SIGMA_UNNORM), true = on the measured output
 *                    only (eps = SIGMA_UNNORM*(1 + sum|a_i|))
 *     Ts             sampling time [s]: the one the ARX model was
 *                    discretized at; logged in the output files
 *
 *   Initial zonotope and initial conditions (constexpr double), physical units
 *     thetaNominalInit  initial zonotope centre c0           (nTheta)
 *     generatorsInit    initial zonotope generators G        (nTheta x nGens)
 *                         A parameter known EXACTLY gets an all-zero row:
 *                         it is then left out of the zonotope, which only
 *                         spans the nUnc uncertain parameters (setup.h,
 *                         UNC_MAP), and enters predictions as its
 *                         thetaNominalInit value.
 *     thetaTrueInit     true plant parameters (test bench only)
 *     yHistInit         initial output samples y(-1), ..., y(-na)
 *     uHistInit         initial input samples, nb+nd-1 values
 *   With NRMLZ, controller.cpp's initControllerState() derives the
 *   normalized zonotope and samples from these at static-initialization
 *   time; without NRMLZ it copies them unchanged.
 *
 *   Fixed-point types (#ifdef FIXED): the ones whose range depends on the
 *     system (see types.h). A system without them is floating point only,
 *     and its file stops a FIXED build with #error.
 *
 * A system file includes nothing: it only uses ACTIVE_SYSTEM, the mode
 * flags (FIXED, NRMLZ, CONVERSIONS_MODE: setup.h), <ap_fixed.h> and
 * WORD_LENGTH (below).
 */

#pragma once

/* ======================================================================
   System identifiers - plain integers so they work in #if expressions.
   ======================================================================
   In an #if, an identifier that is not (yet) a macro evaluates to 0, so
   if these ids were defined after a file that tests
   "#if ACTIVE_SYSTEM == SYSTEM_...", every such comparison would read
   0 == 0 and be true for EVERY system - which is how SYSTEM_BUCK_ALBERTO
   once got SYSTEM_BUCK_LOSS's output_type, whose +-16 range saturates its
   YMAXPHYS = 100 and YMAX = 85 in FIXED builds.
   ====================================================================== */
#define SYSTEM_SIMPLE     0
#define SYSTEM_BENCHMARK  1
#define SYSTEM_MILANO     2
#define SYSTEM_BUCK       3
#define SYSTEM_BUCK_LOSS  4
#define SYSTEM_BUCK_ALBERTO  5
#define SYSTEM_GAIN_DEMO  6
#define SYSTEM_INVERTED_PENDULUM  7

#ifdef FIXED
#include <ap_fixed.h>
/** Word length of most fixed-point types (system files and types.h). */
constexpr int WORD_LENGTH = 18;
#endif

/* ======================================================================
   The active system. Its file comes BEFORE types.h: types.h's aliases
   (norm_output_type without NRMLZ, ...) refer to the system's types.
   ====================================================================== */
#if ACTIVE_SYSTEM == SYSTEM_SIMPLE
#define SYSTEM_FILE "systems/system_simple.h"
#define ACTIVE_SYS_TAG "simple"
#elif ACTIVE_SYSTEM == SYSTEM_BENCHMARK
#define SYSTEM_FILE "systems/system_benchmark.h"
#define ACTIVE_SYS_TAG "benchmark"
#elif ACTIVE_SYSTEM == SYSTEM_MILANO
#define SYSTEM_FILE "systems/system_milano.h"
#define ACTIVE_SYS_TAG "milano"
#elif ACTIVE_SYSTEM == SYSTEM_BUCK
#define SYSTEM_FILE "systems/system_buck.h"
#define ACTIVE_SYS_TAG "buck"
#elif ACTIVE_SYSTEM == SYSTEM_BUCK_LOSS
#define SYSTEM_FILE "systems/system_buck.h"
#define ACTIVE_SYS_TAG "buckloss"
#elif ACTIVE_SYSTEM == SYSTEM_BUCK_ALBERTO
#define SYSTEM_FILE "systems/system_alberto.h"
#define ACTIVE_SYS_TAG "alberto"
#elif ACTIVE_SYSTEM == SYSTEM_GAIN_DEMO
#define SYSTEM_FILE "systems/system_gain_demo.h"
#define ACTIVE_SYS_TAG "demo"
#elif ACTIVE_SYSTEM == SYSTEM_INVERTED_PENDULUM
#define SYSTEM_FILE "systems/system_pendulum.h"
#define ACTIVE_SYS_TAG "pendulum"
#else
#error "Unrecognized ACTIVE_SYSTEM."
#endif

#include SYSTEM_FILE

/* ======================================================================
   Constants derived from the system file, needed by types.h
   ======================================================================
   constexpr double only (no fixed-point type exists yet): the uncertain
   parameters (UNC_MAP, nUnc), the interval hull of Z0 (DgInit), the
   normalization gains and the PL strip scale. setup.h uses them too.
   ====================================================================== */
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
    /* offsets before rounding (setup.h rounds them into the normalized types) */
    constexpr double yNormOffsetExact = (yNormMinPhys*YMAXPHYS - yNormMaxPhys*YMINPHYS) / (YMAXPHYS - YMINPHYS);
    constexpr double uNormOffsetExact = (uNormMinPhys*UMAXPHYS - uNormMaxPhys*UMINPHYS) / (UMAXPHYS - UMINPHYS);
}

/* ======================================================================
   PL STRIP SCALE  STRIP_LOG2_SCALE = s
   ======================================================================
   Goal: one definition of the fixed-point strip types (types.h) for every
   system. The strip |sc - phi' theta_n| <= eps (controller.cpp, normalized
   zonotope coordinates theta_n) has
     phi_i = yNormGain * Dg_i * x_i     (x_i the physical sample),
   the change of the normalized output when theta_n,i sweeps its initial
   range: a property of the system (at most 0.0128 for the pendulum, 0.3
   for buck_loss), which normalization bounds but does not make O(1).
   - s is the largest integer with phiMax * 2^s < 1, where
       phiMax = max_i yNormGain * Dg_i * max|x_i|
     over the physical ranges [YMINPHYS, YMAXPHYS], [UMINPHYS, UMAXPHYS]
     (the ADC/DAC codes cannot leave them): a bound, not a measurement.
   - types.h gives every strip quantity (phi, eps, sc +- eps, phi'c,
     phi'g, tight strip) s fewer integer bits than its range in units of
     phiMax would need: |phi| < 2^-s, so phi_type is ap_fixed<25, 1 - s>.
     The stored bits are those of phi * 2^s in ap_fixed<25, 1>: all 25
     carry information for every system. Nothing is multiplied by 2^s.
   - Without NRMLZ, s = 0 (the strip is in physical units, sized per system).
   Computed here, before types.h, from constexpr doubles only.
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

#include "types.h"

/* ======================================================================
   Consistency of the system's constants (all constexpr double)
   ====================================================================== */
static_assert(nTheta == na + nb, "nTheta must be na + nb.");
static_assert(UMINPHYS < UMAXPHYS && YMINPHYS < YMAXPHYS,
    "Empty physical range: need UMINPHYS < UMAXPHYS and YMINPHYS < YMAXPHYS.");
static_assert(UMINPHYS <= UMIN && UMIN < UMAX && UMAX <= UMAXPHYS,
    "Input constraints must lie inside the physical range: UMINPHYS <= UMIN < UMAX <= UMAXPHYS.");
static_assert(YMINPHYS <= YMIN && YMIN < YMAX && YMAX <= YMAXPHYS,
    "Output constraints must lie inside the physical range: YMINPHYS <= YMIN < YMAX <= YMAXPHYS.");
static_assert(DELTAY > 0.0, "The rate constraint DELTAY must be positive.");
static_assert(SIGMA_UNNORM >= 0.0, "The noise bound SIGMA_UNNORM must be non-negative.");
static_assert(Ts > 0.0, "The sampling time Ts must be positive.");
