/* Header file for pendulum system */
#ifndef SYSTEM_TESTBENCH_PASS
constexpr int   na    = 2;
constexpr int   nb    = 1;
constexpr int   nd    = 2;
constexpr int   nGens = 2;   /* the zonotope is a parallelogram in (theta2, theta3): theta1 = 2 is certain */
constexpr int   nTheta = na + nb;

/** None of these quantities are in the controller's 
 * datapath, so they can all be double - these are used 
 * to compute constants in setup.h */
constexpr double UMINPHYS = -3;
constexpr double UMAXPHYS = 3;
constexpr double YMINPHYS = -0.9;
constexpr double YMAXPHYS = 0.9;
constexpr double UMIN = UMINPHYS;
constexpr double UMAX = UMAXPHYS;
constexpr double YMIN = YMINPHYS;
constexpr double YMAX = YMAXPHYS;
constexpr double DELTAY = 10e-3;
constexpr double SIGMA_UNNORM = 2.2e-4;  /* [rad] sensor noise bound: half an ADC LSB (1.8/4095/2), below the quantization error and far below DELTAY */
constexpr bool   SENSOR_NOISE = true;   // noise adds to the measured angle only (the nonlinear plant): strip half-width sigma*(1+sum|a_i|), setup.h

constexpr double Ts = 10e-3;    // Sampling time [s]; the ARX coefficients below depend on it

/* ----------------------------------------------------------------------
   Physical parameters: the single source of the model and of the plants
   ----------------------------------------------------------------------
   The ARX model is the forward-Euler discretization (step Ts) of the
   linearized pendulum thetaddot = g/l*theta + u/(m*l^2):
     y(k) = 2*y(k-1) + (-1 + Ts^2*g/l)*y(k-2) + Ts^2/(m*l^2)*u(k-2),
   so theta(l, m) = [2, -1 + Ts^2*g/l, Ts^2/(m*l^2)]. The true l, m are
   PEND_L0*(1 +- PEND_REL_UNC) and PEND_M0*(1 +- PEND_REL_UNC); the test
   bench draws its plants in the same box (testbench section below).
   PEND_L0 = 0.9 m, PEND_M0 = 0.2 kg are the pendulum's nominal values (the
   corners theta(0.72, 0.16), theta(1.08, 0.24) were in the old commented
   thetas). The former hand-written thetaNominalInit
   {2, -0.998821001683502, 0.000751434382693} mapped to l = 0.832, m = 0.192:
   it was not theta(l0, m0), so plants drawn around it were off-centre.
   ---------------------------------------------------------------------- */
constexpr double PEND_G       = 9.81;                  /* [m/s^2] */
constexpr double PEND_L0      = 0.9;                   /* [m]  nominal length */
constexpr double PEND_M0      = 0.2;                   /* [kg] nominal mass   */
constexpr double PEND_REL_UNC = 0.5;                   /* l, m in nominal*(1 +- r) */

/*
 * Initial zonotope Z0: the minimum-area parallelogram that contains the set
 * S of every theta the l, m box above can produce (S is curved, so Z0 is
 * larger: 1.32 times S's convex hull at r = 0.2, a ratio that depends on r
 * = PEND_REL_UNC only; a numerical search over parallelograms found none
 * smaller, r = 0.2 and 0.5). With p = 1/l in [p1, p2] and w = Ts^2/m in
 * [alpha, beta] (the constants below):
 *   theta2 = -1 + Ts^2*g*p    (affine in p: work in the plane (p, theta3))
 *   theta3 = w*p^2,  S = {(p, w*p^2): p in [p1, p2], w in [alpha, beta]}
 * Four lines that enclose S:
 *   - vertical sides p = p1, p = p2;
 *   - top: the chord of beta*p^2, slope s = beta*(p1+p2), above S by
 *     convexity;
 *   - bottom: the highest line of slope s that stays below alpha*p^2 on
 *     [p1, p2]. It touches where alpha*p^2 - s*p is smallest; its
 *     derivative 2*alpha*p - s <= 2*alpha*p2 - s = -r*s < 0 (alpha/beta =
 *     p1/p2 = (1-r)/(1+r)), so the minimum is at p2: the line through
 *     (p2, alpha*p2^2).
 * Vertices (slanted lines x vertical lines): V1 = (p1, beta*p1^2),
 * V2 = (p2, beta*p2^2), V3 = (p2, alpha*p2^2), V4 = (p1, below V1).
 * V1, V2, V3 are the images of (l, m) = (1.2 l0, 0.8 m0), (0.8 l0, 0.8 m0),
 * (0.8 l0, 1.2 m0). In zonotope form, then p -> theta2 (generators take
 * only the factor Ts^2*g):
 *   c  = (V1 + V3)/2 = [-1 + Ts^2*g*(p1+p2)/2, (beta*p1^2 + alpha*p2^2)/2]
 *   ga = (V2 - V1)/2 = [Ts^2*g*(p2-p1)/2, beta*(p2^2-p1^2)/2]   (top side)
 *   gb = (V2 - V3)/2 = [0, (beta-alpha)*p2^2/2]                 (right side)
 * theta1 = 2 for every l, m: its row of G is zero, so it is a certain
 * parameter (setup.h, UNC_MAP).
 */
constexpr double PEND_P1    = 1.0 / ((1.0 + PEND_REL_UNC) * PEND_L0);   /* p = 1/l, smallest [1/m] */
constexpr double PEND_P2    = 1.0 / ((1.0 - PEND_REL_UNC) * PEND_L0);   /* p = 1/l, largest  [1/m] */
constexpr double PEND_ALPHA = Ts * Ts / ((1.0 + PEND_REL_UNC) * PEND_M0); /* w = Ts^2/m, smallest */
constexpr double PEND_BETA  = Ts * Ts / ((1.0 - PEND_REL_UNC) * PEND_M0); /* w = Ts^2/m, largest  */
static_assert(nGens == 2, "generatorsInit below lists two columns.");

/* c = midpoint of the diagonal V1 V3 = (p1, beta*p1^2), (p2, alpha*p2^2), p mapped to theta2 */
constexpr double thetaNominalInit[nTheta] = {
    2.0,
    -1.0 + Ts * Ts * PEND_G * (PEND_P1 + PEND_P2) / 2.0,
    (PEND_BETA * PEND_P1 * PEND_P1 + PEND_ALPHA * PEND_P2 * PEND_P2) / 2.0};
/* columns: ga = half the top side (V2 - V1)/2, gb = half the vertical side (V2 - V3)/2 */
constexpr double generatorsInit[nTheta][nGens] = {
    {0.0, 0.0},
    {Ts * Ts * PEND_G * (PEND_P2 - PEND_P1) / 2.0, 0.0},
    {PEND_BETA * (PEND_P2 * PEND_P2 - PEND_P1 * PEND_P1) / 2.0, (PEND_BETA - PEND_ALPHA) * PEND_P2 * PEND_P2 / 2.0}};
/* Fixed true plant (testbench_settings::randomTruePlant false): the nominal
 * pendulum, theta(PEND_L0, PEND_M0). Not the zonotope centre: the map is
 * nonlinear, so the centre is not the image of the nominal l, m. */
constexpr double thetaTrueInit[nTheta] = {2.0, -1.0 + Ts * Ts * PEND_G / PEND_L0, Ts * Ts / (PEND_M0 * PEND_L0 * PEND_L0)};
constexpr double yHistInit[na] = {-0.78, -0.78};
constexpr double uHistInit[nb+nd-1] = {0, 0};

#ifdef FIXED
/* ======================================================================
   Fixed-point types (the ones that depend on the system; the others are
   in types.h). Sized for NRMLZ (with or without CONVERSIONS_MODE),
   CTRL_MODE_SCMPC - see the notes below.
   ====================================================================== */
#ifndef NRMLZ
#error "SYSTEM_INVERTED_PENDULUM in FIXED needs NRMLZ: unnormalized, b = 7.5e-4 next to a1 = 2 would need ~25-bit parameters everywhere."
#endif
/* Physical angle. Used only without CONVERSIONS_MODE, as the controller's
 * port type (digital_output_type, types.h): FIXED requires NRMLZ here, so it
 * is never an internal type, and with CONVERSIONS_MODE nothing uses it (the
 * test bench logs in double). Without the ADC nothing clamps the measured
 * angle to +-0.9 rad, and a run that violates the constraints sends larger
 * ones: +-4 rad covers a fall past +-pi. 15 fractional bits (3.1e-5 rad) are
 * finer than one ADC step (1.8/4095 = 4.4e-4 rad). */
typedef ap_fixed<WORD_LENGTH,3,AP_RND_CONV,AP_SAT> output_type;   // [-4, 4) rad
/* Physical torque: SIGNED (the buck converters' input_type is unsigned). */
typedef ap_fixed<WORD_LENGTH,3,AP_RND_CONV,AP_SAT> input_type;    // [-4, 4) for [-3, 3]
typedef ap_fixed<WORD_LENGTH,0> noise_type;                       // SIGMA_UNNORM = 2.2e-4
/*
 * Strip/normalization constants (setup.h's computeStripCoeffs), here:
 *   myInvDmDg = [0, 7.27e-4, 1.28e-2]          qmyInvDmDg = 0
 *   myInvDmc0 = [2, -0.998547, 3.66e-3]       qmyInvDmc0 = 0
 * (+-50 % l, m; setup.h asserts that each fits its type)
 * (offsets are 0: the ranges are symmetric). The pendulum's uncertainty is
 * tiny next to its coefficients - a2 = -0.998821 sits only 1.2e-3 from the
 * marginally stable -1 - so these need far more fractional bits than the
 * buck converters': the buck types (20/19 fractional bits) would carry
 * myInvDmDg[1] at 0.25% and a2 at ~1e-6, i.e. ~0.1% of that margin.
 * Constants only, rounded once at initialization: AP_RND_CONV/AP_SAT cost no
 * hardware and keep the error within 1/2 LSB (AP_TRN: 1 LSB, biased).
 */
typedef ap_ufixed<25,-6,AP_RND_CONV,AP_SAT> strip_coeff_type;      // myInvDmDg <= 0.0128 < 2^-6, 31 fractional bits
typedef ap_ufixed<25,-6,AP_RND_CONV,AP_SAT> strip_q_coeff_type;    // qmyInvDmDg (0 here)
typedef ap_fixed<25,3,AP_RND_CONV,AP_SAT> strip_coeff_c0_type;     // myInvDmc0: 2.0 needs 3 integer bits; 22 fractional bits (2.4e-7)
typedef ap_ufixed<21,0,AP_RND_CONV,AP_SAT> strip_q_coeff_c0_type;  // qmyInvDmc0 (0 here)
/*
 * The passive-learning types in types.h (phi_type, proj_type, ...) serve
 * every system: their integer bits shrink by STRIP_LOG2_SCALE (6 here,
 * computed from Z0 in system_configs.h), so the pendulum's regressor
 * (|phi| <= 0.0128) uses all their bits, as the buck converters' does.
 */
#ifndef CONVERSIONS_MODE
/* Normalization gains 2/(YMAXPHYS-YMINPHYS) and (UMAXPHYS-UMINPHYS)/2
 * (the buck types hold 0.2 and 0.5 and cannot hold these). */
typedef ap_ufixed<WORD_LENGTH,1> dig2ctrl_type;  // yNormGain = 1.1111
typedef ap_ufixed<WORD_LENGTH,2> ctrl2dig_type;  // uNormGainInverse = 3
#endif
/* Input weight weightR in normalized units.
 * FIXED multiplies by it (costFunctionArx), like floating point does. */
typedef ap_ufixed<WORD_LENGTH,3> input_weight_type; /* weightR = 2^log2R */
/* Cost accumulator: measured up to ~1600 over 20 random runs (float,
 * scenarios on; weights 16) - the buck's 9 integer bits (max 512) would
 * saturate it and make MADS candidates indistinguishable. 12 integer bits
 * (max 4096), 20 fractional. */
typedef ap_ufixed<32, 12, AP_RND_CONV, AP_SAT>  cost_type;
#endif /* FIXED */
#else /* SYSTEM_MODEL_DONE */
/* ----------------------------------------------------------------------
   Inverted pendulum: thetaddot = g/l*sin(theta) + u/(m*l^2), y = theta.
   ----------------------------------------------------------------------
   The controller's ARX model is the forward-Euler discretization, with
   step Ts, of the LINEARIZED equation (sin(theta) ~ theta):
     y(k) = 2*y(k-1) + (-1 + Ts^2*g/l)*y(k-2) + Ts^2/(m*l^2)*u(k-2)
   i.e. theta = [2, -1 + Ts^2*g/l, Ts^2/(m*l^2)] (na=2, nb=1, nd=2). The
   model section above derives the controller's Z0 from PEND_L0, PEND_M0,
   PEND_REL_UNC; the plants below use the same constants (single source).

   A random true plant draws l and m uniformly in nominal*(1 +- PEND_REL_UNC);
   with PLANT_MODEL == PLANT_MODEL_PHYSICS its output comes from the non linear model
   with those l, m.

   The nonlinear equation is integrated with PENDULUM_EULER_SUBSTEPS
   forward-Euler sub-steps per sample, input held constant over the
   sample (zero-order hold). Besides sin(theta), this differs from the ARX
   model in a second, smaller way: fine integration lets u(k-1) already
   affect y(k), which the one-step Euler model (nd = 2) cannot represent -
   a genuine model mismatch the robust controller has to absorb.
   ---------------------------------------------------------------------- */
constexpr int    PENDULUM_EULER_SUBSTEPS = 100;

static_assert(na == 2 && nb == 1 && nd == 2,
    "plant.h's pendulum map assumes the ARX structure na=2, nb=1, nd=2.");

struct PendulumPlant : ArxPlant {double l, m, x[2]; };

inline void pendulumThetaFromPhys(double l, double m, double theta[nTheta])
{
    theta[0] = 2.0;
    theta[1] = -1.0 + Ts * Ts * PEND_G / l;
    theta[2] = Ts * Ts / (m * l * l);
}

inline void plantSampleTrue(PendulumPlant &p, TbRng &rng, bool random)
{
    if (random)
    {
        p.l = PEND_L0 * (1.0 + PEND_REL_UNC * rng.uniform());
        p.m = PEND_M0 * (1.0 + PEND_REL_UNC * rng.uniform());
        pendulumThetaFromPhys(p.l, p.m, p.theta);
    }
    else
    {
        /* the nominal pendulum; p.theta = thetaTrueInit */
        p.l = PEND_L0;
        p.m = PEND_M0;
        pendulumThetaFromPhys(p.l, p.m, p.theta);
    }
}

inline void plantReset(PendulumPlant &p)
{
    plantReset(static_cast<ArxPlant&>(p));
    /* State consistent with the output history: angle y(-1), velocity
     * from the last two samples. */
    p.x[0] = yHistInit[0];
    p.x[1] = (yHistInit[0] - yHistInit[1]) / Ts;
    p.uEarly = uHistInit[0];
    p.fEarly = 0.0;
}

inline double plantNextOutput(PendulumPlant &p)
{
    const double h = Ts / PENDULUM_EULER_SUBSTEPS;
    /* Zero-order hold of uEarly for the first fEarly, then uLate
     * of the interval (controller latency, testbench_settings::computeDelayFraction) */
    const int nEarly = int(std::lround(p.fEarly * PENDULUM_EULER_SUBSTEPS));
    for (int s = 0; s < PENDULUM_EULER_SUBSTEPS; s++)
    {
        const double uHold = (s < nEarly) ? p.uEarly : p.uLate;
        const double angle = p.x[0], vel = p.x[1];
        p.x[0] = angle + h * vel;
        p.x[1] = vel + h * (PEND_G / p.l * std::sin(angle) + uHold / (p.m * p.l * p.l));
    }
    return p.x[0];
}

inline void plantPrintParams(const PendulumPlant &p, FILE *f, bool header)
{
    if (header) { for (int i = 0; i < nTheta; i++) fprintf(f, " theta%d", i + 1); fprintf(f, " l m"); }
    else        { for (int i = 0; i < nTheta; i++) fprintf(f, " %.12g", p.theta[i]); fprintf(f, " %.6g %.6g", p.l, p.m); }
}

#if PLANT_MODEL == PLANT_MODEL_PHYSICS
using Plant = PendulumPlant;
#define PLANT_TAG "nl"
#endif
#endif