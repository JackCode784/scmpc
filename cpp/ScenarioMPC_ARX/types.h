/**
 * @file  types.h
 * @brief System-independent data types for SCMPC on an ARX system.
 *
 * Two compilation targets are supported:
 *
 *  Software (FIXED not defined)
 *    Standard C++ types (int, double, ...) for PC-side simulation and
 *    debugging.  Using double keeps quantisation errors negligible so
 *    that software vs. hardware differences can be attributed solely
 *    to fixed-point effects.
 *
 *  Hardware (FIXED defined)
 *    Xilinx ap_fixed<> types for Vitis HLS synthesis.
 *
 * WHERE EACH FIXED-POINT TYPE IS DEFINED
 *   - In the system's file (systems/system_*.h, #ifdef FIXED): every type
 *     whose range depends on the system - the physical signals
 *     (output_type, input_type, noise_type), the strip/normalization
 *     constants (parameter magnitudes), the cost accumulator (weights,
 *     horizon), the converter gains, the input weight, and every type
 *     without NRMLZ (nothing is normalized then). A system without such a
 *     block is floating point only.
 *   - Here: the types that are the same for every system - those sized by
 *     the normalization (|x| <= 1 up to small factors), the 12-bit
 *     converter codes, and the MADS internals.
 *   system_configs.h includes the system's file BEFORE this one, so the
 *   aliases at the bottom can refer to the system's types.
 *
 * RULE: every other file must use the semantic aliases (output_type,
 * input_type, theta_type, ...) rather than raw types like double or
 * ap_fixed<18,5>.  This keeps all type choices in the type files and
 * makes the intent of every variable unambiguous at the call site.
 *
 * Do NOT put constants or function prototypes here (setup.h).
 */

#pragma once

/* ======================================================================
   Feature flags - defined externally (setup.h); do NOT edit here.
   ======================================================================
   FIXED            : ap_fixed<> types   -> Vitis HLS synthesis target
   NRMLZ            : normalized controller variables
   CONVERSIONS_MODE : 12-bit ADC/DAC codes at the controller's ports
   ====================================================================== */

#ifdef FIXED
/* ---------------------------------------------------------------------- */
/*  Vitis HLS fixed-point types, the same for every system                */
/*  (<ap_fixed.h> and WORD_LENGTH: system_configs.h)                      */
/* ---------------------------------------------------------------------- */

/** Random numbers and direction-vector coefficients for the MADS poll step. */
typedef ap_fixed<WORD_LENGTH,2,AP_TRN,AP_SAT>  rand_type;

/** Signed log2 frame and mesh exponents (small integers). 7 bits: the mesh
 * exponent is 2*frameExp for frameExp < 0, down to 2*mads::frameExpMin = -40;
 * 6 bits wrapped it (e.g. -34 -> +30) once frameExp <= -17. Range checked
 * by static_asserts in setup.h. */
typedef ap_int<7>                                 mesh_exp_type;

/** Elements of the poll-direction matrix: integers, round(H * 2^(frameExp -
 * meshExp + gamma)) as in Ravera et al., eq. 10, so that every poll point lies
 * on the mesh. AP_RND_INF rounds ties away from zero, like round() in the
 * float build. |H| <= 2^-gamma makes |direction| <= 2^(-frameExp) for
 * frameExp < 0: 19 bits hold it down to frameExp = -17; below that it
 * saturates, but every step is then smaller than half an LSB of
 * norm_input_type and rounds to 0 anyway. (It had 10 fractional bits, which
 * put the poll points off the mesh.) */
typedef ap_fixed<19,19,AP_RND_INF,AP_SAT> direction_type;

/** One poll step, direction * 2^meshExp (generatePollMatrixArx), before it is
 * added to the current point. A right shift of an ap_fixed keeps its format
 * and rounds toward -inf, so shifting direction_type itself (10 fractional
 * bits) turned every step below 2^-10 into 0 (positive direction) or -2^-10
 * (negative one): one-sided polls. This workspace keeps 20 fractional bits,
 * 4 more than norm_input_type, and the only rounding is the one into
 * norm_input_type at the addition. 20 integer bits hold any direction. */
typedef ap_fixed<40,20> poll_step_type;

/* Householder matrix entries data types in [-4,3] */
typedef ap_fixed<WORD_LENGTH,3,AP_TRN,AP_SAT> householder_type;

/** Fractional type used inside the pseudo-random number generator. */
typedef ap_ufixed<16,0>                         frac_type;

/** Unsigned 16-bit helper for intermediate products in pseudorand. */
typedef ap_uint<16>                         u16_type;

/* Data type for weightQ, weightP. FIXED applies them as
 * shifts by log2Q/log2P (costFunctionArx), so they must be powers of two.
 * 8 bits so that the value itself (e.g. 16) is held
 * and can be checked: the former ap_ufixed<3,3> wrapped 16 around to 0. */
typedef ap_ufixed<8,8> output_weight_type;

#ifdef NRMLZ
/* Normalized quantities: the same ranges for every system. */
/*
 * theta_type: the scenario models c + G xi (generateScenarios,
 * computeArxCoeffs). In SCMPC the zonotope stays Z0, whose normalized hull
 * is [-1, 1]. Passive learning moves it: Bravo's update contains strip and
 * Z_k but need not lie inside Z_k, and the normalized centre reached
 * |c| = 2.8 (buck, legacy setup, 10 x 960 steps in float), so PL needs one
 * more integer bit (15 fractional bits: 3e-5 of the initial hull).
 */
#if CTRL_MODE == CTRL_MODE_SCMPC
typedef ap_fixed<WORD_LENGTH,2,AP_RND_CONV,AP_SAT> theta_type;    // Z0's scenarios, |theta| <= 1
#else
typedef ap_fixed<WORD_LENGTH,3,AP_RND_CONV,AP_SAT> theta_type;    // PL: |theta| < 4
#endif
/*
 * zono_type: the zonotope state (thetaCenter, thetaGens) and its update.
 * The PL update shrinks the zonotope to a thin set (buck: smallest singular
 * value of the normalized generators 0.009, buck_loss 0.002 after 960
 * steps); stored in theta_type, the 1/2-LSB rounding of every update eroded
 * that thin direction until the generators became singular and theta* was
 * lost. 28 fractional bits (3.7e-9) keep it to 2e-6 of the thinnest width.
 * The scenario datapath rounds it once into theta_type (controller.cpp),
 * so this width costs nothing there.
 */
typedef ap_fixed<32,4,AP_RND_CONV,AP_SAT> zono_type;              // |c|, |g| < 8
typedef ap_fixed<WORD_LENGTH,2,AP_RND_CONV,AP_SAT> norm_output_type;
typedef ap_fixed<WORD_LENGTH,2,AP_RND_CONV,AP_SAT> norm_input_type;
/*
 * Passive-learning strip (controller.cpp, boundStripZonotopeIntersection.cpp).
 * s = STRIP_LOG2_SCALE (system_configs.h): |phi| < 2^-s by construction.
 * Every strip quantity below scales with phi, so each type has s fewer
 * integer bits than its range in units of 2^-s needs: the bits stored are
 * those of the quantity times 2^s in the type with s more integer bits,
 * whatever the system. Ranges below are in those units (times 2^s); the
 * measured ones are from 10 runs x 960 steps in float (pendulum ARX and
 * nonlinear plant, buck and buck_loss with the legacy setup, 2026-12-14),
 * s = 6 (pendulum), 2 (buck), 1 (buck_loss):
 *   |phi| < 1 (bound), |sc| <= 1.07, eps 0.0100 (buck_loss) .. 0.164 (buck),
 *   |gproj| <= 0.38, |cproj| <= 0.53, tight offsets <= 1.2,
 *   normalized centre |c| <= 2.8 (buck).
 * The fractional bits resolve the narrowest strip (buck_loss, eps = 0.0100)
 * to about 1e-5 of its width, so the rounding of the update stays far
 * below the residual margin (float: max residual 0.57 eps at theta*).
 * Widths above 18 cost only multipliers in the PL update, once per call,
 * not in the MADS/cost-function datapath.
 */
typedef ap_fixed<25,1-STRIP_LOG2_SCALE,AP_RND_CONV,AP_SAT> norm_noise_type;          // eps: 0.0100 .. 0.33
typedef ap_fixed<25,1-STRIP_LOG2_SCALE,AP_RND_CONV,AP_SAT> phi_type;                 // |phi| < 1 by the choice of s
/* Strip centre sc = (y(k) - yNormOffset) - sum_i (sample_i - offset_i)*myInvDmc0[i]
 * (controller.cpp): a small difference of O(1) terms (y(k) - 2y(k-1) + ...
 * for the pendulum), held exactly (every normalized sample has 16
 * fractional bits, every myInvDmc0 at most 24) and rounded once, in sc +- eps.
 * Not scaled by s: its partial sums are O(1). */
typedef ap_fixed<48,8,AP_RND_CONV,AP_SAT> strip_center_type;
typedef ap_fixed<26,4-STRIP_LOG2_SCALE,AP_RND_CONV,AP_SAT> output_strip_offset_type;   // sc +- eps
typedef ap_fixed<28,5-STRIP_LOG2_SCALE,AP_RND_CONV,AP_SAT> proj_type;                  // phi'c, phi'g_j (|c| <= 4, |g| <= 2)
typedef ap_fixed<36,12+STRIP_LOG2_SCALE,AP_RND_CONV,AP_SAT> proj_inv_type;  // 1/max|gproj|: PROJ_MIN (setup.h)
typedef ap_fixed<29,6-STRIP_LOG2_SCALE,AP_RND_CONV,AP_SAT> support_strip_offset_type;  // sum_j |gproj_j| +- cproj
typedef ap_fixed<29,6-STRIP_LOG2_SCALE,AP_RND_CONV,AP_SAT> tight_strip_center_type;    // (offset0 -+ offset1)/2
typedef ap_ufixed<WORD_LENGTH,3+1,AP_RND_CONV,AP_SAT> vol_type; // with normalization, it surely is smaller than 2^nTheta (max possible initial zonotope volume)
typedef ap_fixed<WORD_LENGTH,3+2,AP_RND_CONV,AP_SAT> det_type; // with normalization, it can be proven that det is in [-2^(nTheta-1),2^(nTheta-1)]
typedef ap_fixed<WORD_LENGTH,9,AP_RND_CONV,AP_SAT> elim_type; // possibly almost-singular matrix, factor variable, pivotAbs in matDet

/**
 * Effective ARX coefficients and offset in normalized I/O coordinates,
 * computed once per controller() call by computeArxCoeffs() (see
 * computeArxOutput.cpp for the derivation):
 *   coeff[i] = myInvDmDg[i]*theta[i] + myInvDmc0[i]
 *   offset   = sum_i qmyInvDmDg[i]*theta[i] + qmyInvDmc0 + yNormOffset
 * so that a prediction is just  y = offset + sum_i sample[i]*coeff[i].
 *
 * Range: |coeff[i]| <= |myInvDmc0[i]| + myInvDmDg[i]*|theta[i]|, which
 * for SYSTEM_BUCK_LOSS is at most 1.818 + 0.222*2 = 2.26 even at
 * theta_type's own +-2 limit (2.04 for |theta| <= 1, the normalized
 * zonotope's actual extent), and smaller for SYSTEM_BUCK_ALBERTO; |offset|
 * stays below 1. 3 integer bits ([-4, 4)) covers both with margin.
 * Width 25: the DSP48E1 multiplier is 25x18, so sample (18 bits) x coeff
 * (25 bits) is still ONE DSP per product, and the extra bits over 18 are
 * free precision (22 fractional bits, 6 more than norm_output_type).
 */
typedef ap_fixed<25,3,AP_RND_CONV,AP_SAT> arx_coeff_type;

/**
 * Accumulator for  offset + sum_i sample[i]*coeff[i]  in computeArxOutput.
 * Each 43-bit product (18x25) is TRUNCATED to 21 fractional bits before
 * being added - dropping low bits is free wiring, and it keeps the three
 * adders 26 bits wide instead of ~45. Worst-case truncation error is
 * nTheta*2^-21 < 1.5e-6, i.e. under 0.1 LSB of norm_output_type (2^-16);
 * the single AP_RND_CONV+AP_SAT cast to norm_output_type happens once, at
 * the end. AP_WRAP (no saturation logic) is safe here: |sample| < 2 and
 * |coeff| < 4 bound the true sum by 2*3*2.26 + 1 < 16, inside this type's
 * 5 integer bits ([-16, 16)), so no partial sum can ever wrap.
 */
typedef ap_fixed<26,5,AP_TRN,AP_WRAP> arx_acc_type;

  #ifdef CONVERSIONS_MODE
  /* Normalization + conversion products are system-independent:
   * 2/4095 (code -> normalized) and 4095/2 (normalized -> code). */
  typedef ap_ufixed<11,-9,AP_RND_CONV,AP_SAT> dig2ctrl_type; // 4.884884...e-4
  typedef ap_ufixed<12,11,AP_RND_CONV,AP_SAT> ctrl2dig_type; // 2047.5
  #endif
#endif /* NRMLZ */

#ifdef CONVERSIONS_MODE
/** Raw 12-bit ADC/DAC sample, integer range {0, ..., 4095}. */
typedef ap_ufixed<12, 12, AP_RND_CONV, AP_SAT>  digital_input_type;
typedef ap_ufixed<12, 12, AP_RND_CONV, AP_SAT>  digital_output_type;
/** conv::uConvOffset, in codes: one fractional bit holds the half-code bias
 * of a symmetric range (2047.5), which digital_input_type would round. */
typedef ap_fixed<14, 13, AP_RND_CONV, AP_SAT>   ctrl2dig_offset_type;
#endif

#else
/* ---------------------------------------------------------------------- */
/*  Floating point types for PC simulation / debugging                    */
/* ---------------------------------------------------------------------- */
typedef float        input_weight_type;
typedef float        output_weight_type;
typedef double       strip_coeff_type;
typedef double       strip_q_coeff_type;
typedef double       strip_coeff_c0_type;
typedef double       strip_q_coeff_c0_type;
typedef double       noise_type;
typedef double       output_strip_offset_type;
typedef double       proj_type;
typedef double       support_strip_offset_type;
typedef double       tight_strip_center_type;
typedef double       tight_strip_radius_type;
typedef double       vol_type;
typedef double       proj_inv_type;
typedef double       det_type;
typedef double       elim_type;
typedef double       householder_type;
typedef double       cost_type;
typedef double       rand_type;
typedef double       mesh_type;
typedef int          mesh_exp_type;
typedef int          direction_type;
typedef double       dig2ctrl_type;
typedef double       ctrl2dig_type;
typedef double       ctrl2dig_offset_type;
typedef double       phi_type;
typedef double       strip_center_type;
typedef double       output_type;
typedef double       input_type;
typedef double       theta_type;
typedef double       zono_type;
typedef double       frac_type;
typedef unsigned int u16_type;
#ifdef CONVERSIONS_MODE
typedef int          digital_input_type;   /**< ADC raw integer {0,...,4095} */
typedef int          digital_output_type;
#endif
#ifdef NRMLZ
typedef double norm_noise_type;
typedef double norm_output_type;
typedef double norm_input_type;
typedef double arx_coeff_type;
typedef double arx_acc_type;
#endif
#endif  /* FIXED */

/* ======================================================================
   Aliases, in every target
   ====================================================================== */
#ifndef CONVERSIONS_MODE
/* no conversion: the controller's ports carry the physical values */
typedef input_type   digital_input_type;
typedef output_type  digital_output_type;
#ifdef FIXED
typedef digital_input_type ctrl2dig_offset_type;
#endif
#endif

/* Coefficient of dig2ctrlU (code sent -> normalized input, conv::uBackCoeff). */
#if defined(FIXED) && defined(NRMLZ) && defined(CONVERSIONS_MODE)
/* uNormGain*uDACGain = 2/4095, the same value as yConvCoeff (both normalized
 * ranges are [-1, 1], both converters have 4095 steps). */
typedef dig2ctrl_type udig2ctrl_type;
#elif defined(FIXED)
/* Test-only fixed-point modes (not the hardware configuration): not sized,
 * wide enough for every system's uNormGain, uDACGain or their product. */
typedef ap_ufixed<40,8,AP_RND_CONV,AP_SAT> udig2ctrl_type;
#else
typedef double udig2ctrl_type;
#endif

#ifndef NRMLZ
/* no normalization: the controller works on the physical values */
typedef output_type norm_output_type;
typedef input_type norm_input_type;
typedef noise_type norm_noise_type;
typedef output_type phi_type; // output_type likely "larger" than input_type
typedef output_type strip_center_type; // output_type likely "larger" than input_type
/* Without NRMLZ the effective coefficients ARE theta and the offset is 0 */
typedef theta_type arx_coeff_type;
#ifdef FIXED
typedef theta_type zono_type;   /* the system file sizes theta_type for the physical zonotope */
#endif
#endif

typedef support_strip_offset_type tight_strip_offset_type; // conservative, intersection of output and support strip
typedef tight_strip_center_type tight_strip_radius_type; // they are sum/diff of same things

/*
 * Ratios of the PL update (boundStripZonotopeIntersection.cpp), s the
 * generator of largest |p_j| (p = phi'G):
 *   r_c = (tsc - cproj)/p_s,  r_s = tsr/p_s,  r_j = p_j/p_s  (j != s).
 * Bounds: |r_j| <= 1 (s maximizes |p_j|); |r_s| < 1 (the update runs only
 * if tsr < |p_s|); |r_c| <= nGens (tsc lies in the support strip, whose
 * half-width is sum_j |p_j| <= nGens |p_s|). Dimensionless, so the same in
 * every system and mode. 25 bits: one operand of a DSP48E1 (25 x 18), so
 * ratio * zono_type takes 2 DSPs. Integer bits: the smallest I (sign bit
 * included) with 2^(I-1) > nGens.
 */
constexpr int ratioIwidth()
{
    int I = 1;
    while (pow2(I - 1) <= double(nGens)) I++;
    return I;
}
#ifdef FIXED
typedef ap_fixed<25, ratioIwidth(), AP_RND_CONV, AP_SAT> ratio_type;
#else
typedef double ratio_type;
#endif

/*
 * fitsType<T>(v): v is inside T's range, so assigning it does not saturate
 * (setup.h's static_asserts on the strip constants). Always true for double.
 * ap_fixed<W,I> holds [-2^(I-1), 2^(I-1)), ap_ufixed<W,I> holds [0, 2^I).
 */
template<class T> struct TypeRange
{
    static constexpr bool bounded = false;
    static constexpr double lo = 0.0, hi = 0.0;
};
#ifdef FIXED
template<int W, int I, ap_q_mode Q, ap_o_mode O, int N> struct TypeRange<ap_fixed<W, I, Q, O, N>>
{
    static constexpr bool bounded = true;
    static constexpr double lo = -pow2(I - 1), hi = pow2(I - 1);
};
template<int W, int I, ap_q_mode Q, ap_o_mode O, int N> struct TypeRange<ap_ufixed<W, I, Q, O, N>>
{
    static constexpr bool bounded = true;
    static constexpr double lo = 0.0, hi = pow2(I);
};
#endif
template<class T> constexpr bool fitsType(double v)
{
    return !TypeRange<T>::bounded || (v >= TypeRange<T>::lo && v < TypeRange<T>::hi);
}

typedef norm_output_type  err_type;      // Tracking error  e(k) = y(k) - y_ref
