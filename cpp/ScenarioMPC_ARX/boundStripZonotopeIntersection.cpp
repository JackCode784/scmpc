/**
 * @file  boundStripZonotopeIntersection.cpp
 * @brief Zonotope-strip intersection functions for bounded-error PL/AL.
 *
 * TWO FUNCTIONS
 * -------------
 * boundStripZonotopeIntersection()
 *   Original algorithm (lambda-optimal, Combastel 2003 / Bravo 2006 II).
 *   Produces a zonotope with nTheta+1 generator columns from one with nTheta.
 *   Kept for reference and regression testing.
 *
 * boundStripZonotopeIntersectionNew()
 *   Volume-minimising algorithm (Bravo et al. 2006, Algorithm 1).
 *   Preserves the generator count nGens; selects the generator to align with
 *   the strip normal by exhaustive search over nGens candidates, keeping the
 *   candidate that minimises the new zonotope volume.
 *
 * STRIP REPRESENTATION
 * ---------------------
 * The strip  S = { theta : |h'theta - y| <= nrmlz::eps }  is represented by two offsets:
 *   offset[0] = y + nrmlz::eps   (upper bound of  h'theta)
 *   offset[1] = nrmlz::eps - y   (upper bound of -h'theta, i.e. negative of lower bound)
 *
 * Given a zonotope Z = { c + Gξ : ‖ξ‖∞ ≤ 1 }, the support of Z along ±h is:
 *   supOffset[0] =  h'c + sum_j |h'g_j|   (max of  h'theta over Z)
 *   supOffset[1] = -h'c + sum_j |h'g_j|   (max of -h'theta over Z)
 *
 * The tight strip is the intersection of S with the projection of Z:
 *   tightOffset[i] = min(offset[i], supOffset[i])
 *
 * From the tight offsets, the tight strip centre and radius are:
 *   tsc = (tightOffset[0] - tightOffset[1]) / 2
 *   tsr = (tightOffset[0] + tightOffset[1]) / 2
 *
 * BRAVO ALGORITHM (new function)
 * --------------------------------
 * For each candidate generator index s = 0…nGens-1 with h'g_s != 0:
 *   1. New selected generator:  g_s^new = (tsr / h'g_s) * g_s
 *   2. Other generators:        g_j^new = g_j - (h'g_j / h'g_s) * g_s,  j != s
 *   3. New centre:              c^new   = c + (tsc - h'c) / h'g_s * g_s
 *   4. Compute volume of the candidate zonotope.
 * Keep the candidate with the smallest volume.
 * If no candidate improves on the original, return the original unchanged.
 * If the strip misses the zonotope (tsr < 0), skip the update (see the guard).
 *
 * STRIP HALF-WIDTH: nrmlz::eps, NOT the noise amplitude SIGMA_UNNORM
 * ------------------------------------
 * The bounded-error guarantee (theta* stays in the zonotope) needs
 * |y(k) - phi(k)'theta*| <= eps at every step: eps bounds the whole
 * equation error, which is larger than the noise amplitude SIGMA_UNNORM
 * when the noise is on the sensor (setup.h, EPS_UNNORM). Too small an eps
 * can exclude theta*.
 */

#include "setup.h"

#if CTRL_MODE == CTRL_MODE_PL || CTRL_MODE == CTRL_MODE_AL
/* ======================================================================
 * boundStripZonotopeIntersection  (original algorithm)
 *
 * Bounds the intersection of a strip and a zonotope with another zonotope,
 * the size of which is optimized with an analytic formula for a lambda parameter
 *
 *  THERE IS ONE DIVISION HERE!!!
   ====================================================================== */
// void boundStripZonotopeIntersection(const output_type stripCenter, 
//                                     const output_type yPast[na], 
//                                     const input_type uSamples[nb + nd - 1], 
//                                     const zono_type oldCenter[nTheta],
//                                     const zono_type oldGens[nTheta][nTheta], 
//                                     zono_type newCenter[nTheta], 
//                                     zono_type newGens[nTheta][nTheta + 1])
// {
//     // Lambda computation
//     alg_type lambda[nTheta];
//     alg_type tmp[nTheta][nTheta];
//     alg_type div = (alg_type)nrmlz::sigma * (alg_type)nrmlz::sigma;

//     for (int i = 0; i < nTheta; i++)
//     {
//         // newCenter[i] = oldCenter[i]; // useful afterwards
//         lambda[i] = 0;

//         for (int j = 0; j < nTheta; j++)
//         {
//             tmp[i][j] = 0;
//             for (int k = 0; k < nTheta; k++)
//                 tmp[i][j] += (alg_type)(oldGens[i][k] * oldGens[j][k]);
//         }

//         for (int j = 0; j < nTheta; j++)
//         {
//             // From most recent to oldest sample
//             lambda[i] += tmp[i][j] * 
//                         ((j < na) ? (alg_type)yPast[j] 
//                                 : (alg_type)uSamples[j - na + nd - 1]);
//         }
//     }

//     for (int i = 0; i < nTheta; i++)
//     {
//         div += ((i < na) ? (alg_type)yPast[i] : (alg_type)uSamples[i - na + nd - 1]) * lambda[i];
//     }

//     for (int i = 0; i < nTheta; i++) 
//         lambda[i] /= div;

//     /* New center */
//     alg_type term = stripCenter;
//     for (int i = 0; i < nTheta; i++)
//     {
//         term -= ((i < na) ? (alg_type)yPast[i] : (alg_type)uSamples[i - na + nd - 1]) * (alg_type)oldCenter[i];
//     }

//     for (int i = 0; i < nTheta; i++)
//         newCenter[i] = (zono_type)(lambda[i] * term) + oldCenter[i];
        
//     /* New generators */
//     for (int i = 0; i < nTheta; i++)
//     {
//         newGens[i][nTheta] = (zono_type)(lambda[i] * (alg_type)nrmlz::sigma);

//         for (int j = 0; j < nTheta; j++)
//         {
//             newGens[i][j] = 0; // preparation for upcoming for loop
//             tmp[i][j] = (i == j) ? (alg_type)1 : (alg_type)0;
//             tmp[i][j] -= lambda[i] * 
//                         ((j < na) ? (alg_type)yPast[j] : (alg_type)uSamples[j - na + nd - 1]);
//         }

//         for (int j = 0; j < nTheta; j++)
//         {
//             for (int k = 0; k < nTheta; k++)
//             {
//                 newGens[i][j] += (zono_type)(tmp[i][k] * (alg_type)oldGens[k][j]);
//             }
//         }
//     }
// }

/* 
    New Bravo et al. 2006 algorithm for zonotope update.
    Check for DIVISIONS, since they are costly on
    resource-constrained hardware like FPGAs/microcontrollers.
*/
constexpr bool FAST_STRIP_UPDATE = (nGens == nUnc);

/*
 * Ratios of the update for the candidate generator s (ratio_type, types.h):
 *   r[j] = p_j/p_s  (j != s),   r[s] = tsr/p_s,   rc = (tsc - cproj)/p_s,
 * with p = phi'G, ps = p_s, dc = tsc - cproj. They are bounded (|r[j]| <= 1,
 * |r[s]| < 1, |rc| <= nGens), whatever |p_s| is, so each is one division
 * straight into the narrow ratio_type: no reciprocal 1/p_s, whose range
 * would be unbounded. Every dividend is bounded by sum_j |p_j| and is
 * exact in support_strip_offset_type. An ap_fixed quotient keeps the
 * dividend's fractional bits (23 + s here, see types.h; 22 kept), which
 * is why no dividend is an int (1 / gproj gave an integer).
 */
static void stripRatios(const proj_type gproj[nGens], const int s,
                        const tight_strip_radius_type tsr,
                        const support_strip_offset_type dc,
                        ratio_type r[nGens], ratio_type &rc)
{
    const proj_type ps = gproj[s];
    support_strip_offset_type num[nGens + 1];
    for(int j = 0; j < nGens; j++)
    {
        #ifdef PRAGMAS
        #pragma HLS UNROLL
        #endif
        num[j] = (j == s) ? support_strip_offset_type(tsr) : support_strip_offset_type(gproj[j]);
    }
    num[nGens] = dc;

    ratio_type q[nGens + 1];
    for(int k = 0; k <= nGens; k++)
    {
        #ifdef PRAGMAS
        /* One divider reused nGens + 1 times: a divider is a long chain
         * of adders (LUTs, many cycles), and this runs once per call. */
        #pragma HLS PIPELINE off
        #endif
        q[k] = ratio_type(num[k] / ps);
    }
    for(int j = 0; j < nGens; j++)
    {
        #ifdef PRAGMAS
        #pragma HLS UNROLL
        #endif
        r[j] = q[j];
    }
    rc = q[nGens];
}

bool boundStripZonotopeIntersectionNew(const strip_center_type stripCenter, 
                                    const phi_type phi[nUnc],
                                    const norm_noise_type stripRadius,
                                    const zono_type oldCenter[nUnc],
                                    const zono_type oldGens[nUnc][nGens], 
                                    zono_type newCenter[nUnc], 
                                    zono_type newGens[nUnc][nGens])
{
    /* ------------------------------------------------------------------
    * Step 1 — Assemble the regressor vector phi = [yPast | uSamples]
    * ------------------------------------------------------------------ */
   
   /* Normal strip generation */
    output_strip_offset_type stripOffset[2] = {stripCenter + stripRadius, stripRadius - stripCenter};
    
    /* Support strip for current zonotope */
    proj_type cproj = 0;
    for(int i = 0; i < nUnc; i++) 
    {
        #ifdef PRAGMAS
        #pragma HLS UNROLL
        #endif
        cproj += phi[i] * oldCenter[i];
    }

    proj_type gproj[nGens];
    support_strip_offset_type supStripOffset[2] = {0, 0};
    
    for(int i = 0; i < nGens; i++)
    {
        #ifdef PRAGMAS
        #pragma HLS UNROLL
        #endif
        gproj[i] = 0;
        for(int j = 0; j < nUnc; j++) 
        {
            #ifdef PRAGMAS
            #pragma HLS UNROLL
            #endif
            gproj[i] += phi[j] * oldGens[j][i];
        }

        supStripOffset[0] += (gproj[i] < 0) ? support_strip_offset_type(-gproj[i]) : support_strip_offset_type(gproj[i]);
    }
    supStripOffset[1] = supStripOffset[0] - cproj;
    supStripOffset[0] += cproj;
    
    /* Tight strip */
    tight_strip_offset_type tightStripOffset[2] = {
        (stripOffset[0] < supStripOffset[0]) ? tight_strip_offset_type(stripOffset[0]) : tight_strip_offset_type(supStripOffset[0]),
        (stripOffset[1] < supStripOffset[1]) ? tight_strip_offset_type(stripOffset[1]) : tight_strip_offset_type(supStripOffset[1])
    };
    tight_strip_center_type tsc = tightStripOffset[0] - tightStripOffset[1];
    tight_strip_radius_type tsr = tightStripOffset[0] + tightStripOffset[1];
    #ifdef FIXED
    tsc = tsc >> 1;
    tsr = tsr >> 1;
    #else
    tsc /= 2;
    tsr /= 2;
    #endif

    /*
     * Empty-intersection guard. tsr < 0 means the strip and the zonotope's
     * support strip do not overlap: no theta in Z_k satisfies the
     * measurement. That cannot happen if theta* is in Z_0 and
     * |y - phi'theta*| <= eps at every step (Z_k is an outer bound of the
     * feasible set, so theta* is in S_k and Z_k): an empty intersection
     * proves that one of these assumptions failed at some step (theta*
     * outside Z_0, eps too small, ADC clipping, fixed-point rounding). The
     * update would then place the new zonotope in the gap between the two,
     * outside both, and theta* would be lost for the rest of the run (Z_k
     * only shrinks). Skipping it discards this one measurement: Z_k stays
     * an outer bound of the feasible set of every other measurement.
     * The test is on the exact sum of the tight offsets (2*tsr before
     * rounding). tsr = 0 (a strip that touches Z, or eps = 0) is not empty.
     */
    const bool stripEmpty = (tightStripOffset[0] + tightStripOffset[1]) < 0;

    /* Search over generator candidates, only if the strip meets Z_k: an
     * empty strip leaves changed = 0, so Z_k is kept (below). */
    int changed = 0;
    if(!stripEmpty)
    {
        if(FAST_STRIP_UPDATE)
        {
            proj_type maxGproj = 0;
            int genId = -1;
            for(int i = 0; i < nGens; i++) 
            {
                proj_type absGproj = gproj[i] < 0 ? proj_type(-gproj[i]) : proj_type(gproj[i]);
                if(absGproj > maxGproj)
                {
                    maxGproj = absGproj;
                    genId = i;
                }
            }

            /* A smaller volume zonotope exists (PROJ_MIN: setup.h; 0 in float) */
            changed = (tsr < maxGproj && maxGproj >= PROJ_MIN) ? 1 : 0;

            if(changed)
            {
                ratio_type r[nGens], rc;
                #ifdef PRAGMAS
                #pragma HLS ARRAY_PARTITION variable=r complete dim=1
                #endif
                stripRatios(gproj, genId, tsr, support_strip_offset_type(tsc - cproj), r, rc);

                for(int i = 0; i < nUnc; i++)
                {
                    #ifdef PRAGMAS
                    #pragma HLS UNROLL
                    #endif
                    /* c' = c + rc g_s;  g'_s = r_s g_s;  g'_j = g_j - r_j g_s */
                    newCenter[i] = oldCenter[i] + rc * oldGens[i][genId];

                    for(int j = 0; j < nGens; j++) 
                    {                    
                        #ifdef PRAGMAS
                        #pragma HLS UNROLL
                        #endif
                        newGens[i][j] = (j == genId) ? 
                                        zono_type(r[j] * oldGens[i][j]) :
                                        zono_type(oldGens[i][j] - r[j] * oldGens[i][genId]);
                    }
                }
            }
        }
        else
        {
            vol_type bestVol = zonotopeVolume(oldGens);
            zono_type tmpGens[nUnc][nGens];

            for(int genId = 0; genId < nGens; genId++)
            {
                #ifdef PRAGMAS
                /*
                * Deliberately not pipelined - this is the third link in the same
                * chain that produced the II Violation reported from CTRL_MODE_PL
                * synthesis (see matDet's and zonotopeVolume's comments in
                * volumeZonotope.cpp). This loop body computes a division
                * (stripRatios) and, when gproj[genId] != 0, calls
                * zonotopeVolume() - itself now honestly multi-cycle - up to
                * nGens times. A bare PIPELINE here (target II=1) cannot be met
                * by a body containing a division and a many-cycle function
                * call; the achieved II would be bounded below by
                * zonotopeVolume's own latency regardless of what was requested,
                * exactly the mismatch HLS was warning about. This function runs
                * once per controller() call in PL/AL mode, not in a hot loop, so
                * there is nothing to gain from insisting on it.
                */
                #endif

                if(gproj[genId] != 0 && (gproj[genId] < 0 ? proj_type(-gproj[genId]) : gproj[genId]) >= PROJ_MIN)   /* PROJ_MIN: setup.h */
                {
                    ratio_type r[nGens], rc;
                    stripRatios(gproj, genId, tsr, support_strip_offset_type(tsc - cproj), r, rc);
                    for(int i = 0; i < nUnc; i++)
                    {
                        #ifdef PRAGMAS
                        #pragma HLS UNROLL
                        #endif
                        for(int j = 0; j < nGens; j++) 
                        {                    
                            #ifdef PRAGMAS
                            #pragma HLS UNROLL
                            #endif
                            tmpGens[i][j] = (j == genId) ? 
                                            zono_type(r[j] * oldGens[i][j]) :
                                            zono_type(oldGens[i][j] - r[j] * oldGens[i][genId]);
                        }
                    }
                    vol_type tmpVol = zonotopeVolume(tmpGens);

                    // Change best zonotope if volume is smaller
                    if(tmpVol < bestVol)
                    {
                        changed = 1;
                        bestVol = tmpVol;
                        for(int i = 0; i < nUnc; i++)
                        {
                            #ifdef PRAGMAS
                            #pragma HLS UNROLL
                            #endif
                            newCenter[i] = oldCenter[i] + rc * oldGens[i][genId];

                            for(int j = 0; j < nGens; j++) 
                            {
                                #ifdef PRAGMAS
                                #pragma HLS UNROLL
                                #endif
                                newGens[i][j] = tmpGens[i][j];
                            }
                        }
                    }
                }        
            }
        }
    }
    
    if(!changed)
    {
        for(int i = 0; i < nUnc; i++)
        {
            #ifdef PRAGMAS
            #pragma HLS UNROLL
            #endif
            newCenter[i] = oldCenter[i];
            for(int j = 0; j < nGens; j++) 
            {
                #ifdef PRAGMAS
                #pragma HLS UNROLL
                #endif
                newGens[i][j] = oldGens[i][j];
            }
        }
    }
    return stripEmpty;
}

#endif