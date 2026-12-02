#include "setup.h"
#include <cmath>

#ifdef CONVERSIONS_MODE
/*
*	Each of these convert an input/output sample to digital or analog
*/
digital_output_type ADConvertY(const double yAn)
{
	double yDig = std::nearbyint(dig::yADCGain * yAn + dig::yBias);   /* rounded once, into the code type */
	#ifndef FIXED
	/* Emulate DAC saturation when using floating point */
	yDig = (yDig < dig::codeMin) ? dig::codeMin : 
	(yDig > dig::codeMax) ? dig::codeMax : yDig;
	#endif

	#ifdef DEBUG_PRINT
	float yDig_f = double(digital_output_type(yDig));
	#endif

	return digital_output_type(yDig);
}

double DAConvertU(const digital_input_type uDig)
{
	double uAn = (double(uDig) - dig::uBias) * dig::uDACGain;
	
	#ifdef DEBUG_PRINT
	float UDigf = double(uDig);
	#endif

	return uAn;
}
#endif

/* Convert digital output sample to output type used in controller */
norm_output_type dig2ctrlY(const digital_output_type yDig)
{
	#ifdef PRAGMAS
	/* Single multiply-add, called once per controller() call: inlining
	 * removes the function-call RTL boundary (and its own tiny FSM)
	 * so the operation merges into whatever schedule surrounds the call. */
	#pragma HLS INLINE
	#endif
	norm_output_type yCtrl = conv::yConvCoeff*yDig + conv::yConvOffset;

	#ifdef DEBUG_PRINT
	float yDig_f = double(yDig);
	float yConvCoeff_f = double(conv::yConvCoeff);
	float yConvOffset_f = double(conv::yConvOffset);
	float yCtrl_f = double(yCtrl);
	#endif
	
	return yCtrl;
}

/* Convert input sample used in controller to digital */
digital_input_type ctrlU2dig(const norm_input_type uCtrl)
{
	#ifdef PRAGMAS
	#pragma HLS INLINE
	#endif
	digital_input_type uDig = conv::uConvCoeff*uCtrl + conv::uConvOffset;
	#if !defined(FIXED) && defined(CONVERSIONS_MODE)
	/* Emulate ADC saturation when using floating point. dig::codeMin/dig::codeMax
	 * only exist under CONVERSIONS_MODE (setup.h); without it,
	 * digital_input_type == input_type (types.h) and there is no ADC
	 * code to saturate - the old #ifndef FIXED alone made "FIXED off +
	 * CONVERSIONS_MODE off" (pure floating-point, no ADC/DAC modelling)
	 * fail to compile with "dig::codeMin was not declared in this scope". */
	uDig = (uDig < dig::codeMin) ? dig::codeMin :
			(uDig > dig::codeMax) ? dig::codeMax :
			uDig;
	#endif

	#ifdef DEBUG_PRINT
	float uConvCoeff_f = (conv::uConvCoeff);
	float uCtrl_f = double(uCtrl);
	float uConvOffset_f = double(conv::uConvOffset);
	float uDig_f = double(uDig);
	#endif

	return uDig;
}


// /** The following functions normalize (denormalize) output (input) samples
//  * They're used iff NRMLZ is defined.
//  */
// norm_output_type normalizeY(output_type yAn)
// {
// 	norm_output_type yNorm = nrmlz::yNormGain * yAn + nrmlz::yNormOffset;
// 	return yNorm;
// }

// input_type denormalizeU(norm_input_type uNorm)
// {
// 	input_type uAn = (uNorm - nrmlz::uNormOffset) * nrmlz::uNormGainInverse;
// 	return uAn;
// }

/* Not used on field, only for debugging */
// output_type DAConvertY(const digital_output_type yDig)
// {
// 	//  	#ifdef FIXED
// 	//  	float YDACGainf = dig::yDACGain.to_float();
// 	//  	float yDigf = yDig.to_float();
// 	//  	float YBiasf = dig::yBias.to_float();
// 	//  #endif
// 	output_type yAn = (yDig - dig::yBias) * dig::yDACGain;
// 	return yAn;
// }

// /* Not used on field, only for debugging */
// digital_input_type ADConvertU(const input_type uAn)
// {
// 	// 	#ifdef FIXED
// 	// 	float UADCGainf = dig::uADCGain.to_float();
// 	// 	float uAnf = uAn.to_float();
// 	// 	float UBiasf = float(dig::uBias);
// 	// #endif
// 	digital_input_type uDig = dig::uADCGain * uAn + dig::uBias;
// 	return uDig;
// }
