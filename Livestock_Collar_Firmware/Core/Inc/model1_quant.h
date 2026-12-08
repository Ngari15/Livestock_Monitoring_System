/*
 * model1_quant.h
 *
 *  Created on: 13 Oct 2026
 *      Author: Dave
 */

#ifndef MODEL1_QUANT_H
#define MODEL1_QUANT_H

#include <stdint.h>
#include "model1_features.h"

#define MODEL1_INPUT_SCALE       0.07996874302625656f
#define MODEL1_INPUT_ZERO_POINT  (-27)

#define MODEL1_OUTPUT_SCALE      0.00390625f
#define MODEL1_OUTPUT_ZERO_POINT (-128)

void Model1_QuantizeInput(
    const float input[MODEL1_FEATURE_COUNT],
    int8_t output[MODEL1_FEATURE_COUNT]
);

float Model1_DequantizeOutput(
    int8_t value
);

#endif
