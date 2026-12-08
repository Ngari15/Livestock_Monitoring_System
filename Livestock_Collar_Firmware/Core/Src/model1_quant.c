/*
 * model1_quant.c
 *
 *  Created on: 13 Oct 2026
 *      Author: Dave
 */

#include "model1_quant.h"

#include <math.h>


void Model1_QuantizeInput(
    const float input[MODEL1_FEATURE_COUNT],
    int8_t output[MODEL1_FEATURE_COUNT]
)
{
    for(uint32_t i = 0;
        i < MODEL1_FEATURE_COUNT;
        i++)
    {
        float qf =
            input[i]
            /
            MODEL1_INPUT_SCALE;


        int32_t q =
            (int32_t)roundf(qf)
            +
            MODEL1_INPUT_ZERO_POINT;


        if(q > 127)
        {
            q = 127;
        }


        if(q < -128)
        {
            q = -128;
        }


        output[i] =
            (int8_t)q;
    }
}


float Model1_DequantizeOutput(
    int8_t value
)
{
    return
        (
            (float)value
            -
            (float)MODEL1_OUTPUT_ZERO_POINT
        )
        *
        MODEL1_OUTPUT_SCALE;
}
