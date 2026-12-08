/*
 * Model1_ai.h
 *
 *  Created on: 13 Oct 2026
 *      Author: Dave
 */

#ifndef MODEL1_AI_H
#define MODEL1_AI_H

#include <stdint.h>
#include "model1_features.h"

#define MODEL1_CLASS_COUNT 4U

typedef struct
{
    int8_t raw_output[MODEL1_CLASS_COUNT];

    float probability[MODEL1_CLASS_COUNT];

    uint8_t class_index;

    float confidence;

} Model1_AI_Result;


/*
 * Initialize ST AI runtime + generated Model 1.
 *
 * Returns:
 *  0 = success
 * <0 = error
 */
int Model1_AI_Init(void);


/*
 * Run one inference.
 *
 * input must contain exactly 112 INT8 values.
 */
int Model1_AI_Run(
    const int8_t input[MODEL1_FEATURE_COUNT],
    Model1_AI_Result *result
);

int Model1_AI_GoldenTest(void);
/*
 * Convert class index to behavior name.
 */
const char *Model1_AI_ClassName(
    uint8_t class_index
);


#endif
