/*
 * model1_scaler.h
 *
 *  Created on: 13 Oct 2026
 *      Author: Dave
 */

#ifndef MODEL1_SCALER_H
#define MODEL1_SCALER_H

#include "model1_features.h"

void Model1_ScaleFeatures(
    const float input[MODEL1_FEATURE_COUNT],
    float output[MODEL1_FEATURE_COUNT]
);

#endif
