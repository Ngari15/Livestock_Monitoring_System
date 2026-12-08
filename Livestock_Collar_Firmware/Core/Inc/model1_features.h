/*
 * model1_features.h
 *
 *  Created on: 13 Oct 2026
 *      Author: Dave
 */

#ifndef MODEL1_FEATURES_H
#define MODEL1_FEATURES_H

#include <stdint.h>

/*
 * Frozen Smart Herd Model 1 preprocessing configuration
 */
#define MODEL1_SAMPLE_RATE_HZ   10U
#define MODEL1_WINDOW_SIZE      50U
#define MODEL1_STRIDE           25U

#define MODEL1_SIGNAL_COUNT     8U
#define MODEL1_FEATURES_PER_SIGNAL 14U
#define MODEL1_FEATURE_COUNT    112U


/*
 * Extract the exact 112 features expected by Model 1.
 *
 * Input:
 *   50 chronological samples for each MPU9250 channel.
 *
 * Output:
 *   features[112]
 *
 * Feature order:
 *
 * acc_x  : 0   - 13
 * acc_y  : 14  - 27
 * acc_z  : 28  - 41
 * acc_mag: 42  - 55
 *
 * gyro_x : 56  - 69
 * gyro_y : 70  - 83
 * gyro_z : 84  - 97
 * gyro_mag:98  - 111
 */
void Model1_Extract112Features(
    const float ax[MODEL1_WINDOW_SIZE],
    const float ay[MODEL1_WINDOW_SIZE],
    const float az[MODEL1_WINDOW_SIZE],

    const float gx[MODEL1_WINDOW_SIZE],
    const float gy[MODEL1_WINDOW_SIZE],
    const float gz[MODEL1_WINDOW_SIZE],

    float features[MODEL1_FEATURE_COUNT]
);

#endif
