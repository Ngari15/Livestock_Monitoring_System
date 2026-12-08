/*
 * model1_features.c
 *
 *  Created on: 13 Oct 2026
 *      Author: Dave
 */

#include "model1_features.h"

#include <math.h>
#include <string.h>


#define MODEL1_PI 3.14159265358979323846f

/*
 * Number of one-sided DFT / periodogram bins.
 *
 * N = 50
 *
 * bins:
 * 0 ... 25
 *
 * frequencies:
 * 0.0 ... 5.0 Hz
 */
#define MODEL1_PSD_BINS ((MODEL1_WINDOW_SIZE / 2U) + 1U)


/* ============================================================
 * Helper: finite-safe value
 * ============================================================ */

static float safe_value(float x)
{
    if(isfinite(x))
    {
        return x;
    }

    return 0.0f;
}


/* ============================================================
 * Helper: copy and sort 50 values
 *
 * Used only for median.
 *
 * N=50 is tiny, so insertion sort is perfectly adequate.
 * ============================================================ */

static float calculate_median(
    const float *x
)
{
    float values[MODEL1_WINDOW_SIZE];

    memcpy(
        values,
        x,
        sizeof(values)
    );


    for(uint32_t i = 1;
        i < MODEL1_WINDOW_SIZE;
        i++)
    {
        float key = values[i];

        int32_t j =
            (int32_t)i - 1;


        while(
            (j >= 0)
            &&
            (values[j] > key)
        )
        {
            values[j + 1] =
                values[j];

            j--;
        }


        values[j + 1] =
            key;
    }


    /*
     * Python:
     *
     * np.median()
     *
     * For 50 samples:
     *
     * average elements 24 and 25
     */
    return
        0.5f *
        (
            values[24]
            +
            values[25]
        );
}


/* ============================================================
 * Calculate SciPy-equivalent periodogram
 *
 * Python notebook:
 *
 * frequencies, psd =
 *     scipy.signal.periodogram(
 *         x,
 *         fs=10
 *     )
 *
 * SciPy defaults:
 *
 * window   = boxcar
 * detrend  = constant
 * scaling  = density
 * onesided = True
 *
 * For N=50 and fs=10:
 *
 * frequency spacing:
 *
 * 10 / 50 = 0.2 Hz
 *
 * output bins:
 *
 * 0, 0.2, 0.4 ... 5.0 Hz
 * ============================================================ */

static void calculate_periodogram(
    const float *x,
    float mean,
    float *psd
)
{
    const float fs =
        (float)MODEL1_SAMPLE_RATE_HZ;

    const float N =
        (float)MODEL1_WINDOW_SIZE;


    /*
     * One-sided DFT.
     *
     * We calculate only bins:
     *
     * k = 0 ... 25
     *
     * To avoid thousands of sin/cos calls,
     * sine/cosine values are advanced recursively.
     */
    for(uint32_t k = 0;
        k < MODEL1_PSD_BINS;
        k++)
    {
        float re = 0.0f;
        float im = 0.0f;


        float angle_step =
            2.0f
            *
            MODEL1_PI
            *
            (float)k
            /
            N;


        float cos_step =
            cosf(angle_step);

        float sin_step =
            sinf(angle_step);


        /*
         * n = 0:
         *
         * cos(0) = 1
         * sin(0) = 0
         */
        float cos_n = 1.0f;
        float sin_n = 0.0f;


        for(uint32_t n = 0;
            n < MODEL1_WINDOW_SIZE;
            n++)
        {
            /*
             * SciPy detrend='constant':
             *
             * subtract signal mean before FFT.
             */
            float centered =
                x[n] - mean;


            re +=
                centered * cos_n;

            im -=
                centered * sin_n;


            /*
             * Rotate to angle for next sample.
             */
            float next_cos =
                cos_n * cos_step
                -
                sin_n * sin_step;


            float next_sin =
                sin_n * cos_step
                +
                cos_n * sin_step;


            cos_n = next_cos;
            sin_n = next_sin;
        }


        /*
         * scipy periodogram density scaling
         *
         * boxcar window:
         *
         * sum(window^2) = N
         *
         * PSD =
         *
         * |FFT|^2 / (fs * N)
         */
        float power =
            (
                re * re
                +
                im * im
            )
            /
            (
                fs * N
            );


        /*
         * One-sided spectrum.
         *
         * Double positive-frequency bins except:
         *
         * k = 0       → DC
         * k = N / 2   → Nyquist = 5 Hz
         */
        if(
            (k > 0U)
            &&
            (k < (MODEL1_WINDOW_SIZE / 2U))
        )
        {
            power *= 2.0f;
        }


        psd[k] =
            safe_value(power);
    }
}


/* ============================================================
 * Extract the exact 14 features for one signal
 *
 * Notebook order:
 *
 * 0  mean
 * 1  median
 * 2  std
 * 3  zero_crossing_rate
 * 4  peak_to_peak
 * 5  sum
 * 6  absolute_sum
 * 7  rms
 * 8  aav
 * 9  skew
 * 10 kurtosis
 * 11 dominant_frequency
 * 12 dominant_psd
 * 13 average_psd
 * ============================================================ */

static void extract_signal_features(
    const float *x,
    float *out
)
{
    float sum = 0.0f;
    float absolute_sum = 0.0f;

    float minimum =
        x[0];

    float maximum =
        x[0];


    /*
     * --------------------------------------------------------
     * Mean, sum, absolute sum, min, max
     * --------------------------------------------------------
     */

    for(uint32_t i = 0;
        i < MODEL1_WINDOW_SIZE;
        i++)
    {
        float v = x[i];


        sum += v;

        absolute_sum +=
            fabsf(v);


        if(v < minimum)
        {
            minimum = v;
        }


        if(v > maximum)
        {
            maximum = v;
        }
    }


    float mean =
        sum
        /
        (float)MODEL1_WINDOW_SIZE;


    /*
     * --------------------------------------------------------
     * Variance / std / RMS
     *
     * Python:
     *
     * np.std(x)
     *
     * ddof = 0
     *
     * therefore population standard deviation.
     * --------------------------------------------------------
     */

    float moment2 = 0.0f;
    float moment3 = 0.0f;
    float moment4 = 0.0f;

    float square_sum = 0.0f;


    for(uint32_t i = 0;
        i < MODEL1_WINDOW_SIZE;
        i++)
    {
        float v =
            x[i];

        float d =
            v - mean;


        float d2 =
            d * d;


        moment2 += d2;

        moment3 +=
            d2 * d;

        moment4 +=
            d2 * d2;


        square_sum +=
            v * v;
    }


    moment2 /=
        (float)MODEL1_WINDOW_SIZE;

    moment3 /=
        (float)MODEL1_WINDOW_SIZE;

    moment4 /=
        (float)MODEL1_WINDOW_SIZE;


    float std =
        sqrtf(
            moment2
        );


    float rms =
        sqrtf(
            square_sum
            /
            (float)MODEL1_WINDOW_SIZE
        );


    /*
     * --------------------------------------------------------
     * Zero crossing rate
     *
     * Python:
     *
     * centered = x - mean
     *
     * crossings =
     * np.sum(
     *   np.diff(
     *     np.signbit(centered)
     *   ) != 0
     * )
     *
     * crossings / 49
     * --------------------------------------------------------
     */

    uint32_t crossings = 0U;


    float previous =
        x[0] - mean;


    uint8_t previous_negative =
        (previous < 0.0f)
        ? 1U
        : 0U;


    for(uint32_t i = 1;
        i < MODEL1_WINDOW_SIZE;
        i++)
    {
        float centered =
            x[i] - mean;


        uint8_t negative =
            (centered < 0.0f)
            ? 1U
            : 0U;


        if(
            negative
            !=
            previous_negative
        )
        {
            crossings++;
        }


        previous_negative =
            negative;
    }


    float zcr =
        (float)crossings
        /
        (float)(MODEL1_WINDOW_SIZE - 1U);


    /*
     * --------------------------------------------------------
     * AAV
     *
     * Python:
     *
     * np.mean(
     *   np.abs(
     *     np.diff(x)
     *   )
     * )
     *
     * exactly 49 differences.
     * --------------------------------------------------------
     */

    float aav_sum =
        0.0f;


    for(uint32_t i = 1;
        i < MODEL1_WINDOW_SIZE;
        i++)
    {
        aav_sum +=
            fabsf(
                x[i]
                -
                x[i - 1U]
            );
    }


    float aav =
        aav_sum
        /
        (float)(MODEL1_WINDOW_SIZE - 1U);


    /*
     * --------------------------------------------------------
     * Skew
     *
     * scipy.stats.skew default:
     *
     * bias=True
     *
     * skew =
     *
     * m3 / m2^(3/2)
     *
     * Constant signal produces NaN in SciPy,
     * and notebook replaces NaN with 0.
     * --------------------------------------------------------
     */

    float skew_value =
        0.0f;


    /*
     * Kurtosis
     *
     * scipy.stats.kurtosis default:
     *
     * fisher=True
     * bias=True
     *
     * kurtosis =
     *
     * m4 / m2² - 3
     */
    float kurtosis_value =
        0.0f;


    if(moment2 > 1e-20f)
    {
        skew_value =
            moment3
            /
            (
                moment2
                *
                sqrtf(moment2)
            );


        kurtosis_value =
            (
                moment4
                /
                (
                    moment2
                    *
                    moment2
                )
            )
            -
            3.0f;
    }


    skew_value =
        safe_value(
            skew_value
        );


    kurtosis_value =
        safe_value(
            kurtosis_value
        );


    /*
     * --------------------------------------------------------
     * Periodogram
     * --------------------------------------------------------
     */

    float psd[MODEL1_PSD_BINS];


    calculate_periodogram(
        x,
        mean,
        psd
    );


    /*
     * Python:
     *
     * idx =
     * argmax(psd[1:]) + 1
     *
     * DC bin k=0 is deliberately ignored.
     */
    uint32_t dominant_index =
        1U;


    float dominant_psd =
        psd[1];


    for(uint32_t k = 2;
        k < MODEL1_PSD_BINS;
        k++)
    {
        if(
            psd[k]
            >
            dominant_psd
        )
        {
            dominant_psd =
                psd[k];

            dominant_index =
                k;
        }
    }


    /*
     * Frequency resolution:
     *
     * fs / N
     *
     * = 10 / 50
     *
     * = 0.2 Hz
     */
    float dominant_frequency =
        (
            (float)dominant_index
            *
            (float)MODEL1_SAMPLE_RATE_HZ
        )
        /
        (float)MODEL1_WINDOW_SIZE;


    float psd_sum =
        0.0f;


    for(uint32_t k = 0;
        k < MODEL1_PSD_BINS;
        k++)
    {
        psd_sum +=
            psd[k];
    }


    float average_psd =
        psd_sum
        /
        (float)MODEL1_PSD_BINS;


    /*
     * --------------------------------------------------------
     * Assemble EXACT notebook feature order.
     * --------------------------------------------------------
     */

    out[0] =
        safe_value(mean);

    out[1] =
        safe_value(
            calculate_median(x)
        );

    out[2] =
        safe_value(std);

    out[3] =
        safe_value(zcr);

    out[4] =
        safe_value(
            maximum - minimum
        );

    out[5] =
        safe_value(sum);

    out[6] =
        safe_value(
            absolute_sum
        );

    out[7] =
        safe_value(rms);

    out[8] =
        safe_value(aav);

    out[9] =
        skew_value;

    out[10] =
        kurtosis_value;

    out[11] =
        safe_value(
            dominant_frequency
        );

    out[12] =
        safe_value(
            dominant_psd
        );

    out[13] =
        safe_value(
            average_psd
        );
}


/* ============================================================
 * MODEL1_Extract112Features
 *
 * Exact signal order from notebook:
 *
 * 1 acc_x
 * 2 acc_y
 * 3 acc_z
 * 4 acc_mag
 * 5 gyro_x
 * 6 gyro_y
 * 7 gyro_z
 * 8 gyro_mag
 *
 * Each contributes 14 features.
 * ============================================================ */

void Model1_Extract112Features(
    const float ax[MODEL1_WINDOW_SIZE],
    const float ay[MODEL1_WINDOW_SIZE],
    const float az[MODEL1_WINDOW_SIZE],

    const float gx[MODEL1_WINDOW_SIZE],
    const float gy[MODEL1_WINDOW_SIZE],
    const float gz[MODEL1_WINDOW_SIZE],

    float features[MODEL1_FEATURE_COUNT]
)
{
    float acc_mag[
        MODEL1_WINDOW_SIZE
    ];


    float gyro_mag[
        MODEL1_WINDOW_SIZE
    ];


    /*
     * Build magnitude channels exactly as:
     *
     * np.linalg.norm(
     *     [x,y,z],
     *     axis=1
     * )
     */
    for(uint32_t i = 0;
        i < MODEL1_WINDOW_SIZE;
        i++)
    {
        acc_mag[i] =
            sqrtf(
                ax[i] * ax[i]
                +
                ay[i] * ay[i]
                +
                az[i] * az[i]
            );


        gyro_mag[i] =
            sqrtf(
                gx[i] * gx[i]
                +
                gy[i] * gy[i]
                +
                gz[i] * gz[i]
            );
    }


    /*
     * 0 - 13
     */
    extract_signal_features(
        ax,
        &features[0]
    );


    /*
     * 14 - 27
     */
    extract_signal_features(
        ay,
        &features[14]
    );


    /*
     * 28 - 41
     */
    extract_signal_features(
        az,
        &features[28]
    );


    /*
     * 42 - 55
     */
    extract_signal_features(
        acc_mag,
        &features[42]
    );


    /*
     * 56 - 69
     */
    extract_signal_features(
        gx,
        &features[56]
    );


    /*
     * 70 - 83
     */
    extract_signal_features(
        gy,
        &features[70]
    );


    /*
     * 84 - 97
     */
    extract_signal_features(
        gz,
        &features[84]
    );


    /*
     * 98 - 111
     */
    extract_signal_features(
        gyro_mag,
        &features[98]
    );
}
