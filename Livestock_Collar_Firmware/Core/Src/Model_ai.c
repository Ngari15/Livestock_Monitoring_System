/*
 * Model_ai.c
 *
 * Smart Herd - Model 1 STM32 AI inference
 */

#include "model1_ai.h"

#include "network.h"
#include "stai.h"

#include <stdint.h>
#include <string.h>


/* ============================================================
 * GENERATED MODEL CONTEXT
 * ============================================================ */

STAI_NETWORK_CONTEXT_DECLARE(
    model1_network_context,
    STAI_NETWORK_CONTEXT_SIZE
)


/* ============================================================
 * ACTIVATION RAM
 *
 * Generated network requires 864 bytes.
 * ============================================================ */

STAI_ALIGNED(32)
static uint8_t model1_ai_activations[
    STAI_NETWORK_ACTIVATION_1_SIZE_BYTES
];


/*
 * ST.AI expects an array of activation-buffer pointers.
 */
static stai_ptr model1_ai_activation_ptrs[
    STAI_NETWORK_ACTIVATIONS_NUM
] =
{
    model1_ai_activations
};


/* ============================================================
 * MODEL INPUT / OUTPUT POINTERS
 * ============================================================ */

static stai_ptr model1_ai_inputs[
    STAI_NETWORK_IN_NUM
];

static stai_ptr model1_ai_outputs[
    STAI_NETWORK_OUT_NUM
];


static stai_size model1_ai_input_count = 0;
static stai_size model1_ai_output_count = 0;


/*
 * Prevent inference before successful initialization.
 */
static uint8_t model1_ai_initialized = 0U;


/* ============================================================
 * CLASS NAMES
 *
 * Frozen Model 1 class order:
 *
 * 0 = Walking
 * 1 = Grazing
 * 2 = Resting
 * 3 = Miscellaneous
 * ============================================================ */

static const char *model1_class_names[
    MODEL1_CLASS_COUNT
] =
{
    "Walking",
    "Grazing",
    "Resting",
    "Miscellaneous"
};


/* ============================================================
 * Model1_AI_ClassName
 * ============================================================ */

const char *Model1_AI_ClassName(
    uint8_t class_index
)
{
    if(class_index >= MODEL1_CLASS_COUNT)
    {
        return "Unknown";
    }

    return model1_class_names[class_index];
}


/* ============================================================
 * Model1_AI_Init
 *
 * Initialization sequence:
 *
 * 1. Initialize ST.AI runtime
 * 2. Initialize generated network context
 * 3. Supply activation RAM
 * 4. Retrieve input buffer
 * 5. Retrieve output buffer
 * ============================================================ */

int Model1_AI_Init(void)
{
    stai_return_code status;


    /* --------------------------------------------------------
     * 1. Initialize ST.AI runtime
     * -------------------------------------------------------- */

    status =
        stai_runtime_init();


    if(status != STAI_SUCCESS)
    {
        return -1;
    }


    /* --------------------------------------------------------
     * 2. Initialize generated network context
     * -------------------------------------------------------- */

    status =
        stai_network_init(
            model1_network_context
        );


    if(status != STAI_SUCCESS)
    {
        stai_runtime_deinit();

        return -2;
    }


    /* --------------------------------------------------------
     * 3. Supply activation RAM
     * -------------------------------------------------------- */

    status =
        stai_network_set_activations(
            model1_network_context,
            model1_ai_activation_ptrs,
            STAI_NETWORK_ACTIVATIONS_NUM
        );


    if(status != STAI_SUCCESS)
    {
        stai_network_deinit(
            model1_network_context
        );

        stai_runtime_deinit();

        return -3;
    }


    /* --------------------------------------------------------
     * 4. Obtain generated model input buffer
     * -------------------------------------------------------- */

    status =
        stai_network_get_inputs(
            model1_network_context,
            model1_ai_inputs,
            &model1_ai_input_count
        );


    if(
        (status != STAI_SUCCESS)
        ||
        (model1_ai_input_count != STAI_NETWORK_IN_NUM)
        ||
        (model1_ai_inputs[0] == NULL)
    )
    {
        stai_network_deinit(
            model1_network_context
        );

        stai_runtime_deinit();

        return -4;
    }


    /* --------------------------------------------------------
     * 5. Obtain generated model output buffer
     * -------------------------------------------------------- */

    status =
        stai_network_get_outputs(
            model1_network_context,
            model1_ai_outputs,
            &model1_ai_output_count
        );


    if(
        (status != STAI_SUCCESS)
        ||
        (model1_ai_output_count != STAI_NETWORK_OUT_NUM)
        ||
        (model1_ai_outputs[0] == NULL)
    )
    {
        stai_network_deinit(
            model1_network_context
        );

        stai_runtime_deinit();

        return -5;
    }


    model1_ai_initialized = 1U;


    return 0;
}


/* ============================================================
 * Model1_AI_Run
 *
 * Runs one complete INT8 inference.
 *
 * Input:
 *      112 signed INT8 values
 *
 * Output:
 *      4 signed INT8 softmax values
 * ============================================================ */

int Model1_AI_Run(
    const int8_t input[MODEL1_FEATURE_COUNT],
    Model1_AI_Result *result
)
{
    if(
        (model1_ai_initialized == 0U)
        ||
        (input == NULL)
        ||
        (result == NULL)
    )
    {
        return -1;
    }


    /* --------------------------------------------------------
     * Copy 112-byte quantized input into model-owned buffer.
     * -------------------------------------------------------- */

    memcpy(
        model1_ai_inputs[0],
        input,
        STAI_NETWORK_IN_1_SIZE_BYTES
    );


    /* --------------------------------------------------------
     * Run actual neural-network inference.
     * -------------------------------------------------------- */

    stai_return_code status =
        stai_network_run(
            model1_network_context,
            STAI_MODE_SYNC
        );


    if(status != STAI_SUCCESS)
    {
        return -2;
    }


    /* --------------------------------------------------------
     * Retrieve raw INT8 output.
     * -------------------------------------------------------- */

    int8_t *output =
        (int8_t *)model1_ai_outputs[0];


    uint8_t best_index = 0U;
    float best_probability = -1.0f;


    /*
     * Output quantization:
     *
     * scale      = 0.00390625
     * zero point = -128
     *
     * real_value =
     *      (quantized - zero_point) * scale
     */

    for(
        uint8_t i = 0U;
        i < MODEL1_CLASS_COUNT;
        i++
    )
    {
        int8_t q =
            output[i];


        result->raw_output[i] =
            q;


        float probability =
            (
                (float)q
                -
                (float)STAI_NETWORK_OUT_1_ZERO_POINT
            )
            *
            STAI_NETWORK_OUT_1_SCALE;


        result->probability[i] =
            probability;


        if(probability > best_probability)
        {
            best_probability =
                probability;

            best_index =
                i;
        }
    }


    result->class_index =
        best_index;


    result->confidence =
        best_probability;


    return 0;
}


/* ============================================================
 * Model1_AI_GoldenTest
 *
 * Tests the generated STM32 ST.AI model against the exact
 * reference result obtained using the frozen TFLite model.
 *
 * Golden TFLite output:
 *
 * Walking       = 127
 * Grazing       = -128
 * Resting       = -128
 * Miscellaneous = -128
 *
 * Expected class:
 *
 * Walking
 * ============================================================ */

int Model1_AI_GoldenTest(void)
{
    /*
     * Fixed 112-byte INT8 input used by both:
     *
     * PC TFLite test
     * STM32 ST.AI test
     */

    static const int8_t golden_input[
        MODEL1_FEATURE_COUNT
    ] =
    {
         9, -11, -59, -12,  -9, -20, -31,   1,
        -9,  -9, -60, -32, -58, -54, -53, -45,
        -1,  -8, -49, -47, -21, -27, -38, -42,
       -41, -45, -53, -46, -54, -28, -39, -15,
       -59, -14, -25,   7, -47, -41, -47, -22,
        -1, -50, -48, -33, -10, -48, -11,  -6,
       -34, -59, -40, -18, -26, -57, -51, -27,
         7, -30, -19, -28, -20, -38, -55,   7,
       -26, -28, -50,   6, -13, -52, -34, -24,
       -31, -33, -53, -60,  10,  -1, -33, -37,
       -41, -44,   5,   0,   5, -16, -38, -21,
        -5, -32,   1,   5, -13,  -3, -53, -41,
       -11, -29, -25, -23, -41, -14,  -3, -49,
       -25,  -2, -19, -39, -32, -19, -54, -33
    };


    /*
     * Exact output obtained from:
     *
     * smart_herd_model1_int8.tflite
     */

    static const int8_t expected_output[
        MODEL1_CLASS_COUNT
    ] =
    {
        127,
        -128,
        -128,
        -128
    };


    Model1_AI_Result result;


    /* --------------------------------------------------------
     * Run the fixed test vector.
     * -------------------------------------------------------- */

    int status =
        Model1_AI_Run(
            golden_input,
            &result
        );


    if(status != 0)
    {
        return -1;
    }


    /* --------------------------------------------------------
     * Require exact INT8 equality.
     * -------------------------------------------------------- */

    for(
        uint8_t i = 0U;
        i < MODEL1_CLASS_COUNT;
        i++
    )
    {
        if(
            result.raw_output[i]
            !=
            expected_output[i]
        )
        {
            return -2;
        }
    }


    return 0;
}
