/* USER CODE BEGIN Header */

/**

  ******************************************************************************

  * @file           : main.c

  * @brief          : Smart Herd - Model 1 integration

  ******************************************************************************

  * @attention

  *

  * Copyright (c) 2026 STMicroelectronics.

  * All rights reserved.

  *

  ******************************************************************************

  */

/* USER CODE END Header */



/* Includes ------------------------------------------------------------------*/

#include "main.h"

#include "usb_device.h"

#include "usbd_cdc_if.h"

#include "mpu9250.h"

#include "ak8963.h"

#include "ds18b20.h"

#include "model1_features.h"

#include "model1_scaler.h"

#include "model1_quant.h"

#include "model1_ai.h"

#include "lora.h"



/* Private includes ----------------------------------------------------------*/

/* USER CODE BEGIN Includes */



#include <stdio.h>

#include <string.h>

#include <stdint.h>


/*

 * IMPORTANT:

 *

 * These constants come from the frozen Model 1 preprocessing artifact.

 *

 * Sampling rate  : 10 Hz

 * Window         : 50 samples = 5 seconds

 * Stride         : 25 samples = 2.5 seconds

 */


#define MODEL1_SAMPLE_PERIOD_MS     100U

#define DS18B20_CONVERSION_TIME_MS    800U

#define DS18B20_UPDATE_PERIOD_MS     3000U

/* Battery monitor: one-cell Li-ion battery, 10k/10k divider on PA0. */
#define BATTERY_ADC_VREF             3.3f
#define BATTERY_ADC_MAX              4095.0f
#define BATTERY_DIVIDER_RATIO        2.0f
#define BATTERY_ADC_SAMPLES          16U

/* USER CODE END Includes */


/* Private typedef -----------------------------------------------------------*/

/* USER CODE BEGIN PTD */



/*

 * One MPU9250 sample used by Model 1.

 *

 * Model 1 uses only:

 *

 * Ax, Ay, Az

 * Gx, Gy, Gz

 *

 * Magnetometer and AHT20 values are NOT Model 1 inputs.

 */

typedef struct

{

    float ax;

    float ay;

    float az;



    float gx;

    float gy;

    float gz;



} Model1_IMUSample;





/*

 * Circular 5-second Model 1 buffer.

 *

 * 50 samples at 10 Hz.

 */

typedef struct

{

    float ax[MODEL1_WINDOW_SIZE];

    float ay[MODEL1_WINDOW_SIZE];

    float az[MODEL1_WINDOW_SIZE];



    float gx[MODEL1_WINDOW_SIZE];

    float gy[MODEL1_WINDOW_SIZE];

    float gz[MODEL1_WINDOW_SIZE];



} Model1_Window;





/* USER CODE END PTD */





/* Private define ------------------------------------------------------------*/

/* USER CODE BEGIN PD */



/* USER CODE END PD */





/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */



/* USER CODE END PM */





/* Private variables ---------------------------------------------------------*/



I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;
ADC_HandleTypeDef hadc1;





/* USER CODE BEGIN PV */



static float model1_features[

    MODEL1_FEATURE_COUNT

];

static float model1_scaled_features[

    MODEL1_FEATURE_COUNT

];



static int8_t model1_quantized_input[

    MODEL1_FEATURE_COUNT

];

static Model1_AI_Result model1_ai_result;

/* ============================================================

 * EXISTING HARDWARE OBJECTS

 * ============================================================ */



MPU9250_t imu;

AK8963_t mag;

/* ============================================================

 * USB DEBUG BUFFER

 * ============================================================ */


char buffer[384];


/* ============================================================

 * SENSOR STATUS

 * ============================================================ */



HAL_StatusTypeDef mpuStatus;

HAL_StatusTypeDef magStatus;



/* ============================================================

 * ENVIRONMENTAL DATA

 * ============================================================ */



static float temperature_c = 0.0f;



static uint8_t temperature_valid = 0;



/* ============================================================

 * DS18B20 CONVERSION MANAGEMENT

 * ============================================================ */



static uint8_t ds18b20_conversion_pending = 0U;



static uint32_t ds18b20_conversion_started_ms = 0U;



static uint32_t ds18b20_next_conversion_ms = 0U;



static ds18b20_status_t ds18b20_status;



/* ============================================================

 * GYROSCOPE CALIBRATION

 * ============================================================ */



float Gx_bias = 0.0f;

float Gy_bias = 0.0f;

float Gz_bias = 0.0f;



/* ============================================================

 * MODEL 1 CIRCULAR BUFFER

 * ============================================================ */



static Model1_Window model1_buffer;



/*

 * Points to where the NEXT sample will be written.

 */

static uint16_t model1_write_index = 0;



/*

 * Total number of MPU samples collected since startup.

 */

static uint32_t model1_total_samples = 0;



/*

 * Absolute HAL_GetTick() time for next MPU sample.

 */

static uint32_t model1_next_sample_ms = 0;



/*

 * Optional slower environmental / debug schedule.

 */

static uint32_t telemetry_next_ms = 0;



/* ============================================================

 * CHRONOLOGICAL 5-SECOND WINDOW

 *

 * These arrays hold the current window:

 *

 * oldest sample ---> newest sample

 *

 * They will later be passed to feature extraction.

 * ============================================================ */



static float model1_ax[MODEL1_WINDOW_SIZE];

static float model1_ay[MODEL1_WINDOW_SIZE];

static float model1_az[MODEL1_WINDOW_SIZE];



static float model1_gx[MODEL1_WINDOW_SIZE];

static float model1_gy[MODEL1_WINDOW_SIZE];

static float model1_gz[MODEL1_WINDOW_SIZE];



/* ============================================================

 * LORA TRANSMITTER STATUS

 * ============================================================ */


static uint8_t lora_ready = 0;

/* USER CODE END PV */



/* Private function prototypes -----------------------------------------------*/



void SystemClock_Config(void);



static void MX_GPIO_Init(void);

static void MX_I2C1_Init(void);

static void MX_SPI1_Init(void);
static void MX_ADC1_Init(void);



/* USER CODE BEGIN PFP */



static void Model1_AddSample(

    const Model1_IMUSample *sample

);



static uint8_t Model1_WindowReady(void);



static void Model1_GetWindow(void);



static void USB_Print(const char *text);



static void LoRa_SendPrediction(void);



static void DS18B20_Service(void);

static uint8_t Battery_ReadVoltage(float *battery_voltage);
static uint8_t Battery_GetPercentage(float battery_voltage);



/* USER CODE END PFP */





/* Private user code ---------------------------------------------------------*/

/* USER CODE BEGIN 0 */





/* ============================================================

 * USB DEBUG FUNCTION

 *

 * Non-blocking.

 *

 * We deliberately do NOT wait in a while(USBD_BUSY) loop,

 * because blocking USB should not delay the 10 Hz Model 1

 * sampling schedule.

 * ============================================================ */





static void USB_Print(const char *text)

{

    uint8_t result;

    uint32_t start_time = HAL_GetTick();



    do

    {

        result = CDC_Transmit_FS(

            (uint8_t *)text,

            strlen(text)

        );



        if (result == USBD_OK)

        {

            HAL_Delay(20);

            return;

        }



        HAL_Delay(2);



    } while ((HAL_GetTick() - start_time) < 500U);

}



/* ============================================================
 * BATTERY MONITORING
 *
 * PA0 / ADC1_IN0 reads the midpoint of a 10k/10k divider.
 * The divider halves the battery voltage, so multiply the
 * measured ADC voltage by 2 to recover the battery voltage.
 * ============================================================ */

static uint8_t Battery_ReadVoltage(float *battery_voltage)
{
	uint32_t adc_sum = 0U;
	uint16_t adc_value;

	uint16_t adc_min = 4095U;
	uint16_t adc_max = 0U;


    if (battery_voltage == NULL)
    {
        return 0U;
    }

    for (uint8_t i = 0U; i < BATTERY_ADC_SAMPLES; i++)
    {
        if (HAL_ADC_Start(&hadc1) != HAL_OK)
        {
            return 0U;
        }

        if (HAL_ADC_PollForConversion(&hadc1, 20U) != HAL_OK)
        {
            (void)HAL_ADC_Stop(&hadc1);
            return 0U;
        }

        adc_value = (uint16_t)HAL_ADC_GetValue(&hadc1);

        if (adc_value < adc_min)
        {
            adc_min = adc_value;
        }

        if (adc_value > adc_max)
        {
            adc_max = adc_value;
        }

        adc_sum += adc_value;

        if (HAL_ADC_Stop(&hadc1) != HAL_OK)
        {
            return 0U;
        }
    }

    {
        float adc_average = (float)adc_sum / (float)BATTERY_ADC_SAMPLES;
        float adc_pin_voltage =
            (adc_average * BATTERY_ADC_VREF) / BATTERY_ADC_MAX;

        *battery_voltage = adc_pin_voltage * BATTERY_DIVIDER_RATIO;
    }

    return 1U;
}


/*
 * Approximate resting-voltage lookup for a single-cell Li-ion battery.
 * Percentage is an estimate; it is not a coulomb-counter measurement.
 */
static uint8_t Battery_GetPercentage(float battery_voltage)
{
    static const struct
    {
        float voltage;
        uint8_t percentage;
    } battery_curve[] =
    {
        {3.30f,   0U},
        {3.40f,   5U},
        {3.50f,  10U},
        {3.60f,  20U},
        {3.70f,  35U},
        {3.75f,  45U},
        {3.80f,  55U},
        {3.85f,  65U},
        {3.90f,  75U},
        {3.95f,  85U},
        {4.00f,  95U},
        {4.10f, 100U}
    };

    const uint32_t point_count =
        (uint32_t)(sizeof(battery_curve) / sizeof(battery_curve[0]));

    if (battery_voltage <= battery_curve[0].voltage)
    {
        return 0U;
    }

    if (battery_voltage >= battery_curve[point_count - 1U].voltage)
    {
        return 100U;
    }

    for (uint32_t i = 0U; i < (point_count - 1U); i++)
    {
        if (battery_voltage <= battery_curve[i + 1U].voltage)
        {
            float fraction =
                (battery_voltage - battery_curve[i].voltage) /
                (battery_curve[i + 1U].voltage - battery_curve[i].voltage);

            float percentage =
                (float)battery_curve[i].percentage +
                fraction * (float)(battery_curve[i + 1U].percentage -
                                   battery_curve[i].percentage);

            return (uint8_t)(percentage + 0.5f);
        }
    }

    return 100U;
}



static void LoRa_SendPrediction(void)
{

    if (!lora_ready)

    {

        USB_Print("LoRa unavailable - prediction not transmitted.\r\n");

        return;

    }



    /* Get predicted activity name */

    const char *activity =

        Model1_AI_ClassName(model1_ai_result.class_index);



    if (activity == NULL)

    {

        activity = "Unknown";

    }



    char tx_packet[128];
    int packet_length;
    float battery_voltage = 0.0f;
    uint8_t battery_valid = Battery_ReadVoltage(&battery_voltage);
    uint8_t battery_percentage = 0U;


    if (battery_valid)
    {
        battery_percentage = Battery_GetPercentage(battery_voltage);
    }

    if (temperature_valid && battery_valid)
    {
        packet_length = snprintf(
            tx_packet,
            sizeof(tx_packet),
			"ACT=%s,CONF=%.1f,TEMP=%.2f,BAT=%.2f,BAT_PCT=%u,SAMPLE=%lu",
            activity,
            model1_ai_result.confidence * 100.0f,
            temperature_c,
            battery_voltage,
            (unsigned int)battery_percentage,
            (unsigned long)model1_total_samples
        );
    }
    else if (temperature_valid && !battery_valid)
    {
        packet_length = snprintf(
            tx_packet,
            sizeof(tx_packet),
			"ACT=%s,CONF=%.1f,TEMP=%.2f,BAT=NA,BAT_PCT=NA,SAMPLE=%lu",
            activity,
            model1_ai_result.confidence * 100.0f,
            temperature_c,
            (unsigned long)model1_total_samples
        );
    }
    else if (!temperature_valid && battery_valid)
    {
        packet_length = snprintf(
            tx_packet,
            sizeof(tx_packet),
			"ACT=%s,CONF=%.1f,TEMP=NA,BAT=%.2f,BAT_PCT=%u,SAMPLE=%lu",
            activity,
            model1_ai_result.confidence * 100.0f,
            battery_voltage,
            (unsigned int)battery_percentage,
            (unsigned long)model1_total_samples
        );
    }
    else
    {
        packet_length = snprintf(
            tx_packet,
            sizeof(tx_packet),
			"ACT=%s,CONF=%.1f,TEMP=NA,BAT=NA,BAT_PCT=NA,SAMPLE=%lu",
            activity,
            model1_ai_result.confidence * 100.0f,
            (unsigned long)model1_total_samples
        );
    }

    /* Validate packet length */

    if (packet_length <= 0 ||
        packet_length >= (int)sizeof(tx_packet) ||
        packet_length > 128)
    {
        snprintf(buffer, sizeof(buffer),
                 "ERROR: Invalid LoRa packet length: %d bytes\r\n",
                 packet_length);

        USB_Print(buffer);
        return;
    }

    /* Display packet length */
    snprintf(buffer, sizeof(buffer),
             "LoRa packet length: %d bytes\r\n",
             packet_length);

    USB_Print(buffer);



    /* Display packet before transmission */

    snprintf(

        buffer,

        sizeof(buffer),

        "LoRa TX: %s\r\n",
		 tx_packet


    );



    USB_Print(buffer);



    /* Transmit prediction */

    uint8_t tx_status = LoRa_Transmit(

        (uint8_t *)tx_packet,

        (uint8_t)packet_length,

        1000

    );



    if (tx_status == 1)

    {

        USB_Print("ACTIVITY TRANSMISSION SUCCESSFUL!\r\n");

    }

    else

    {

        snprintf(

            buffer,

            sizeof(buffer),

            "ACTIVITY TRANSMISSION FAILED | Code: %u\r\n",

            tx_status

        );



        USB_Print(buffer);

    }

}







/* ============================================================

 * MODEL1_AddSample

 *

 * Adds one MPU9250 reading into the circular buffer.

 * ============================================================ */



static void Model1_AddSample(

    const Model1_IMUSample *sample

)

{

    model1_buffer.ax[model1_write_index] =

        sample->ax;



    model1_buffer.ay[model1_write_index] =

        sample->ay;



    model1_buffer.az[model1_write_index] =

        sample->az;





    model1_buffer.gx[model1_write_index] =

        sample->gx;



    model1_buffer.gy[model1_write_index] =

        sample->gy;



    model1_buffer.gz[model1_write_index] =

        sample->gz;





    /*

     * Move write pointer to next position.

     */

    model1_write_index++;





    /*

     * Wrap circular buffer.

     */

    if(model1_write_index >= MODEL1_WINDOW_SIZE)

    {

        model1_write_index = 0;

    }





    /*

     * Record how many total samples have been acquired.

     */

    model1_total_samples++;

}





/* ============================================================

 * MODEL1_WindowReady

 *

 * Training configuration:

 *

 * First window:

 *      samples 1 - 50

 *

 * Next:

 *      samples 26 - 75

 *

 * Next:

 *      samples 51 - 100

 *

 * Therefore:

 *

 * First inference = sample 50

 *

 * Then every:

 *      25 samples

 *

 * = 2.5 seconds at 10 Hz

 * ============================================================ */



static uint8_t Model1_WindowReady(void)

{

    /*

     * We cannot run Model 1 until we have collected

     * a complete 5-second window.

     */

    if(model1_total_samples < MODEL1_WINDOW_SIZE)

    {

        return 0;

    }





    /*

     * Window ready at:

     *

     * 50

     * 75

     * 100

     * 125

     * ...

     */

    if(

        ((model1_total_samples - MODEL1_WINDOW_SIZE)

        % MODEL1_STRIDE) == 0

    )

    {

        return 1;

    }





    return 0;

}





/* ============================================================

 * MODEL1_GetWindow

 *

 * The internal buffer is circular.

 *

 * Feature extraction needs data in chronological order:

 *

 * oldest ---> newest

 *

 * This function converts the circular buffer into six normal

 * arrays containing exactly 50 chronological samples.

 * ============================================================ */



static void Model1_GetWindow(void)

{

    /*

     * model1_write_index points to where the NEXT sample

     * will be written.

     *

     * Therefore, once the buffer is full, this location is

     * also the oldest sample.

     */

    uint16_t start =

        model1_write_index;





    for(uint16_t i = 0;

        i < MODEL1_WINDOW_SIZE;

        i++)

    {

        uint16_t idx =

            (start + i)

            % MODEL1_WINDOW_SIZE;





        model1_ax[i] =

            model1_buffer.ax[idx];



        model1_ay[i] =

            model1_buffer.ay[idx];



        model1_az[i] =

            model1_buffer.az[idx];





        model1_gx[i] =

            model1_buffer.gx[idx];



        model1_gy[i] =

            model1_buffer.gy[idx];



        model1_gz[i] =

            model1_buffer.gz[idx];

    }

}



/* ============================================================

 * DS18B20 SERVICE

 *

 * Manages temperature conversion without blocking the

 * main application for the full conversion period.

 * ============================================================ */



static void DS18B20_Service(void)

{

    uint32_t now = HAL_GetTick();





    /* --------------------------------------------------------

     * 1. READ TEMPERATURE AFTER CONVERSION IS COMPLETE

     * -------------------------------------------------------- */



    if (

        (ds18b20_conversion_pending != 0U)

        &&

        ((uint32_t)(now - ds18b20_conversion_started_ms)

            >= DS18B20_CONVERSION_TIME_MS)

    )

    {

        ds18b20_status =

            DS18B20_ReadTemperature(&temperature_c);



        ds18b20_conversion_pending = 0U;





        if (ds18b20_status == DS18B20_OK)

        {

            temperature_valid = 1U;

        }

        else

        {

            temperature_valid = 0U;

        }

    }





    /* --------------------------------------------------------

     * 2. START THE NEXT TEMPERATURE CONVERSION

     * -------------------------------------------------------- */



    now = HAL_GetTick();



    if (

        (ds18b20_conversion_pending == 0U)

        &&

        ((int32_t)(now - ds18b20_next_conversion_ms) >= 0)

    )

    {

        ds18b20_status =

            DS18B20_StartConversion();





        if (ds18b20_status == DS18B20_OK)

        {

            ds18b20_conversion_pending = 1U;



            ds18b20_conversion_started_ms = now;



            ds18b20_next_conversion_ms =

                now + DS18B20_UPDATE_PERIOD_MS;

        }

        else

        {

            temperature_valid = 0U;



            ds18b20_next_conversion_ms =

                now + DS18B20_UPDATE_PERIOD_MS;

        }

    }

}



/* USER CODE END 0 */





/**

  * @brief  The application entry point.

  * @retval int

  */

int main(void)

{



    /* USER CODE BEGIN 1 */



    /* USER CODE END 1 */





    /* MCU Configuration------------------------------------------------------*/



    HAL_Init();





    /* USER CODE BEGIN Init */



    /* USER CODE END Init */





    SystemClock_Config();





    /* USER CODE BEGIN SysInit */



    /* USER CODE END SysInit */





    /* Initialize all configured peripherals */



    MX_GPIO_Init();

    MX_ADC1_Init();
    MX_I2C1_Init();

    MX_SPI1_Init();

    MX_USB_DEVICE_Init();

    DS18B20_Init();





    /* ============================================================

     * WAIT FOR USB / HARDWARE STARTUP

     * ============================================================ */



    HAL_Delay(3000);



    /* ============================================================

     * LORA RADIO INITIALIZATION

     * ============================================================ */



    USB_Print("\r\nInitializing LoRa transmitter...\r\n");



    uint8_t radio_version = LoRa_ReadVersion();



    snprintf(

        buffer,

        sizeof(buffer),

        "SX1276 Version: 0x%02X\r\n",

        radio_version

    );



    USB_Print(buffer);



    if (radio_version == 0x12)

    {

        if (LoRa_Init())

        {

            lora_ready = 1;



            USB_Print("LoRa initialized successfully!\r\n");

        }

        else

        {

            USB_Print("ERROR: LoRa initialization failed!\r\n");

        }

    }

    else

    {

        USB_Print("ERROR: LoRa radio not detected!\r\n");

    }



    /* ============================================================

     * MPU9250 INITIALIZATION

     * ============================================================ */



    if(

        MPU9250_Init(&hi2c1)

        != HAL_OK

    )

    {

        Error_Handler();

    }


    /* ============================================================

     * MAGNETOMETER INITIALIZATION

     *

     * Not used by Model 1, but retained

     * ============================================================ */



    if(

        AK8963_Init(

            &hi2c1,

            &mag

        )

        != HAL_OK

    )

    {

        HAL_GPIO_WritePin(

            GPIOB,

            GPIO_PIN_10,

            GPIO_PIN_SET

        );

    }



    /* ============================================================

     * GYROSCOPE BIAS CALIBRATION

     *

     * Keep sensor still during startup.

     * ============================================================ */



    float sx = 0.0f;

    float sy = 0.0f;

    float sz = 0.0f;





    for(int i = 0; i < 500; i++)

    {

        if(

            MPU9250_Read(

                &imu,

                &hi2c1

            )

            == HAL_OK

        )

        {

            sx += imu.Gx;

            sy += imu.Gy;

            sz += imu.Gz;

        }



        HAL_Delay(5);

    }





    Gx_bias =

        sx / 500.0f;



    Gy_bias =

        sy / 500.0f;



    Gz_bias =

        sz / 500.0f;





    /* ============================================================

     * STARTUP MESSAGE

     * ============================================================ */



    snprintf(

        buffer,

        sizeof(buffer),

        "\r\n"

        "========================================\r\n"

        "SMART HERD MODEL 1\r\n"

        "Sampling rate : 10 Hz\r\n"

        "Window        : 50 samples / 5 seconds\r\n"

        "Stride        : 25 samples / 2.5 seconds\r\n"

        "========================================\r\n"

    );





    USB_Print(buffer);





    HAL_Delay(100);





    /* USER CODE BEGIN 2 */



    /* ============================================================

     * INITIALIZE ACTUAL MODEL 1 NEURAL NETWORK

     * ============================================================ */



    int model1_ai_status =

        Model1_AI_Init();





    if(model1_ai_status != 0)

    {

        snprintf(

            buffer,

            sizeof(buffer),



            "\r\n"

            "MODEL1 AI INIT FAILED | error=%d\r\n",



            model1_ai_status

        );





        USB_Print(buffer);





        HAL_Delay(100);





        Error_Handler();

    }





    snprintf(

        buffer,

        sizeof(buffer),



        "\r\n"

        "MODEL1 AI READY\r\n"

        "Input  : 112 x INT8\r\n"

        "Output : 4 x INT8\r\n"

    );





    USB_Print(buffer);





    HAL_Delay(100);





    /* ============================================================

     * MODEL 1 GOLDEN VECTOR SELF-TEST

     *

     * Confirms the generated STM32 ST.AI model matches the

     * frozen TFLite model for a known 112-byte INT8 vector.

     * ============================================================ */



    int golden_status =

        Model1_AI_GoldenTest();





    if(golden_status == 0)

    {

        USB_Print(

            "\r\n"

            "========================================\r\n"

            "MODEL1 GOLDEN TEST: PASS\r\n"

            "Expected INT8 output:\r\n"

            "{ 127, -128, -128, -128 }\r\n"

            "Expected class: Walking\r\n"

            "========================================\r\n"

        );

    }

    else

    {

        snprintf(

            buffer,

            sizeof(buffer),



            "\r\n"

            "========================================\r\n"

            "MODEL1 GOLDEN TEST: FAIL\r\n"

            "Error code: %d\r\n"

            "========================================\r\n",



            golden_status

        );





        USB_Print(buffer);





        /*

         * Do not continue into live sensor inference if the

         * deployed network fails the golden reference test.

         */

        while(1)

        {

            HAL_Delay(1000);

        }

    }





    HAL_Delay(150);



    /* ============================================================

     * INITIALIZE DS18B20 SCHEDULE

     * ============================================================ */



    temperature_valid = 0U;



    ds18b20_conversion_pending = 0U;



    ds18b20_next_conversion_ms = HAL_GetTick();



    /*

     * Start Model 1 acquisition schedule.

     */



    model1_next_sample_ms =

        HAL_GetTick()

        + MODEL1_SAMPLE_PERIOD_MS;





    /*

     * Environmental/debug values only need to be checked

     * occasionally.

     *

     * 1 Hz here is sufficient for debugging.

     */

    telemetry_next_ms =

        HAL_GetTick()

        + 1000U;





    /* USER CODE END 2 */





    /* Infinite loop */



    /* USER CODE BEGIN WHILE */



    while (1)

    {



        uint32_t now =

            HAL_GetTick();



        /* ========================================================

         * DS18B20 TEMPERATURE MANAGEMENT

         * ======================================================== */



        DS18B20_Service();



        /* ========================================================

         * MODEL 1 SENSOR ACQUISITION

         *

         * EXACT TARGET:

         *

         * 10 Hz

         *

         * one MPU9250 reading every 100 ms

         * ======================================================== */



        if(

            (int32_t)

            (now - model1_next_sample_ms)

            >= 0

        )

        {



            /*

             * Advance from previous schedule instead of:

             *

             * next = now + 100

             *

             * This avoids accumulated timing drift.

             */

            model1_next_sample_ms +=

                MODEL1_SAMPLE_PERIOD_MS;





            /*

             * If something caused us to miss more than one

             * sampling period, do NOT perform multiple

             * back-to-back fake samples.

             *

             * Instead restart timing from current time.

             */

            if(

                (int32_t)

                (now - model1_next_sample_ms)

                >= 0

            )

            {

                model1_next_sample_ms =

                    now

                    + MODEL1_SAMPLE_PERIOD_MS;

            }





            /* ====================================================

             * READ MPU9250

             * ==================================================== */



            mpuStatus =

                MPU9250_Read(

                    &imu,

                    &hi2c1

                );





            if(mpuStatus == HAL_OK)

            {



                HAL_GPIO_WritePin(

                    GPIOB,

                    GPIO_PIN_10,

                    GPIO_PIN_SET

                );





                /*

                 * Apply your existing gyro bias correction.

                 */

                imu.Gx -= Gx_bias;

                imu.Gy -= Gy_bias;

                imu.Gz -= Gz_bias;





                /* =================================================

                 * CREATE MODEL 1 SAMPLE

                 * ================================================= */



                Model1_IMUSample sample;





                sample.ax = imu.Ax;

                sample.ay = imu.Ay;

                sample.az = imu.Az;





                sample.gx = imu.Gx;

                sample.gy = imu.Gy;

                sample.gz = imu.Gz;





                /* =================================================

                 * ADD SAMPLE TO 5-SECOND CIRCULAR BUFFER

                 * ================================================= */



                Model1_AddSample(

                    &sample

                );





                /* =================================================

                 * CHECK WHETHER WE NOW HAVE A MODEL 1 WINDOW

                 * ================================================= */



                if(Model1_WindowReady())

                {

                    /* =================================================

                     * 1. GET LATEST 5-SECOND WINDOW

                     * ================================================= */



                    Model1_GetWindow();





                    /* =================================================

                     * 2. EXTRACT EXACT 112 TRAINING FEATURES

                     * ================================================= */



                    uint32_t feature_start =

                        HAL_GetTick();





                    Model1_Extract112Features(

                        model1_ax,

                        model1_ay,

                        model1_az,



                        model1_gx,

                        model1_gy,

                        model1_gz,



                        model1_features

                    );





                    uint32_t feature_time =

                        HAL_GetTick()

                        -

                        feature_start;





                    /* =================================================

                     * 3. SCALE USING FROZEN TRAINING SCALER

                     * ================================================= */



                    Model1_ScaleFeatures(

                        model1_features,

                        model1_scaled_features

                    );





                    /* =================================================

                     * 4. QUANTIZE TO MODEL INT8 INPUT

                     * ================================================= */



                    Model1_QuantizeInput(

                        model1_scaled_features,

                        model1_quantized_input

                    );





                    /* =================================================

                     * 5. RUN ACTUAL ST.AI MODEL

                     * ================================================= */



                    uint32_t inference_start =

                        HAL_GetTick();





                    int inference_status =

                        Model1_AI_Run(

                            model1_quantized_input,

                            &model1_ai_result

                        );





                    uint32_t inference_time =

                        HAL_GetTick()

                        -

                        inference_start;





                    /* =================================================

                     * 6. PRINT MODEL RESULT

                     * ================================================= */



                    if(inference_status == 0)

                    {

                        snprintf(

                            buffer,

                            sizeof(buffer),



                            "\r\n"

                            "MODEL1 PREDICTION\r\n"

                            "Walking       : %.3f\r\n"

                            "Grazing       : %.3f\r\n"

                            "Resting       : %.3f\r\n"

                            "Miscellaneous : %.3f\r\n"



							"Ax mean       : %.3f\r\n"

							"Ay mean       : %.3f\r\n"

							"Az mean       : %.3f\r\n"



                            "Prediction    : %s\r\n"

                            "Confidence    : %.1f %%\r\n"

                            "Feature time  : %lu ms\r\n"

                            "Inference     : %lu ms\r\n",



                            model1_ai_result.probability[0],

                            model1_ai_result.probability[1],

                            model1_ai_result.probability[2],

                            model1_ai_result.probability[3],



							model1_features[0],

							model1_features[14],

							model1_features[28],



                            Model1_AI_ClassName(

                                model1_ai_result.class_index

                            ),



                            model1_ai_result.confidence

                                * 100.0f,



                            (unsigned long)feature_time,



                            (unsigned long)inference_time

                        );





                        USB_Print(buffer);



                        /* Transmit the predicted activity to the base station */

                        LoRa_SendPrediction();

                    }

                    else

                    {

                        snprintf(

                            buffer,

                            sizeof(buffer),



                            "\r\n"

                            "MODEL1 INFERENCE FAILED | error=%d\r\n",



                            inference_status

                        );





                        USB_Print(buffer);

                    }

                }

            }



            else

            {

                HAL_GPIO_WritePin(

                    GPIOB,

                    GPIO_PIN_10,

                    GPIO_PIN_RESET

                );

            }

        }





        /* ========================================================

         * SLOW TELEMETRY / EXISTING OTHER SENSORS

         *

         * Magnetometer and AHT20 are intentionally separated

         * from the 10 Hz Model 1 sampling loop.

         *

         * They are NOT Model 1 inputs.

         * ======================================================== */



        now =

            HAL_GetTick();





        if(

            (int32_t)

            (now - telemetry_next_ms)

            >= 0

        )

        {



            telemetry_next_ms += 1000U;





            magStatus =

                AK8963_Read(

                    &hi2c1,

                    &mag

                );

        }





        /*

         * IMPORTANT:

         *

         * DO NOT put HAL_Delay(100) here.

         *

         * Sampling is now controlled by HAL_GetTick().

         */

    }



    /* USER CODE END WHILE */



    /* USER CODE BEGIN 3 */



    /* USER CODE END 3 */

}





/**

  * @brief System Clock Configuration

  * @retval None

  */

void SystemClock_Config(void)

{

    RCC_OscInitTypeDef RCC_OscInitStruct = {0};

    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};





    __HAL_RCC_PWR_CLK_ENABLE();



    __HAL_PWR_VOLTAGESCALING_CONFIG(

        PWR_REGULATOR_VOLTAGE_SCALE1

    );





    RCC_OscInitStruct.OscillatorType =

        RCC_OSCILLATORTYPE_HSE;



    RCC_OscInitStruct.HSEState =

        RCC_HSE_ON;



    RCC_OscInitStruct.PLL.PLLState =

        RCC_PLL_ON;



    RCC_OscInitStruct.PLL.PLLSource =

        RCC_PLLSOURCE_HSE;



    RCC_OscInitStruct.PLL.PLLM =

        15;



    RCC_OscInitStruct.PLL.PLLN =

        144;



    RCC_OscInitStruct.PLL.PLLP =

        RCC_PLLP_DIV4;



    RCC_OscInitStruct.PLL.PLLQ =

        5;





    if(

        HAL_RCC_OscConfig(

            &RCC_OscInitStruct

        )

        != HAL_OK

    )

    {

        Error_Handler();

    }





    RCC_ClkInitStruct.ClockType =

        RCC_CLOCKTYPE_HCLK

        |

        RCC_CLOCKTYPE_SYSCLK

        |

        RCC_CLOCKTYPE_PCLK1

        |

        RCC_CLOCKTYPE_PCLK2;





    RCC_ClkInitStruct.SYSCLKSource =

        RCC_SYSCLKSOURCE_PLLCLK;





    RCC_ClkInitStruct.AHBCLKDivider =

        RCC_SYSCLK_DIV1;





    RCC_ClkInitStruct.APB1CLKDivider =

        RCC_HCLK_DIV2;





    RCC_ClkInitStruct.APB2CLKDivider =

        RCC_HCLK_DIV1;





    if(

        HAL_RCC_ClockConfig(

            &RCC_ClkInitStruct,

            FLASH_LATENCY_1

        )

        != HAL_OK

    )

    {

        Error_Handler();

    }

}





/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */

static void MX_ADC1_Init(void)
{
    ADC_ChannelConfTypeDef channel_config = {0};

    __HAL_RCC_ADC1_CLK_ENABLE();

    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion = 1U;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;

    if (HAL_ADC_Init(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }

    channel_config.Channel = ADC_CHANNEL_0;
    channel_config.Rank = 1U;
    channel_config.SamplingTime = ADC_SAMPLETIME_144CYCLES;

    if (HAL_ADC_ConfigChannel(&hadc1, &channel_config) != HAL_OK)
    {
        Error_Handler();
    }
}


static void MX_I2C1_Init(void)
{



    /* USER CODE BEGIN I2C1_Init 0 */



    /* USER CODE END I2C1_Init 0 */





    /* USER CODE BEGIN I2C1_Init 1 */



    /* USER CODE END I2C1_Init 1 */





    hi2c1.Instance =

        I2C1;





    hi2c1.Init.ClockSpeed =

        100000;





    hi2c1.Init.DutyCycle =

        I2C_DUTYCYCLE_2;





    hi2c1.Init.OwnAddress1 =

        0;





    hi2c1.Init.AddressingMode =

        I2C_ADDRESSINGMODE_7BIT;





    hi2c1.Init.DualAddressMode =

        I2C_DUALADDRESS_DISABLE;





    hi2c1.Init.OwnAddress2 =

        0;





    hi2c1.Init.GeneralCallMode =

        I2C_GENERALCALL_DISABLE;





    hi2c1.Init.NoStretchMode =

        I2C_NOSTRETCH_DISABLE;





    if(

        HAL_I2C_Init(

            &hi2c1

        )

        != HAL_OK

    )

    {

        Error_Handler();

    }





    /* USER CODE BEGIN I2C1_Init 2 */



    /* USER CODE END I2C1_Init 2 */

}





/**

  * @brief SPI1 Initialization Function

  * @param None

  * @retval None

  */

static void MX_SPI1_Init(void)

{



    /* USER CODE BEGIN SPI1_Init 0 */



    /* USER CODE END SPI1_Init 0 */





    /* USER CODE BEGIN SPI1_Init 1 */



    /* USER CODE END SPI1_Init 1 */



    hspi1.Instance = SPI1;

    hspi1.Init.Mode = SPI_MODE_MASTER;

    hspi1.Init.Direction = SPI_DIRECTION_2LINES;

    hspi1.Init.DataSize =SPI_DATASIZE_8BIT;

    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;

    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;

    hspi1.Init.NSS = SPI_NSS_SOFT;

    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;

    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;

    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;

    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;

    hspi1.Init.CRCPolynomial = 10;



    if(

        HAL_SPI_Init(

            &hspi1

        )

        != HAL_OK

    )

    {

        Error_Handler();

    }



    /* USER CODE BEGIN SPI1_Init 2 */



    /* USER CODE END SPI1_Init 2 */

}



/**

  * @brief GPIO Initialization Function

  * @param None

  * @retval None

  */

static void MX_GPIO_Init(void)

{

  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* USER CODE BEGIN MX_GPIO_Init_1 */



  /* USER CODE END MX_GPIO_Init_1 */



  /* GPIO Ports Clock Enable */

  __HAL_RCC_GPIOA_CLK_ENABLE();

  __HAL_RCC_GPIOB_CLK_ENABLE();



  /*Configure GPIO pin Output Level */

  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);



  /*Configure GPIO pin Output Level */

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);



  /*Configure GPIO pin Output Level */

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);



  /*Configure GPIO pin : PA4 */

  GPIO_InitStruct.Pin = GPIO_PIN_4;

  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;

  GPIO_InitStruct.Pull = GPIO_NOPULL;

  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);



  /*Configure GPIO pin : PB0 */

  GPIO_InitStruct.Pin = GPIO_PIN_0;

  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;

  GPIO_InitStruct.Pull = GPIO_NOPULL;

  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);



  /*Configure GPIO pin : PB7 */

  GPIO_InitStruct.Pin = GPIO_PIN_7;

  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;

  GPIO_InitStruct.Pull = GPIO_NOPULL;

  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);



  /*Configure GPIO pin : PB1 */

  GPIO_InitStruct.Pin = GPIO_PIN_1;

  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;

  GPIO_InitStruct.Pull = GPIO_NOPULL;

  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);



    /* PA0: battery voltage divider midpoint -> ADC1_IN0 */
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */



  /* USER CODE END MX_GPIO_Init_2 */

}





/* USER CODE BEGIN 4 */



/* USER CODE END 4 */





/**

  * @brief  This function is executed in case of error occurrence.

  * @retval None

  */

void Error_Handler(void)

{



    /* USER CODE BEGIN Error_Handler_Debug */



    __disable_irq();





    while (1)

    {

    }



    /* USER CODE END Error_Handler_Debug */

}





#ifdef USE_FULL_ASSERT



/**

  * @brief Reports the source file and line number.

  */

void assert_failed(

    uint8_t *file,

    uint32_t line

)

{



    /* USER CODE BEGIN 6 */



    /* USER CODE END 6 */

}



#endif /* USE_FULL_ASSERT */
