/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Livestock base station
  *                   LoRa collar receiver + AHT20 + SIM800L + ThingSpeak
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "lora.h"
#include "aht20.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdarg.h>

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
SPI_HandleTypeDef hspi1;
UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/*
   NOTE: snprintf("%f") needs this in platformio.ini, otherwise floats
   print as blanks:

   build_flags = -Wl,-u,_printf_float
*/

#define THINGSPEAK_WRITE_API_KEY ".............."

#define LORA_BUFFER_SIZE        129U
#define ACTIVITY_BUFFER_SIZE    24U

#define SENSOR_INTERVAL_MS      10000U
#define UPLOAD_INTERVAL_MS      30000U   /* gap between successful uploads  */
#define RETRY_INTERVAL_MS       15000U   /* gap after a failed upload       */
#define STATUS_INTERVAL_MS      10000U   /* receiver status line            */
#define COLLAR_TIMEOUT_MS       30000U   /* warn if no valid packet for this*/
#define MAX_UPLOAD_FAILURES     3U       /* then re-open GPRS/HTTP          */

/*
   ThingSpeak channel mapping:

   Field 1 = Base station temperature
   Field 2 = Base station humidity
   Field 3 = Collar temperature
   Field 4 = Activity code (1 Walking, 2 Grazing, 3 Resting, 4 Misc, 0 Unknown)
   Field 5 = Confidence (%)
   Field 6 = Samples
   Field 7 = Collar battery voltage
   Field 8 = Collar battery percentage

   Fields the collar did not send are simply left out of the update.
*/

typedef struct
{
    char     activity[ACTIVITY_BUFFER_SIZE];
    float    confidence;
    float    temperature;
    float    battery_voltage;
    uint8_t  battery_percentage;
    uint32_t samples;

    uint8_t  has_temperature;
    uint8_t  has_battery_voltage;
    uint8_t  has_battery_percentage;
    uint8_t  has_samples;
} CollarData_t;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);

/* USER CODE BEGIN 0 */

/* =========================================================
   USB DEBUGGING
   ========================================================= */

static void USB_SendString(const char *message)
{
    uint8_t result;
    uint32_t start_time = HAL_GetTick();

    do
    {
        result = CDC_Transmit_FS((uint8_t *)message,
                                 (uint16_t)strlen(message));

        if (result == USBD_OK)
        {
            HAL_Delay(20);
            return;
        }

        HAL_Delay(2);

    } while ((HAL_GetTick() - start_time) < 500U);
}


/* =========================================================
   SIM800L GSM FUNCTIONS
   ========================================================= */

/* Throw away stale bytes so old modem text cannot confuse the next command */
static void GSM_FlushRx(void)
{
    uint8_t  b;
    uint16_t guard = 0;

    __HAL_UART_CLEAR_OREFLAG(&huart1);

    while ((HAL_UART_Receive(&huart1, &b, 1, 20) == HAL_OK) &&
           (guard < 500U))
    {
        guard++;
    }
}


static uint8_t GSM_WaitFor(const char *expected,
                           uint32_t timeout,
                           char *response,
                           uint16_t response_size)
{
    uint8_t byte;
    uint16_t index = 0;
    uint32_t start = HAL_GetTick();

    memset(response, 0, response_size);

    while ((HAL_GetTick() - start) < timeout)
    {
        if (HAL_UART_Receive(&huart1, &byte, 1, 50) == HAL_OK)
        {
            if (index < (response_size - 1U))
            {
                response[index++] = (char)byte;
                response[index] = '\0';
            }

            if (strstr(response, expected) != NULL)
            {
                return 1;
            }

            if (strstr(response, "ERROR") != NULL)
            {
                return 0;
            }
        }
    }

    return 0;
}


/* Send an AT command; the full modem reply is copied into out (optional). */
static uint8_t GSM_SendCommandEx(const char *command,
                                 const char *expected,
                                 uint32_t timeout,
                                 char *out,
                                 uint16_t out_size)
{
    char response[512];
    uint8_t ok;

    USB_SendString("\r\nSENDING MODEM COMMAND...\r\n");

    GSM_FlushRx();

    if (HAL_UART_Transmit(&huart1,
                          (uint8_t *)command,
                          (uint16_t)strlen(command),
                          3000) != HAL_OK)
    {
        USB_SendString("UART TRANSMISSION FAILED!\r\n");
        return 0;
    }

    ok = GSM_WaitFor(expected, timeout, response, sizeof(response));

    if (ok)
    {
        USB_SendString("\r\nMODEM RESPONSE:\r\n");
    }
    else
    {
        USB_SendString("\r\nCOMMAND FAILED OR TIMED OUT:\r\n");
    }

    USB_SendString(response);

    if ((out != NULL) && (out_size > 0U))
    {
        strncpy(out, response, out_size - 1U);
        out[out_size - 1U] = '\0';
    }

    return ok;
}


static uint8_t GSM_SendCommand(const char *command,
                               const char *expected,
                               uint32_t timeout)
{
    return GSM_SendCommandEx(command, expected, timeout, NULL, 0);
}


/* Capture the asynchronous +HTTPACTION: line. */
static uint8_t GSM_CaptureHttpResponse(char *response,
                                       uint16_t response_size,
                                       uint32_t timeout)
{
    uint8_t byte;
    uint16_t index = 0;
    uint32_t start = HAL_GetTick();

    memset(response, 0, response_size);

    while ((HAL_GetTick() - start) < timeout)
    {
        if (HAL_UART_Receive(&huart1, &byte, 1, 100) == HAL_OK)
        {
            if (index < (response_size - 1U))
            {
                response[index++] = (char)byte;
                response[index] = '\0';
            }

            if ((strstr(response, "+HTTPACTION:") != NULL) &&
                (byte == '\n'))
            {
                return 1;
            }
        }
    }

    return 0;
}


static uint8_t GSM_InitGPRS(void)
{
    USB_SendString("\r\n================================\r\n");
    USB_SendString("SIM800L GPRS INITIALIZATION\r\n");
    USB_SendString("================================\r\n");

    /* Close any previous bearer (failure is fine) */
    GSM_SendCommand("AT+SAPBR=0,1\r\n", "OK", 5000);

    if (!GSM_SendCommand("AT+SAPBR=3,1,\"CONTYPE\",\"GPRS\"\r\n", "OK", 5000))
    {
        return 0;
    }

    if (!GSM_SendCommand("AT+SAPBR=3,1,\"APN\",\"safaricom\"\r\n", "OK", 5000))
    {
        return 0;
    }

    USB_SendString("\r\nOPENING GPRS CONNECTION...\r\n");

    if (!GSM_SendCommand("AT+SAPBR=1,1\r\n", "OK", 85000))
    {
        return 0;
    }

    if (!GSM_SendCommand("AT+SAPBR=2,1\r\n", "OK", 5000))
    {
        return 0;
    }

    USB_SendString("\r\nGPRS CONNECTION READY!\r\n");
    return 1;
}


static uint8_t GSM_InitHTTP(void)
{
    USB_SendString("\r\nINITIALIZING HTTP SERVICE...\r\n");

    /* Terminate any old HTTP session (failure is fine) */
    GSM_SendCommand("AT+HTTPTERM\r\n", "OK", 3000);

    if (!GSM_SendCommand("AT+HTTPINIT\r\n", "OK", 5000))
    {
        return 0;
    }

    if (!GSM_SendCommand("AT+HTTPPARA=\"CID\",1\r\n", "OK", 3000))
    {
        return 0;
    }

    if (!GSM_SendCommand("AT+HTTPSSL=0\r\n", "OK", 3000))
    {
        return 0;
    }

    USB_SendString("\r\nTHINGSPEAK HTTP READY!\r\n");
    return 1;
}


/* =========================================================
   LORA PACKET PARSING
   =========================================================

   Collar packet:

   ACT=Miscellaneous,CONF=99.6,TEMP=24.56,BAT=3.77,BAT_PCT=49,SAMPLE=300

   A packet is only accepted (and later uploaded) if ALL six fields are
   present, numeric, within a sane range, and the activity is one of
   Walking / Grazing / Resting / Miscellaneous. Otherwise the parser
   reports exactly what was wrong through *why.

   strtof/strtoul are used instead of sscanf("%f"), which needs
   -u _scanf_float on newlib-nano.
*/

static uint8_t ActivityToCode(const char *activity);

/* Find "KEY=" only where a field starts (start of packet, or after , or space) */
static const char *FindKey(const char *packet, const char *key)
{
    const char *p = packet;
    size_t klen = strlen(key);

    while ((p = strstr(p, key)) != NULL)
    {
        if ((p == packet) || (p[-1] == ',') || (p[-1] == ' ') ||
            (p[-1] == '\n') || (p[-1] == '\r'))
        {
            p += klen;

            while (*p == ' ')
            {
                p++;
            }

            return p;
        }

        p += klen;
    }

    return NULL;
}


static uint8_t IsFieldEnd(char c)
{
    return ((c == ',') || (c == '\0') || (c == '\r') ||
            (c == '\n') || (c == ' ')) ? 1U : 0U;
}


static uint8_t ParseFloatField(const char *packet, const char *key, float *value)
{
    const char *v = FindKey(packet, key);
    char *end;

    if (v == NULL) { return 0; }

    *value = strtof(v, &end);

    if ((end == v) || (IsFieldEnd(*end) == 0U)) { return 0; }

    return 1;
}


static uint8_t ParseUIntField(const char *packet, const char *key, unsigned long *value)
{
    const char *v = FindKey(packet, key);
    char *end;

    if ((v == NULL) || (*v < '0') || (*v > '9')) { return 0; }

    *value = strtoul(v, &end, 10);

    if ((end == v) || (IsFieldEnd(*end) == 0U)) { return 0; }

    return 1;
}


static uint8_t ParseLoRaPacket(const char *packet,
                               CollarData_t *out,
                               const char **why)
{
    const char *v;
    size_t len;
    unsigned long ul;

    *why = "unknown";

    if ((packet == NULL) || (out == NULL) || (packet[0] == '\0'))
    {
        *why = "empty packet";
        return 0;
    }

    memset(out, 0, sizeof(*out));

    /* ---- Activity ---- */
    v = FindKey(packet, "ACT=");
    if (v == NULL) { *why = "ACT field missing"; return 0; }

    len = 0;
    while (IsFieldEnd(v[len]) == 0U)
    {
        len++;
    }

    if ((len == 0U) || (len >= ACTIVITY_BUFFER_SIZE))
    {
        *why = "ACT field empty or too long";
        return 0;
    }

    memcpy(out->activity, v, len);
    out->activity[len] = '\0';

    if (ActivityToCode(out->activity) == 0U)
    {
        *why = "unknown activity label";
        return 0;
    }

    /* ---- Confidence ---- */
    if (!ParseFloatField(packet, "CONF=", &out->confidence))
    {
        *why = "CONF field missing or not a number";
        return 0;
    }

    if ((out->confidence < 0.0f) || (out->confidence > 100.0f))
    {
        *why = "CONF out of range (0-100)";
        return 0;
    }

    /* ---- Collar temperature ---- */
    if (!ParseFloatField(packet, "TEMP=", &out->temperature))
    {
        *why = "TEMP field missing or not a number";
        return 0;
    }

    if ((out->temperature < -40.0f) || (out->temperature > 125.0f))
    {
        *why = "TEMP out of range (-40 to 125)";
        return 0;
    }

    /* ---- Battery voltage ---- */
    if (!ParseFloatField(packet, "BAT=", &out->battery_voltage))
    {
        *why = "BAT field missing or not a number";
        return 0;
    }

    if ((out->battery_voltage < 0.0f) || (out->battery_voltage > 6.0f))
    {
        *why = "BAT out of range (0-6 V)";
        return 0;
    }

    /* ---- Battery percentage ---- */
    if (!ParseUIntField(packet, "BAT_PCT=", &ul))
    {
        *why = "BAT_PCT field missing or not a number";
        return 0;
    }

    if (ul > 100UL)
    {
        *why = "BAT_PCT out of range (0-100)";
        return 0;
    }

    out->battery_percentage = (uint8_t)ul;

    /* ---- Samples ---- */
    if (!ParseUIntField(packet, "SAMPLE=", &ul) &&
        !ParseUIntField(packet, "SAMPLES=", &ul))
    {
        *why = "SAMPLE field missing or not a number";
        return 0;
    }

    out->samples = (uint32_t)ul;

    out->has_temperature = 1U;
    out->has_battery_voltage = 1U;
    out->has_battery_percentage = 1U;
    out->has_samples = 1U;

    *why = "OK";
    return 1;
}


/* =========================================================
   ACTIVITY CODE
   ========================================================= */

static uint8_t EqualsIgnoreCase(const char *a, const char *b)
{
    while ((*a != '\0') && (*b != '\0'))
    {
        char ca = *a;
        char cb = *b;

        if ((ca >= 'A') && (ca <= 'Z')) { ca = (char)(ca + 32); }
        if ((cb >= 'A') && (cb <= 'Z')) { cb = (char)(cb + 32); }

        if (ca != cb) { return 0; }

        a++;
        b++;
    }

    return (*a == *b) ? 1U : 0U;
}


static uint8_t ActivityToCode(const char *activity)
{
    if (EqualsIgnoreCase(activity, "Walking"))       { return 1U; }
    if (EqualsIgnoreCase(activity, "Grazing"))       { return 2U; }
    if (EqualsIgnoreCase(activity, "Resting"))       { return 3U; }
    if (EqualsIgnoreCase(activity, "Miscellaneous")) { return 4U; }

    return 0U;   /* Unknown - still uploaded, as code 0 */
}


/* =========================================================
   THINGSPEAK UPLOAD
   ========================================================= */

static int AppendF(char *buf, size_t size, size_t *len, const char *fmt, ...)
{
    va_list args;
    int w;

    if (*len >= size)
    {
        return 0;
    }

    va_start(args, fmt);
    w = vsnprintf(buf + *len, size - *len, fmt, args);
    va_end(args);

    if ((w < 0) || ((size_t)w >= (size - *len)))
    {
        return 0;
    }

    *len += (size_t)w;
    return 1;
}


/* ThingSpeak returns the new entry ID; 0 means the update was rejected. */
static long ParseEntryId(const char *resp)
{
    const char *p = strstr(resp, "+HTTPREAD:");

    if (p == NULL) { return -1; }

    p = strchr(p, '\n');
    if (p == NULL) { return -1; }

    p++;

    while ((*p == '\r') || (*p == '\n') || (*p == ' '))
    {
        p++;
    }

    if ((*p < '0') || (*p > '9')) { return -1; }

    return strtol(p, NULL, 10);
}


/*
   Uses HTTP POST (form-encoded body) instead of a GET with a long URL.
   The SIM800L limits the length of the HTTPPARA "URL" value, and a URL
   carrying all 8 fields is longer than a base-station-only one.

   collar    : NULL to leave out the collar fields
   have_base : 1 to include base station fields 1-2
*/
static uint8_t ThingSpeak_Upload(const CollarData_t *collar,
                                 uint8_t have_base,
                                 float base_temperature,
                                 float base_humidity)
{
    char body[260];
    char cmd[40];
    char response[128];
    char read_response[200];

    size_t len = 0;
    int http_method = 0;
    int http_status = 0;
    int response_length = 0;
    long entry_id;
    char *http_action;
    char status_msg[48];

    /* ---- Build POST body ---- */

    if (!AppendF(body, sizeof(body), &len,
                 "api_key=%s", THINGSPEAK_WRITE_API_KEY))
    {
        goto body_error;
    }

    if (have_base)
    {
        if (!AppendF(body, sizeof(body), &len,
                     "&field1=%.2f&field2=%.2f",
                     base_temperature, base_humidity))
        {
            goto body_error;
        }
    }

    if (collar != NULL)
    {
        if (collar->has_temperature &&
            !AppendF(body, sizeof(body), &len,
                     "&field3=%.2f", collar->temperature))
        {
            goto body_error;
        }

        if (!AppendF(body, sizeof(body), &len,
                     "&field4=%u&field5=%.2f",
                     (unsigned int)ActivityToCode(collar->activity),
                     collar->confidence))
        {
            goto body_error;
        }

        if (collar->has_samples &&
            !AppendF(body, sizeof(body), &len,
                     "&field6=%lu", (unsigned long)collar->samples))
        {
            goto body_error;
        }

        if (collar->has_battery_voltage &&
            !AppendF(body, sizeof(body), &len,
                     "&field7=%.2f", collar->battery_voltage))
        {
            goto body_error;
        }

        if (collar->has_battery_percentage &&
            !AppendF(body, sizeof(body), &len,
                     "&field8=%u", (unsigned int)collar->battery_percentage))
        {
            goto body_error;
        }
    }

    /* ---- Send ---- */

    USB_SendString("\r\nUPLOADING DATA TO THINGSPEAK (POST)...\r\n");

    if (!GSM_SendCommand("AT+HTTPPARA=\"URL\","
                         "\"http://api.thingspeak.com/update\"\r\n",
                         "OK", 5000))
    {
        USB_SendString("URL CONFIGURATION FAILED!\r\n");
        return 0;
    }

    if (!GSM_SendCommand("AT+HTTPPARA=\"CONTENT\","
                         "\"application/x-www-form-urlencoded\"\r\n",
                         "OK", 5000))
    {
        USB_SendString("CONTENT-TYPE CONFIGURATION FAILED!\r\n");
        return 0;
    }

    snprintf(cmd, sizeof(cmd), "AT+HTTPDATA=%u,10000\r\n", (unsigned int)len);

    if (!GSM_SendCommand(cmd, "DOWNLOAD", 5000))
    {
        USB_SendString("HTTPDATA COMMAND FAILED!\r\n");
        return 0;
    }

    /* Modem is waiting for exactly len bytes */

    if (HAL_UART_Transmit(&huart1, (uint8_t *)body, (uint16_t)len, 3000) != HAL_OK)
    {
        USB_SendString("POST BODY TRANSMISSION FAILED!\r\n");
        return 0;
    }

    if (!GSM_WaitFor("OK", 12000, response, sizeof(response)))
    {
        USB_SendString("POST BODY NOT ACCEPTED BY MODEM!\r\n");
        USB_SendString(response);
        return 0;
    }

    USB_SendString("\r\nPOST BODY:\r\n");
    USB_SendString(body);
    USB_SendString("\r\n");

    if (!GSM_SendCommand("AT+HTTPACTION=1\r\n", "OK", 5000))
    {
        USB_SendString("HTTPACTION COMMAND FAILED!\r\n");
        return 0;
    }

    USB_SendString("\r\nWAITING FOR THINGSPEAK RESPONSE...\r\n");

    if (!GSM_CaptureHttpResponse(response, sizeof(response), 65000))
    {
        USB_SendString("HTTP RESPONSE TIMEOUT!\r\n");
        return 0;
    }

    USB_SendString("\r\nHTTP RESULT:\r\n");
    USB_SendString(response);

    http_action = strstr(response, "+HTTPACTION:");

    if ((http_action == NULL) ||
        (sscanf(http_action, "+HTTPACTION: %d,%d,%d",
                &http_method, &http_status, &response_length) != 3))
    {
        USB_SendString("INVALID HTTPACTION RESPONSE!\r\n");
        return 0;
    }

    if ((http_method != 1) || (http_status != 200))
    {
        snprintf(status_msg, sizeof(status_msg),
                 "THINGSPEAK HTTP STATUS: %d (expected 200)\r\n",
                 http_status);
        USB_SendString(status_msg);
        return 0;
    }

    /* Read the entry ID that ThingSpeak returns */

    if (!GSM_SendCommandEx("AT+HTTPREAD\r\n", "OK", 10000,
                           read_response, sizeof(read_response)))
    {
        USB_SendString("HTTPREAD FAILED!\r\n");
        return 0;
    }

    entry_id = ParseEntryId(read_response);

    if (entry_id == 0)
    {
        USB_SendString("THINGSPEAK REJECTED THE UPDATE (entry ID 0).\r\n"
                       "Check the API key and the 15 s rate limit.\r\n");
        return 0;
    }

    USB_SendString("\r\nTHINGSPEAK UPDATE COMPLETE!\r\n");
    return 1;

body_error:
    USB_SendString("ERROR: POST BODY BUFFER TOO SMALL!\r\n");
    return 0;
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

    HAL_Init();

    SystemClock_Config();

    MX_GPIO_Init();
    MX_SPI1_Init();
    MX_USB_DEVICE_Init();
    MX_I2C1_Init();
    MX_USART1_UART_Init();

    /* USER CODE BEGIN 2 */

    uint8_t lora_ready = 0;
    uint8_t sensor_ready = 0;

    uint8_t have_sensor_data = 0;
    uint8_t new_lora_data = 0;       /* valid, parsed packet waiting to upload */
    uint8_t ever_received = 0;

    uint8_t gprs_ready = 0;
    uint8_t http_ready = 0;
    uint8_t upload_failures = 0;
    uint8_t last_upload_failed = 0;

    uint8_t version;

    uint8_t rx_data[LORA_BUFFER_SIZE];
    uint8_t rx_length = 0;
    uint8_t result;

    AHT20_t env = {0};
    CollarData_t collar;

    uint32_t rx_ok = 0, rx_parse_fail = 0, rx_crc = 0, rx_other = 0;
    uint32_t up_ok = 0, up_fail = 0;

    uint32_t last_sensor_read;
    uint32_t last_upload_tick;
    uint32_t last_status_tick;
    uint32_t last_valid_packet_tick = 0;

    char debug_message[260];

    memset(&collar, 0, sizeof(collar));

    HAL_Delay(1500);

    USB_SendString("\r\n================================\r\n");
    USB_SendString("LIVESTOCK BASE STATION\r\n");
    USB_SendString("LoRa + AHT20 + SIM800L + THINGSPEAK\r\n");
    USB_SendString("================================\r\n");

    /* ---------------- LoRa ---------------- */

    USB_SendString("\r\nCHECKING LORA RADIO...\r\n");

    version = LoRa_ReadVersion();

    snprintf(debug_message, sizeof(debug_message),
             "SX1276 Version: 0x%02X\r\n", version);
    USB_SendString(debug_message);

    if (version == 0x12U)
    {
        USB_SendString("RADIO DETECTED SUCCESSFULLY.\r\n");
        USB_SendString("INITIALIZING LORA RECEIVER...\r\n");

        if (LoRa_Init())
        {
            lora_ready = 1U;
            USB_SendString("LORA INITIALIZED SUCCESSFULLY!\r\n");
        }
        else
        {
            USB_SendString("ERROR: LORA INITIALIZATION FAILED!\r\n");
        }
    }
    else
    {
        USB_SendString("ERROR: LORA RADIO NOT DETECTED!\r\n");
    }

    /* ---------------- AHT20 ---------------- */

    USB_SendString("\r\nINITIALIZING AHT20...\r\n");

    HAL_Delay(1000);

    if (AHT20_Init(&hi2c1) == HAL_OK)
    {
        sensor_ready = 1U;
        USB_SendString("AHT20 INITIALIZED SUCCESSFULLY!\r\n");
    }
    else
    {
        USB_SendString("AHT20 INITIALIZATION FAILED!\r\n"
                       "(collar data will still be uploaded)\r\n");
    }

    /* ---------------- SIM800L ---------------- */

    HAL_Delay(2000);

    gprs_ready = GSM_InitGPRS();

    if (gprs_ready)
    {
        http_ready = GSM_InitHTTP();
    }
    else
    {
        USB_SendString("\r\nGPRS CONNECTION FAILED. "
                       "WILL RETRY WHEN COLLAR DATA IS READY.\r\n");
    }

    last_sensor_read = HAL_GetTick();
    last_upload_tick = HAL_GetTick();
    last_status_tick = HAL_GetTick();

    USB_SendString("\r\nSYSTEM ENTERING MAIN LOOP...\r\n"
                   "Uploads happen ONLY after a valid collar packet.\r\n");

    /* USER CODE END 2 */

    /* USER CODE BEGIN WHILE */

    while (1)
    {
        /* =================================================
           AHT20 SENSOR READING (every 6 s)
           ================================================= */

        if ((sensor_ready == 1U) &&
            ((HAL_GetTick() - last_sensor_read) >= SENSOR_INTERVAL_MS))
        {
            last_sensor_read = HAL_GetTick();

            if (AHT20_Read(&hi2c1, &env) == HAL_OK)
            {
                have_sensor_data = 1U;

                snprintf(debug_message, sizeof(debug_message),
                         "\r\n--- BASE STATION ENVIRONMENT ---\r\n"
                         "Temperature: %.2f C\r\n"
                         "Humidity: %.2f %%\r\n",
                         env.Temperature,
                         env.Humidity);

                USB_SendString(debug_message);
            }
            else
            {
                USB_SendString("ERROR: AHT20 MEASUREMENT FAILED!\r\n");
            }
        }

        /* =================================================
           LORA PACKET RECEPTION
           ================================================= */

        if (lora_ready == 1U)
        {
            rx_length = 0U;

            result = LoRa_Receive(rx_data, &rx_length, 100);

            if (result == 1U)
            {
                if (rx_length < LORA_BUFFER_SIZE)
                {
                    CollarData_t parsed;
                    const char *why = "unknown";

                    rx_data[rx_length] = '\0';

                    USB_SendString("\r\n----------------------------\r\n");
                    USB_SendString("PACKET RECEIVED!\r\n");

                    snprintf(debug_message, sizeof(debug_message),
                             "Payload length: %u bytes\r\n", rx_length);
                    USB_SendString(debug_message);

                    snprintf(debug_message, sizeof(debug_message),
                             "Message: %s\r\n", (char *)rx_data);
                    USB_SendString(debug_message);

                    if (ParseLoRaPacket((char *)rx_data, &parsed, &why))
                    {
                        rx_ok++;
                        collar = parsed;
                        new_lora_data = 1U;
                        ever_received = 1U;
                        last_valid_packet_tick = HAL_GetTick();

                        snprintf(debug_message, sizeof(debug_message),
                                 "PARSE OK - packet accepted.\r\n"
                                 "Activity: %s (code %u)\r\n"
                                 "Confidence: %.2f %%\r\n"
                                 "Temperature: %.2f C\r\n"
                                 "Battery: %.2f V / %u %%\r\n"
                                 "Samples: %lu\r\n",
                                 collar.activity,
                                 (unsigned int)ActivityToCode(collar.activity),
                                 collar.confidence,
                                 collar.temperature,
                                 collar.battery_voltage,
                                 (unsigned int)collar.battery_percentage,
                                 (unsigned long)collar.samples);

                        USB_SendString(debug_message);
                    }
                    else
                    {
                        rx_parse_fail++;

                        snprintf(debug_message, sizeof(debug_message),
                                 "PARSE FAILED: %s\r\n"
                                 "PACKET REJECTED - NOT UPLOADED.\r\n",
                                 why);

                        USB_SendString(debug_message);
                    }

                    USB_SendString("----------------------------\r\n");
                }
                else
                {
                    rx_other++;
                    USB_SendString("ERROR: LORA PACKET TOO LONG - REJECTED!\r\n");
                }
            }
            else if (result == 2U)
            {
                rx_crc++;
                USB_SendString("LORA PACKET CRC ERROR - CORRUPTED PACKET IGNORED!\r\n");
            }
            else if (result > 2U)
            {
                rx_other++;

                snprintf(debug_message, sizeof(debug_message),
                         "LORA RECEIVER ERROR: %u\r\n", result);
                USB_SendString(debug_message);
            }
            /* result == 0: nothing received in this 100 ms window */
        }

        /* =================================================
           RECEIVER STATUS (every 10 s)
           ================================================= */

        if ((HAL_GetTick() - last_status_tick) >= STATUS_INTERVAL_MS)
        {
            last_status_tick = HAL_GetTick();

            if (lora_ready == 0U)
            {
                USB_SendString("\r\nSTATUS: LORA RADIO NOT READY - "
                               "NO COLLAR DATA CAN BE RECEIVED. RETRYING INIT...\r\n");

                if ((LoRa_ReadVersion() == 0x12U) && LoRa_Init())
                {
                    lora_ready = 1U;
                    USB_SendString("LORA INITIALIZED SUCCESSFULLY!\r\n");
                }
            }
            else if (ever_received == 0U)
            {
                snprintf(debug_message, sizeof(debug_message),
                         "\r\nSTATUS: NO VALID COLLAR PACKET RECEIVED YET "
                         "(listening for %lu s)\r\n",
                         (unsigned long)(HAL_GetTick() / 1000U));
                USB_SendString(debug_message);
            }
            else
            {
                uint32_t age_ms = HAL_GetTick() - last_valid_packet_tick;

                if (age_ms >= COLLAR_TIMEOUT_MS)
                {
                    snprintf(debug_message, sizeof(debug_message),
                             "\r\nWARNING: NO VALID COLLAR DATA FOR %lu s\r\n",
                             (unsigned long)(age_ms / 1000U));
                }
                else
                {
                    snprintf(debug_message, sizeof(debug_message),
                             "\r\nSTATUS: collar OK, last valid packet %lu s ago\r\n",
                             (unsigned long)(age_ms / 1000U));
                }

                USB_SendString(debug_message);
            }

            snprintf(debug_message, sizeof(debug_message),
                     "RX: ok=%lu parse_fail=%lu crc_err=%lu other=%lu | "
                     "UPLOAD: ok=%lu fail=%lu | pending=%u\r\n",
                     (unsigned long)rx_ok,
                     (unsigned long)rx_parse_fail,
                     (unsigned long)rx_crc,
                     (unsigned long)rx_other,
                     (unsigned long)up_ok,
                     (unsigned long)up_fail,
                     (unsigned int)new_lora_data);

            USB_SendString(debug_message);
        }

        /* =================================================
           THINGSPEAK UPLOAD

           Only runs when a VALID, PARSED collar packet is waiting.
           On failure the packet is kept and the upload is retried
           every RETRY_INTERVAL_MS until it succeeds (or a newer
           valid packet replaces it).
           ================================================= */

        if (new_lora_data == 1U)
        {
            uint32_t wait_ms = (last_upload_failed == 1U) ?
                               RETRY_INTERVAL_MS : UPLOAD_INTERVAL_MS;

            if ((HAL_GetTick() - last_upload_tick) >= wait_ms)
            {
                last_upload_tick = HAL_GetTick();

                /* Re-open the connection if it is down */
                if (http_ready == 0U)
                {
                    gprs_ready = GSM_InitGPRS();

                    if (gprs_ready)
                    {
                        http_ready = GSM_InitHTTP();
                    }
                }

                if (http_ready == 1U)
                {
                    if (have_sensor_data == 0U)
                    {
                        USB_SendString("\r\nNOTE: NO AHT20 READING YET - "
                                       "UPLOADING COLLAR DATA ONLY.\r\n");
                    }

                    if (ThingSpeak_Upload(&collar,
                                          have_sensor_data,
                                          env.Temperature,
                                          env.Humidity))
                    {
                        up_ok++;
                        new_lora_data = 0U;
                        upload_failures = 0U;
                        last_upload_failed = 0U;

                        USB_SendString("\r\nUPLOAD SUCCESSFUL!\r\n");
                    }
                    else
                    {
                        up_fail++;
                        upload_failures++;
                        last_upload_failed = 1U;

                        USB_SendString("\r\nUPLOAD FAILED - COLLAR DATA KEPT, "
                                       "WILL RETRY IN 15 s.\r\n");

                        if (upload_failures >= MAX_UPLOAD_FAILURES)
                        {
                            USB_SendString("TOO MANY FAILURES - "
                                           "REINITIALIZING GPRS.\r\n");
                            http_ready = 0U;
                            upload_failures = 0U;
                        }
                    }
                }
                else
                {
                    up_fail++;
                    last_upload_failed = 1U;

                    USB_SendString("\r\nUPLOAD SKIPPED: NO GPRS/HTTP CONNECTION. "
                                   "COLLAR DATA KEPT, WILL RETRY IN 15 s.\r\n");
                }
            }
        }

        HAL_Delay(5);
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /* PLL runs only to give USB its 48 MHz clock (PLLQ) */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /* Same as the working receiver: CPU and buses on HSI (16 MHz) */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}


/**
  * @brief I2C1 Initialization Function
  */
static void MX_I2C1_Init(void)
{
    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = 100000;
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    {
        Error_Handler();
    }
}


/**
  * @brief SPI1 Initialization Function
  */
static void MX_SPI1_Init(void)
{
    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 10;

    if (HAL_SPI_Init(&hspi1) != HAL_OK)
    {
        Error_Handler();
    }
}


/**
  * @brief USART1 Initialization Function
  */
static void MX_USART1_UART_Init(void)
{
    huart1.Instance = USART1;
    huart1.Init.BaudRate = 9600;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.Parity = UART_PARITY_NONE;
    huart1.Init.Mode = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart1) != HAL_OK)
    {
        Error_Handler();
    }
}


/**
  * @brief GPIO Initialization Function
  */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);

    /* PA4 */
    GPIO_InitStruct.Pin = GPIO_PIN_4;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PB0 */
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* PB1 */
    GPIO_InitStruct.Pin = GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}


/* USER CODE BEGIN 4 */

/* USER CODE END 4 */


/**
  * @brief  This function is executed in case of error occurrence.
  */
void Error_Handler(void)
{
    __disable_irq();

    while (1)
    {
    }
}


#ifdef USE_FULL_ASSERT

void assert_failed(uint8_t *file, uint32_t line)
{
    /* User can add implementation here. */
}

#endif
