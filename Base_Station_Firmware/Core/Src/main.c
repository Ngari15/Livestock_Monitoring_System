/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Livestock base station
  *                   LoRa collar receiver + AHT20 + SIM800L + MQTT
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

/* ---------------- MQTT BROKER SETTINGS ----------------

   ThingSpeak MQTT is plain TCP on port 1883, QoS 0 only.
*/
#define MQTT_BROKER_HOST        "mqtt3.thingspeak.com"
#define MQTT_BROKER_PORT        "1883"
#define MQTT_CLIENT_ID          "KxIRBSshAQIJHzwEChYdASs"
#define MQTT_USERNAME           "KxIRBSshAQIJHzwEChYdASs"   /* "" = no login      */
#define MQTT_PASSWORD           "E6qBKORvwco0IZguqVWum7vQ"

#define MQTT_KEEPALIVE_S        120U     /* told to the broker in CONNECT    */
#define MQTT_PING_INTERVAL_MS   60000U   /* ping if nothing sent for this    */

/* 1 = ThingSpeak topic + "field1=..&field2=.." payload
   0 = any other broker: JSON payload on MQTT_JSON_TOPIC */
#define MQTT_FORMAT_THINGSPEAK  1
#define THINGSPEAK_CHANNEL_ID   "3594168"
#define MQTT_JSON_TOPIC         "livestock/basestation/data"

/* ---------------- MOBILE DATA (SIM800L) ---------------- */
#define GPRS_APN                "safaricom"
#define GPRS_APN_USER           ""
#define GPRS_APN_PASS           ""

#define LORA_BUFFER_SIZE        129U
#define ACTIVITY_BUFFER_SIZE    24U

#define SENSOR_INTERVAL_MS      10000U
#define UPLOAD_INTERVAL_MS      30000U   /* gap between successful uploads  */
#define RETRY_INTERVAL_MS       15000U   /* gap after a failed upload       */
#define STATUS_INTERVAL_MS      10000U   /* receiver status line            */
#define COLLAR_TIMEOUT_MS       30000U   /* warn if no valid packet for this*/
#define MAX_UPLOAD_FAILURES     3U       /* then re-open GPRS + MQTT        */

/*
   ThingSpeak channel mapping (MQTT payload field1..field8, plus status = activity name):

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

            if ((strstr(response, "ERROR") != NULL) ||
                (strstr(response, "FAIL") != NULL))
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


/* Open the GPRS data connection for the modem's TCP/IP stack. */
static uint8_t GSM_InitGPRS(void)
{
    char cmd[96];

    USB_SendString("\r\n================================\r\n");
    USB_SendString("SIM800L GPRS INITIALIZATION\r\n");
    USB_SendString("================================\r\n");

    /* Echo off, so replies and binary MQTT data are not mixed with echo */
    GSM_SendCommand("ATE0\r\n", "OK", 2000);

    /* Drop any old TCP/GPRS context (failure is fine) */
    GSM_SendCommand("AT+CIPSHUT\r\n", "SHUT OK", 10000);

    /* Single TCP connection */
    if (!GSM_SendCommand("AT+CIPMUX=0\r\n", "OK", 3000))
    {
        return 0;
    }

    /* Attach to the GPRS service */
    if (!GSM_SendCommand("AT+CGATT=1\r\n", "OK", 30000))
    {
        return 0;
    }

    snprintf(cmd, sizeof(cmd), "AT+CSTT=\"%s\",\"%s\",\"%s\"\r\n",
             GPRS_APN, GPRS_APN_USER, GPRS_APN_PASS);

    if (!GSM_SendCommand(cmd, "OK", 5000))
    {
        return 0;
    }

    USB_SendString("\r\nOPENING GPRS CONNECTION...\r\n");

    if (!GSM_SendCommand("AT+CIICR\r\n", "OK", 85000))
    {
        return 0;
    }

    /* Returns the IP address (no "OK"), so wait for the dots in it */
    if (!GSM_SendCommand("AT+CIFSR\r\n", ".", 5000))
    {
        return 0;
    }

    USB_SendString("\r\nGPRS CONNECTION READY!\r\n");
    return 1;
}


/* =========================================================
   MQTT 3.1.1 (packets built by hand over the modem's TCP socket)
   =========================================================

   CONNECT  0x10 ... -> broker answers CONNACK  20 02 xx rc
   PUBLISH  0x30 ... (QoS 0, no answer from the broker)
   PINGREQ  C0 00    -> broker answers PINGRESP D0 00

   IMPORTANT: no USB printing between sending a packet and reading
   the broker's reply - at 9600 baud the reply can arrive immediately
   and a 20 ms USB print would make the UART overrun and lose it.
*/

static int FindBytes(const uint8_t *buf, uint16_t len,
                     const uint8_t *pat, uint8_t plen)
{
    uint16_t i;

    if (len < plen)
    {
        return -1;
    }

    for (i = 0; i <= (uint16_t)(len - plen); i++)
    {
        if (memcmp(buf + i, pat, plen) == 0)
        {
            return (int)i;
        }
    }

    return -1;
}


/* Wait for a binary pattern plus `extra` bytes after it (copied to out). */
static uint8_t GSM_WaitForBytes(const uint8_t *pat, uint8_t plen, uint8_t extra,
                                uint32_t timeout, uint8_t *out)
{
    uint8_t  buf[96];
    uint16_t count = 0;
    uint8_t  byte;
    int      idx;
    uint32_t start = HAL_GetTick();

    while ((HAL_GetTick() - start) < timeout)
    {
        if (HAL_UART_Receive(&huart1, &byte, 1, 50) == HAL_OK)
        {
            if (count < sizeof(buf))
            {
                buf[count++] = byte;
            }
            else
            {
                memmove(buf, buf + 1, sizeof(buf) - 1U);
                buf[sizeof(buf) - 1U] = byte;
            }

            idx = FindBytes(buf, count, pat, plen);

            if ((idx >= 0) &&
                (((uint16_t)idx + plen + extra) <= count))
            {
                memcpy(out, buf + idx, (size_t)plen + extra);
                return 1;
            }
        }
    }

    return 0;
}


/* Send raw bytes through the open TCP connection (AT+CIPSEND). */
static uint8_t MQTT_SendRaw(const uint8_t *data, uint16_t len)
{
    char cmd[32];
    char resp[64];

    snprintf(cmd, sizeof(cmd), "AT+CIPSEND=%u\r\n", (unsigned int)len);

    if (!GSM_SendCommand(cmd, ">", 5000))
    {
        return 0;
    }

    if (HAL_UART_Transmit(&huart1, (uint8_t *)data, len, 3000) != HAL_OK)
    {
        return 0;
    }

    /* No USB printing here - see the note above */
    return GSM_WaitFor("SEND OK", 10000, resp, sizeof(resp));
}


static uint16_t Mqtt_PutString(uint8_t *p, const char *str)
{
    uint16_t n = (uint16_t)strlen(str);

    p[0] = (uint8_t)(n >> 8);
    p[1] = (uint8_t)(n & 0xFFU);
    memcpy(p + 2, str, n);

    return (uint16_t)(n + 2U);
}


static uint8_t Mqtt_PutRemainingLength(uint8_t *p, uint16_t rl)
{
    uint8_t n = 0;

    do
    {
        uint8_t b = (uint8_t)(rl % 128U);
        rl = (uint16_t)(rl / 128U);

        if (rl > 0U)
        {
            b |= 0x80U;
        }

        p[n++] = b;

    } while (rl > 0U);

    return n;
}


static uint16_t Mqtt_BuildConnect(uint8_t *buf, uint16_t size)
{
    uint8_t  has_auth = (MQTT_USERNAME[0] != '\0') ? 1U : 0U;
    uint8_t  flags = 0x02U;                      /* clean session */
    uint16_t rl = 10U + 2U + (uint16_t)strlen(MQTT_CLIENT_ID);
    uint16_t pos = 0;

    if (has_auth)
    {
        flags |= 0xC0U;                          /* username + password */
        rl = (uint16_t)(rl + 2U + strlen(MQTT_USERNAME)
                           + 2U + strlen(MQTT_PASSWORD));
    }

    if ((uint32_t)rl + 3U > size)
    {
        return 0;
    }

    buf[pos++] = 0x10U;                          /* CONNECT */
    pos = (uint16_t)(pos + Mqtt_PutRemainingLength(buf + pos, rl));

    buf[pos++] = 0x00U; buf[pos++] = 0x04U;      /* protocol name "MQTT" */
    buf[pos++] = 'M';   buf[pos++] = 'Q';
    buf[pos++] = 'T';   buf[pos++] = 'T';
    buf[pos++] = 0x04U;                          /* protocol level 3.1.1 */
    buf[pos++] = flags;
    buf[pos++] = (uint8_t)(MQTT_KEEPALIVE_S >> 8);
    buf[pos++] = (uint8_t)(MQTT_KEEPALIVE_S & 0xFFU);

    pos = (uint16_t)(pos + Mqtt_PutString(buf + pos, MQTT_CLIENT_ID));

    if (has_auth)
    {
        pos = (uint16_t)(pos + Mqtt_PutString(buf + pos, MQTT_USERNAME));
        pos = (uint16_t)(pos + Mqtt_PutString(buf + pos, MQTT_PASSWORD));
    }

    return pos;
}


static uint16_t Mqtt_BuildPublish(uint8_t *buf, uint16_t size,
                                  const char *topic, const char *payload)
{
    uint16_t tl = (uint16_t)strlen(topic);
    uint16_t pl = (uint16_t)strlen(payload);
    uint32_t rl = 2UL + tl + pl;                 /* QoS 0: no packet ID */
    uint16_t pos = 0;

    if ((rl > 16383UL) || ((rl + 3UL) > size))
    {
        return 0;
    }

    buf[pos++] = 0x30U;                          /* PUBLISH, QoS 0 */
    pos = (uint16_t)(pos + Mqtt_PutRemainingLength(buf + pos, (uint16_t)rl));
    pos = (uint16_t)(pos + Mqtt_PutString(buf + pos, topic));
    memcpy(buf + pos, payload, pl);
    pos = (uint16_t)(pos + pl);

    return pos;
}


static const char *Mqtt_ConnackText(uint8_t rc)
{
    switch (rc)
    {
        case 1:  return "unacceptable protocol version";
        case 2:  return "client ID rejected";
        case 3:  return "broker unavailable";
        case 4:  return "bad username or password";
        case 5:  return "not authorised";
        default: return "unknown";
    }
}


/* Open the TCP socket to the broker and start an MQTT session. */
static uint8_t MQTT_Connect(void)
{
    static const uint8_t connack[2] = {0x20, 0x02};

    uint8_t  packet[256];
    uint8_t  ack[4];
    uint16_t len;
    char     msg[80];

    USB_SendString("\r\nOPENING MQTT SESSION...\r\n");

    /* Close any old socket (failure is fine) */
    GSM_SendCommand("AT+CIPCLOSE\r\n", "CLOSE OK", 3000);

    if (!GSM_SendCommand("AT+CIPSTART=\"TCP\",\"" MQTT_BROKER_HOST
                         "\",\"" MQTT_BROKER_PORT "\"\r\n",
                         "CONNECT OK", 30000))
    {
        USB_SendString("TCP CONNECTION TO BROKER FAILED!\r\n");
        return 0;
    }

    len = Mqtt_BuildConnect(packet, sizeof(packet));

    if (len == 0U)
    {
        USB_SendString("ERROR: MQTT CONNECT PACKET TOO LARGE!\r\n");
        return 0;
    }

    if (!MQTT_SendRaw(packet, len))
    {
        USB_SendString("FAILED TO SEND MQTT CONNECT!\r\n");
        return 0;
    }

    /* Read CONNACK straight away (no USB printing before this) */
    if (!GSM_WaitForBytes(connack, 2, 2, 8000, ack))
    {
        USB_SendString("NO CONNACK FROM BROKER!\r\n");
        return 0;
    }

    if (ack[3] != 0U)
    {
        snprintf(msg, sizeof(msg),
                 "BROKER REFUSED CONNECTION: code %u (%s)\r\n",
                 (unsigned int)ack[3], Mqtt_ConnackText(ack[3]));
        USB_SendString(msg);
        return 0;
    }

    USB_SendString("MQTT SESSION OPEN (CONNACK ACCEPTED).\r\n");
    return 1;
}


/* PINGREQ / PINGRESP round trip: proves the broker is still there. */
static uint8_t MQTT_Ping(void)
{
    static const uint8_t pingreq[2]  = {0xC0, 0x00};
    static const uint8_t pingresp[2] = {0xD0, 0x00};
    uint8_t ack[2];

    if (!MQTT_SendRaw(pingreq, 2))
    {
        return 0;
    }

    return GSM_WaitForBytes(pingresp, 2, 0, 5000, ack);
}


/* QoS 0 PUBLISH, then a ping to confirm the broker is still answering. */
static uint8_t MQTT_Publish(const char *topic, const char *payload)
{
    uint8_t  packet[320];
    uint16_t len = Mqtt_BuildPublish(packet, sizeof(packet), topic, payload);

    if (len == 0U)
    {
        USB_SendString("ERROR: MQTT PUBLISH PACKET TOO LARGE!\r\n");
        return 0;
    }

    if (!MQTT_SendRaw(packet, len))
    {
        USB_SendString("MQTT PUBLISH COULD NOT BE SENT!\r\n");
        return 0;
    }

    /* QoS 0 has no acknowledgement, so verify the session is alive */
    if (!MQTT_Ping())
    {
        USB_SendString("BROKER DID NOT ANSWER THE CONNECTION CHECK!\r\n");
        return 0;
    }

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
   MQTT PAYLOAD BUILDING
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


/*
   Builds the topic and payload from the latest collar packet and the
   base station reading, then publishes them.

   have_base : 1 to include the base station temperature and humidity
*/
static uint8_t MQTT_PublishData(const CollarData_t *collar,
                                uint8_t have_base,
                                float base_temperature,
                                float base_humidity)
{
    char   topic[64];
    char   payload[260];
    size_t len = 0;
    const char *body = payload;

#if (MQTT_FORMAT_THINGSPEAK == 1)

    /* Payload: field1=..&field2=..&...&status=<activity> */

    snprintf(topic, sizeof(topic), "channels/%s/publish", THINGSPEAK_CHANNEL_ID);

    if (have_base &&
        !AppendF(payload, sizeof(payload), &len,
                 "&field1=%.2f&field2=%.2f", base_temperature, base_humidity))
    {
        goto too_long;
    }

    if (!AppendF(payload, sizeof(payload), &len,
                 "&field3=%.2f&field4=%u&field5=%.2f&field6=%lu"
                 "&field7=%.2f&field8=%u&status=%s",
                 collar->temperature,
                 (unsigned int)ActivityToCode(collar->activity),
                 collar->confidence,
                 (unsigned long)collar->samples,
                 collar->battery_voltage,
                 (unsigned int)collar->battery_percentage,
                 collar->activity))
    {
        goto too_long;
    }

    body = payload + 1;                          /* skip the leading '&' */

#else

    /* Payload: JSON object on MQTT_JSON_TOPIC */

    snprintf(topic, sizeof(topic), "%s", MQTT_JSON_TOPIC);

    if (!AppendF(payload, sizeof(payload), &len, "{"))
    {
        goto too_long;
    }

    if (have_base &&
        !AppendF(payload, sizeof(payload), &len,
                 "\"base_temp\":%.2f,\"base_hum\":%.2f,",
                 base_temperature, base_humidity))
    {
        goto too_long;
    }

    if (!AppendF(payload, sizeof(payload), &len,
                 "\"collar_temp\":%.2f,\"activity\":\"%s\",\"activity_code\":%u,"
                 "\"confidence\":%.2f,\"samples\":%lu,"
                 "\"battery_v\":%.2f,\"battery_pct\":%u}",
                 collar->temperature,
                 collar->activity,
                 (unsigned int)ActivityToCode(collar->activity),
                 collar->confidence,
                 (unsigned long)collar->samples,
                 collar->battery_voltage,
                 (unsigned int)collar->battery_percentage))
    {
        goto too_long;
    }

#endif

    USB_SendString("\r\nPUBLISHING TO MQTT BROKER...\r\nTopic: ");
    USB_SendString(topic);
    USB_SendString("\r\nPayload: ");
    USB_SendString(body);
    USB_SendString("\r\n");

    return MQTT_Publish(topic, body);

too_long:
    USB_SendString("ERROR: MQTT PAYLOAD BUFFER TOO SMALL!\r\n");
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
    uint8_t mqtt_ready = 0;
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
    uint32_t last_mqtt_activity = 0;

    char debug_message[260];

    memset(&collar, 0, sizeof(collar));

    HAL_Delay(1500);

    USB_SendString("\r\n================================\r\n");
    USB_SendString("LIVESTOCK BASE STATION\r\n");
    USB_SendString("LoRa + AHT20 + SIM800L + MQTT\r\n");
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
        mqtt_ready = MQTT_Connect();

        if (mqtt_ready)
        {
            last_mqtt_activity = HAL_GetTick();
        }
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
                     "MQTT: ok=%lu fail=%lu | pending=%u\r\n",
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
           MQTT KEEP-ALIVE

           If nothing has been sent for a while, ping the broker so it
           does not drop the session. A failed ping marks the session
           as closed so it is reopened before the next publish.
           ================================================= */

        if ((mqtt_ready == 1U) &&
            ((HAL_GetTick() - last_mqtt_activity) >= MQTT_PING_INTERVAL_MS))
        {
            if (MQTT_Ping())
            {
                last_mqtt_activity = HAL_GetTick();
                USB_SendString("\r\nMQTT KEEP-ALIVE OK.\r\n");
            }
            else
            {
                mqtt_ready = 0U;
                USB_SendString("\r\nMQTT KEEP-ALIVE FAILED - "
                               "SESSION WILL BE REOPENED.\r\n");
            }
        }

        /* =================================================
           MQTT PUBLISH

           Only runs when a VALID, PARSED collar packet is waiting.
           On failure the packet is kept and the publish is retried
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

                /* Bring the connection up if needed: GPRS first, then MQTT */
                if (gprs_ready == 0U)
                {
                    gprs_ready = GSM_InitGPRS();
                    mqtt_ready = 0U;
                }

                if ((gprs_ready == 1U) && (mqtt_ready == 0U))
                {
                    mqtt_ready = MQTT_Connect();

                    if (mqtt_ready)
                    {
                        last_mqtt_activity = HAL_GetTick();
                    }
                }

                if (mqtt_ready == 1U)
                {
                    if (have_sensor_data == 0U)
                    {
                        USB_SendString("\r\nNOTE: NO AHT20 READING YET - "
                                       "PUBLISHING COLLAR DATA ONLY.\r\n");
                    }

                    if (MQTT_PublishData(&collar,
                                         have_sensor_data,
                                         env.Temperature,
                                         env.Humidity))
                    {
                        up_ok++;
                        new_lora_data = 0U;
                        upload_failures = 0U;
                        last_upload_failed = 0U;
                        last_mqtt_activity = HAL_GetTick();

                        USB_SendString("\r\nMQTT PUBLISH SUCCESSFUL!\r\n");
                    }
                    else
                    {
                        up_fail++;
                        upload_failures++;
                        last_upload_failed = 1U;
                        mqtt_ready = 0U;         /* reopen the session */

                        USB_SendString("\r\nMQTT PUBLISH FAILED - COLLAR DATA KEPT, "
                                       "WILL RETRY IN 15 s.\r\n");
                    }
                }
                else
                {
                    up_fail++;
                    upload_failures++;
                    last_upload_failed = 1U;

                    USB_SendString("\r\nPUBLISH SKIPPED: NO GPRS/MQTT CONNECTION. "
                                   "COLLAR DATA KEPT, WILL RETRY IN 15 s.\r\n");
                }

                if (upload_failures >= MAX_UPLOAD_FAILURES)
                {
                    USB_SendString("TOO MANY FAILURES - "
                                   "REINITIALIZING GPRS AND MQTT.\r\n");
                    gprs_ready = 0U;
                    mqtt_ready = 0U;
                    upload_failures = 0U;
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
