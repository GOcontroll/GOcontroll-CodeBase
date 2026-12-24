/************************************************************************************//**
* \file         GO_communication_esp.h
* \brief        STM32H to ESP32 communication driver (S1 platform only).
*               Implements a framed UART protocol with CRC-16/CCITT integrity.
*               Frame: [SOF0][SOF1][MSG_ID][LEN_LO][LEN_HI][PAYLOAD][CRC_LO][CRC_HI]
*               CRC-16/CCITT: polynomial 0x1021, init 0xFFFF, over MSG_ID+LEN+PAYLOAD.
* \internal
*----------------------------------------------------------------------------------------
*                          C O P Y R I G H T
*----------------------------------------------------------------------------------------
*  Copyright 2024 (c) by GOcontroll      http://www.gocontroll.com   All rights reserved
*
*----------------------------------------------------------------------------------------
*                            L I C E N S E
*----------------------------------------------------------------------------------------
* Permission is hereby granted, free of charge, to any person obtaining a copy of this
* software and associated documentation files (the "Software"), to deal in the Software
* without restriction, including without limitation the rights to use, copy, modify, merge,
* publish, distribute, sublicense, and/or sell copies of the Software, and to permit
* persons to whom the Software is furnished to do so, subject to the following conditions:
*
* The above copyright notice and this permission notice shall be included in all copies or
* substantial portions of the Software.
*
* THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED,
* INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR
* PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE
* FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR
* OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
* DEALINGS IN THE SOFTWARE.
* \endinternal
****************************************************************************************/

#ifndef GO_COMMUNICATION_ESP_H
#define GO_COMMUNICATION_ESP_H

#ifdef __cplusplus
extern "C" {
#endif

/****************************************************************************************
* S1 platform only (STM32H)
*
* Sending frames
* --------------
* All public send functions below (`*_send_*`, `*_set_*`, `*_enable_*`,
* `*_mqtt_publish`, `*_mqtt_subscribe`, `*_mqtt_unsubscribe`) return immediately.
* A frame offered while the previous one is still on the UART waits in a TX
* queue and is sent in the order offered, so calls may follow each other
* directly:
*
*     GO_communication_esp_set_modem_config(apn, pin);
*     GO_communication_esp_enable_lte(true);
*
* A frame is only lost when that queue is full, i.e. when frames are offered
* faster than 115200 baud carries them (a worst-case 519-byte frame takes
* about 45 ms). GO_communication_esp_tx_dropped() counts those.
* See GOcontroll-CodeBase/AGENTS.md rule 11.
****************************************************************************************/
#ifdef GOCONTROLL_STM

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "stm32h5xx_hal.h"

/*==============================================================================================
** Protocol constants — keep identical in stminterface.h on the ESP32 side.
**
** Frame layout: [SOF0][SOF1][MSG_ID][LEN_LO][LEN_HI][PAYLOAD 0..512 bytes][CRC_LO][CRC_HI]
** CRC-16/CCITT: polynomial 0x1021, init 0xFFFF, MSB-first, over MSG_ID+LEN_LO+LEN_HI+PAYLOAD.
==============================================================================================*/

#define ESPIF_SOF0               0xAAu  /**< First start-of-frame byte  */
#define ESPIF_SOF1               0x55u  /**< Second start-of-frame byte */

/** Frame overhead: 2 SOF + 1 MSG_ID + 2 LEN + 2 CRC = 7 bytes. */
#define ESPIF_FRAME_OVERHEAD     7u

/** Maximum payload size. Must match STMIF_MAX_PAYLOAD_LEN on the ESP32 side. */
#define ESPIF_MAX_PAYLOAD_LEN    512u

/*==============================================================================================
** Message identifiers (MSG_ID field, 1 byte).
**
**   0x01–0x0F  Bidirectional utility
**   0x10–0x1F  STM32H → ESP  controller telemetry
**   0x20–0x2F  STM32H → ESP  modem / MQTT / GPS control
**   0x30–0x3F  ESP → STM32H  MQTT events
**   0x40–0x4F  ESP → STM32H  GPS data
**   0x50–0x5F  ESP → STM32H  modem / LTE status
**   0x60–0x7F  service firmware; the application uses only IDENTITY_REQUEST/IDENTITY
**   0x80–0x8F  XCP tunnel to the Bluetooth host (S1-kennisbank s1-uart-esp-stm32 §4.15)
==============================================================================================*/
typedef enum
{
    /* Bidirectional */
    ESPIF_MSG_HEARTBEAT         = 0x01u,  /**< Keep-alive. Payload: none.                     */
    ESPIF_MSG_ACK               = 0x02u,  /**< Acknowledge. Payload: 1 byte (MSG_ID ack'd).   */

    /* STM32H → ESP */
    ESPIF_MSG_STATIC_INFO       = 0x10u,  /**< One-time identity/version snapshot. Payload: 17 bytes fixed. */
    ESPIF_MSG_CYCLIC_INFO       = 0x11u,  /**< Cyclic telemetry (every 200 ms). Payload: 21 bytes fixed.    */
    ESPIF_MSG_APP_CONFIG        = 0x12u,  /**< One-time app configuration. Payload: variable (5 + url_len bytes). */
    ESPIF_MSG_MODEM_CONFIG      = 0x20u,  /**< APN + SIM PIN. Payload: variable.              */
    ESPIF_MSG_LTE_ENABLE        = 0x21u,  /**< Start/stop LTE. Payload: 1 byte (0/1).         */
    ESPIF_MSG_MQTT_CONFIG       = 0x22u,  /**< Broker credentials. Payload: variable.         */
    ESPIF_MSG_MQTT_ENABLE       = 0x23u,  /**< Start/stop MQTT. Payload: 1 byte (0/1).        */
    ESPIF_MSG_MQTT_PUBLISH      = 0x24u,  /**< Outgoing topic+payload. Payload: variable.     */
    ESPIF_MSG_GPS_ENABLE        = 0x25u,  /**< Start/stop GPS. Payload: 1 byte (0/1).         */
    ESPIF_MSG_MQTT_SUBSCRIBE    = 0x26u,  /**< Subscribe to topic. Payload: qos(u8)+topic_len(u8)+topic. */
    ESPIF_MSG_MQTT_UNSUBSCRIBE  = 0x27u,  /**< Unsubscribe from topic. Payload: topic_len(u8)+topic.    */

    /* ESP → STM32H */
    ESPIF_MSG_MQTT_STATUS       = 0x30u,  /**< Broker state. Payload: 1 byte (0/1/2).         */
    ESPIF_MSG_MQTT_RECEIVED     = 0x31u,  /**< Incoming topic+payload. Payload: variable.     */
    ESPIF_MSG_TIME_SYNC         = 0x32u,  /**< RTC time sync. Payload: 7 bytes (year LE + month + day + hour + minute + second). */
    ESPIF_MSG_GPS_DATA          = 0x40u,  /**< GPS fix. Payload: 25 bytes fixed.              */
    ESPIF_MSG_MODEM_STATUS      = 0x50u,  /**< Modem state + IP. Payload: variable.           */

    /* Identity, borrowed from the service link (S1-kennisbank servicemodus-en-updates.md §8).
     * ESP firmware 2.0.0 and later answer IDENTITY_REQUEST in every mode, the application's
     * too; an older ESP does not answer. The ESP follows IDENTITY with a SETTINGS frame
     * (0x78), which the application ignores. */
    ESPIF_MSG_IDENTITY_REQUEST  = 0x61u,  /**< STM32H → ESP: ask for IDENTITY. Payload: none. */
    ESPIF_MSG_IDENTITY          = 0x71u,  /**< ESP → STM32H: INFO TLVs [type][len][value].   */

    /* XCP tunnel: payload = one or more records [len(u8)][XCP packet of len bytes] */
    ESPIF_MSG_XCP_CTO           = 0x80u,  /**< ESP → STM32H: XCP commands from the Bluetooth host.     */
    ESPIF_MSG_XCP_DTO           = 0x81u,  /**< STM32H → ESP: XCP responses and DAQ packets. No ACK.    */
    ESPIF_MSG_XCP_CLOSE         = 0x82u,  /**< ESP → STM32H: the Bluetooth host is gone. Payload: none. */
} EspInterface_MsgId_t;

/*==============================================================================================
** MQTT status values (ESPIF_MSG_MQTT_STATUS payload byte).
==============================================================================================*/
#define ESPIF_MQTT_STATUS_DISCONNECTED   0u
#define ESPIF_MQTT_STATUS_CONNECTING     1u
#define ESPIF_MQTT_STATUS_CONNECTED      2u

/*==============================================================================================
** Modem/LTE status values (ESPIF_MSG_MODEM_STATUS payload byte 0).
==============================================================================================*/
#define ESPIF_MODEM_STATUS_OFF           0u
#define ESPIF_MODEM_STATUS_CONNECTING    1u
#define ESPIF_MODEM_STATUS_CONNECTED     2u

/*==============================================================================================
** INFO TLV types in the ESPIF_MSG_IDENTITY payload (the BT_INFO_* codes of the ESP,
** S1-kennisbank ble-gatt-profile.md §1.7). A type without a value is left out.
==============================================================================================*/
#define ESPIF_INFO_ESP_VERSION           0x0Bu  /**< 3 bytes {major, minor, patch}           */
#define ESPIF_INFO_ESP_SERIAL            0x0Eu  /**< ASCII 12 chars, eFuse MAC as hex        */
#define ESPIF_INFO_CONTROLLER_SERIAL     0x18u  /**< ASCII 1–19 chars, provisioned serial    */

/** Buffer size for the controller serial: 19 characters + terminator. */
#define ESPIF_CONTROLLER_SERIAL_MAXLEN   20u

/*==============================================================================================
** Fixed-format payload structs (packed, little-endian).
** Use memcpy to populate — never dereference a packed pointer to a misaligned buffer.
==============================================================================================*/

/** ESPIF_MSG_STATIC_INFO payload — exactly 17 bytes. Sent once after startup. */
typedef struct __attribute__((packed))
{
    uint32_t slot1;           /**< Module article number in slot 1 (0 = empty)        */
    uint8_t  slot1_sw_major;  /**< Slot 1 module software major version               */
    uint8_t  slot1_sw_minor;  /**< Slot 1 module software minor version               */
    uint8_t  slot1_sw_patch;  /**< Slot 1 module software patch version               */
    uint32_t slot2;           /**< Module article number in slot 2 (0 = empty)        */
    uint8_t  slot2_sw_major;  /**< Slot 2 module software major version               */
    uint8_t  slot2_sw_minor;  /**< Slot 2 module software minor version               */
    uint8_t  slot2_sw_patch;  /**< Slot 2 module software patch version               */
    uint8_t  app_major;       /**< Application firmware major version                 */
    uint8_t  app_minor;       /**< Application firmware minor version                 */
    uint8_t  app_patch;       /**< Application firmware patch version                 */
} EspInterface_StaticInfo_t;

/** ESPIF_MSG_CYCLIC_INFO payload — exactly 21 bytes. Sent every 200 ms. */
typedef struct __attribute__((packed))
{
    uint16_t k15_mv;           /**< K15 (ignition) supply voltage in millivolts       */
    uint16_t k30_mv;           /**< K30 (battery)  supply voltage in millivolts       */
    int16_t  temperature_x10;  /**< ACC sensor temperature × 10 (e.g. 253 = 25.3 °C) */
    uint8_t  can1_bitrate;     /**< CAN1 bit rate: 1=125k 2=250k 3=500k 4=1M 0=unk   */
    uint8_t  can2_bitrate;     /**< CAN2 bit rate: 1=125k 2=250k 3=500k 4=1M 0=unk   */
    uint8_t  can1_busload;     /**< CAN1 bus load in percent (0–100; 0 = not measured)*/
    uint8_t  can2_busload;     /**< CAN2 bus load in percent (0–100; 0 = not measured)*/
    int16_t  accel_x;          /**< Accelerometer X axis in mg (signed)               */
    int16_t  accel_y;          /**< Accelerometer Y axis in mg (signed)               */
    int16_t  accel_z;          /**< Accelerometer Z axis in mg (signed)               */
    uint8_t  cpu_load;         /**< CPU load in percent (0–100)                       */
    uint16_t heap_available;   /**< Free FreeRTOS heap in bytes (capped at 65535)     */
    uint16_t stack_available;  /**< Model task stack high-water mark in bytes          */
} EspInterface_CyclicInfo_t;

/** ESPIF_MSG_APP_CONFIG payload — variable length.
 *  Fixed part: 8 (app_id) + 1 (signing_enabled) + 65 (public_key) + 1 (latest_only) + 1 (url_len) = 76 bytes.
 *  Followed by url_len bytes of the distribution URL string (not null-terminated on the wire). */
typedef struct __attribute__((packed))
{
    uint8_t app_id[8];       /**< 8-char ASCII application identifier, space-padded (e.g. "GOCO    ") */
    uint8_t signing_enabled; /**< 1 = future updates require ECDSA P-256 signature, 0 = unsigned      */
    uint8_t public_key[65];  /**< ECDSA P-256 public key uncompressed (0x04||X||Y); zeroed if signing off */
    uint8_t latest_only;     /**< 1 = app shows only "update to latest" button, 0 = version picker    */
    uint8_t url_len;         /**< Length of the distribution_url string that follows                  */
    /* uint8_t distribution_url[url_len]; — appended after the struct */
} EspInterface_AppConfig_t;

/** ESPIF_MSG_GPS_DATA payload — exactly 25 bytes. */
typedef struct __attribute__((packed))
{
    float    latitude;   /**< Decimal degrees, positive = North */
    float    longitude;  /**< Decimal degrees, positive = East  */
    float    altitude;   /**< Metres above sea level            */
    float    speed;      /**< km/h                              */
    uint32_t utc_time;   /**< HHMMSS as integer                 */
    uint32_t utc_date;   /**< DDMMYY as integer                 */
    uint8_t  valid;      /**< 1 = valid GPS fix                 */
} EspInterface_GpsData_t;

/*==============================================================================================
** MQTT subscribe — per-block data struct.
** Allocate one statically per Subscribe block; pass a pointer to GO_communication_esp_mqtt_sub_register.
==============================================================================================*/
typedef struct
{
    const char        *topic;        /**< Pointer to static topic buffer (null-terminated).  */
    uint8_t           *payload;      /**< Pointer to static receive buffer.                  */
    uint16_t           payload_size; /**< Size of the receive buffer in bytes.               */
    volatile uint16_t  length;       /**< Number of valid bytes in the last received message. */
    volatile uint8_t   new_flag;     /**< Set to 1 by the driver when new data has arrived.   */
} EspInterface_MqttSubData_t;

/*==============================================================================================
** Public API — call from application code
==============================================================================================*/

/**************************************************************************************
** \brief     Initialise the EspInterface module. Stores the UART handle and starts
**            the first HAL_UART_Receive_IT call. Must be called after
**            MX_USARTx_UART_Init().
** \param     huart  Pointer to the HAL UART handle to use for ESP communication.
** \return    none
***************************************************************************************/
void GO_communication_esp_init(UART_HandleTypeDef *huart);

/**************************************************************************************
** \brief     Feed one received byte into the RX state machine. Call this from
**            HAL_UART_RxCpltCallback() when huart matches the configured UART.
**            The function re-arms HAL_UART_Receive_IT before returning.
** \param     huart  Pointer to the HAL UART handle that triggered the callback.
** \return    none
***************************************************************************************/
void GO_communication_esp_uart_rx_callback(UART_HandleTypeDef *huart);

/**************************************************************************************
** \brief     Number of frames to the ESP that were lost because the TX queue was full
**            or the UART refused them. The send functions below return immediately; a
**            frame offered while another is being transmitted waits in that queue.
**            Stays 0 in a healthy application.
** \return    Count since start-up.
***************************************************************************************/
uint32_t GO_communication_esp_tx_dropped(void);

/**************************************************************************************
** \brief     Free space in the TX queue, to hold back traffic that may be skipped (XCP
**            DAQ) before it crowds out the frames that may not.
** \return    Bytes; a frame needs its payload length + ESPIF_FRAME_OVERHEAD + 2.
***************************************************************************************/
uint16_t GO_communication_esp_tx_free(void);

/* --- STM32H → ESP frames --- */

/**************************************************************************************
** \brief     Send XCP packets to the Bluetooth host as one ESPIF_MSG_XCP_DTO frame.
** \param     records  One or more records [len(u8)][XCP packet of len bytes].
** \param     len      Total length in bytes, at most ESPIF_MAX_PAYLOAD_LEN.
** \return    none
***************************************************************************************/
void GO_communication_esp_send_xcp_dto(const uint8_t *records, uint16_t len);

/**************************************************************************************
** \brief     Gather module identity and application version data and send an
**            ESPIF_MSG_STATIC_INFO frame to the ESP. Call once after startup.
** \return    none
***************************************************************************************/
void GO_communication_esp_send_static_info(void);

/**************************************************************************************
** \brief     Gather cyclic telemetry (voltages, temperature, CAN bitrates, IMU,
**            CPU/heap/stack load) and send an ESPIF_MSG_CYCLIC_INFO frame to the ESP.
**            Call periodically, typically every 200 ms.
** \return    none
***************************************************************************************/
void GO_communication_esp_send_cyclic_info(void);

/**************************************************************************************
** \brief     Gather application configuration (app ID and distribution URL) from
**            GO_controller_info and send an ESPIF_MSG_APP_CONFIG frame to the ESP.
**            Call once after startup, immediately after
**            GO_communication_esp_send_static_info().
** \return    none
***************************************************************************************/
void GO_communication_esp_send_app_config(void);

/**************************************************************************************
** \brief     Apply a time-sync payload received from the ESP to the STM32 RTC.
**            A weak default implementation is provided; override in application code
**            if additional post-sync actions are needed.
** \param     year    Full calendar year (e.g. 2025), little-endian on the wire.
** \param     month   Month of year (1–12).
** \param     day     Day of month (1–31).
** \param     hour    Hour of day (0–23).
** \param     minute  Minute of hour (0–59).
** \param     second  Second of minute (0–59).
** \return    none
***************************************************************************************/
void GO_communication_esp_on_time_sync(uint16_t year, uint8_t month, uint8_t day,
                                   uint8_t hour, uint8_t minute, uint8_t second);

/**************************************************************************************
** \brief     Send modem APN and optional SIM PIN to the ESP.
**
**            NOTE — an APN stored in the ESP prevails (ESP firmware 2.0.0 and later,
**            S1-kennisbank servicemodus-en-updates.md §19.4): when the controller was given
**            an APN during provisioning or with the Service Tool, the modem uses that one and
**            the apn sent here is ignored. The SIM PIN sent here still goes first.
** \param     apn      Null-terminated APN string.
** \param     sim_pin  Null-terminated SIM PIN string, or NULL / "" to let the ESP use the PIN
**                     set during commissioning (default 0000). The ESP enters it only when the
**                     SIM asks for one (S1-kennisbank modem-lte-gps.md §2).
** \return    none
***************************************************************************************/
void GO_communication_esp_set_modem_config(const char *apn, const char *sim_pin);

/**************************************************************************************
** \brief     Enable or disable the LTE modem on the ESP.
** \param     enable  true to enable, false to disable.
** \return    none
***************************************************************************************/
void GO_communication_esp_enable_lte(bool enable);

/**************************************************************************************
** \brief     Send MQTT broker settings to the ESP; a running session restarts with them.
**
**            NOTE — the settings sent here prevail. When url names a broker, the ESP uses
**            url, port, user and pass from here as one set, whatever customer broker was
**            stored in the ESP during provisioning or with the Service Tool. Only when url is
**            "" does the ESP use its stored set (S1-kennisbank servicemodus-en-updates.md
**            §19.4, ESP firmware 2.0.0 and later). The two are never mixed. client_id is
**            always taken from here ("" = the controller serial). Not calling this at all is
**            allowed: GO_communication_esp_enable_mqtt(true) then connects with the stored
**            settings. (An ESP before 2.0.0 merges per part, with the values sent here first:
**            S1-kennisbank mqtt.md §2.1.)
** \param     url         Null-terminated broker host or URL ("mqtt://", "mqtts://"); "" = default.
** \param     port        Broker port number; 0 = default.
** \param     user        Null-terminated username; "" = default username and password.
** \param     pass        Null-terminated password, used together with user.
** \param     client_id   Null-terminated client ID; "" = the controller serial number.
** \param     keep_alive  Keep-alive interval in seconds; not used by the ESP.
** \return    none
***************************************************************************************/
void GO_communication_esp_set_mqtt_config(const char *url, uint16_t port,
                                      const char *user, const char *pass,
                                      const char *client_id, uint16_t keep_alive);

/**************************************************************************************
** \brief     Enable or disable the MQTT client on the ESP.
** \param     enable  true to enable, false to disable.
** \return    none
***************************************************************************************/
void GO_communication_esp_enable_mqtt(bool enable);

/**************************************************************************************
** \brief     Request the ESP to publish an MQTT message. topic must be
**            null-terminated. payload may contain binary data.
**            Safe to call from more than one task at the same time (since
**            December 2026): the frame is put together in the TX queue under the
**            TX lock. topic and payload must not change during the call. A topic
**            is cut off at 64 characters; a frame that does not fit
**            ESPIF_MAX_PAYLOAD_LEN (5 + topic length + len) is not sent.
** \param     topic   Null-terminated topic string.
** \param     payload Pointer to the payload data.
** \param     len     Length of the payload in bytes.
** \param     qos     QoS level (0, 1 or 2).
** \param     retain  1 = broker retains the message for new subscribers, 0 = no retain.
** \return    none
***************************************************************************************/
void GO_communication_esp_mqtt_publish(const char *topic, const uint8_t *payload,
                                    uint16_t len, uint8_t qos, uint8_t retain);

/**************************************************************************************
** \brief     Enable or disable the GPS receiver on the ESP/modem.
** \param     enable  true to enable, false to disable.
** \return    none
***************************************************************************************/
void GO_communication_esp_enable_gps(bool enable);

/**************************************************************************************
** \brief     Subscribe to an MQTT topic on the ESP.
** \param     topic  Null-terminated topic string (max 64 chars).
** \param     qos    QoS level (0, 1 or 2).
** \return    none
***************************************************************************************/
void GO_communication_esp_mqtt_subscribe(const char *topic, uint8_t qos);

/**************************************************************************************
** \brief     Register a subscription data block with the driver. The driver will
**            fill sub->payload, sub->length and sub->new_flag whenever a message
**            arrives on sub->topic. Call once at model init before
**            GO_communication_esp_mqtt_subscribe. The pointer must remain valid for
**            the lifetime of the program.
** \param     sub  Pointer to the subscription data struct to register.
** \return    none
***************************************************************************************/
void GO_communication_esp_mqtt_sub_register(EspInterface_MqttSubData_t *sub);

/**************************************************************************************
** \brief     Unsubscribe from an MQTT topic on the ESP.
** \param     topic  Null-terminated topic string (max 64 chars).
** \return    none
***************************************************************************************/
void GO_communication_esp_mqtt_unsubscribe(const char *topic);

/* --- Controller identity --- */

/**************************************************************************************
** \brief     Ask the ESP for its IDENTITY (ESPIF_MSG_IDENTITY_REQUEST). The answer comes
**            asynchronously; read it with GO_communication_esp_get_controller_serial().
**
**            The controller serial is written into the ESP over Bluetooth, with the
**            Deployment Tool (tools/s1_ble.py config --serial) or during provisioning;
**            the ESP keeps it in NVS. Only ESP firmware 2.0.0 and later answer.
**
**            The ESP may still be starting when the application boots, so ask again
**            until GO_communication_esp_identity_received() is true, for instance every
**            few seconds from a task, and give up after a while: an older ESP never
**            answers. Call it from a task, not before osKernelStart().
** \return    none
***************************************************************************************/
void GO_communication_esp_request_identity(void);

/**************************************************************************************
** \brief     Whether an IDENTITY has arrived since start-up, with or without a serial.
** \return    true once the ESP has answered.
***************************************************************************************/
bool GO_communication_esp_identity_received(void);

/**************************************************************************************
** \brief     Copy the controller serial of the last IDENTITY.
** \param     out   Destination; always null-terminated when size > 0.
** \param     size  Size of out; ESPIF_CONTROLLER_SERIAL_MAXLEN holds every serial.
** \return    true when the ESP reported a serial and it fitted in out; false when no
**            IDENTITY arrived yet, the controller has no serial, or out is too small
**            (out is then "").
***************************************************************************************/
bool GO_communication_esp_get_controller_serial(char *out, size_t size);

/*==============================================================================================
** Weak callbacks — override in application code to receive events from the ESP.
==============================================================================================*/

/**************************************************************************************
** \brief     Called from the UART interrupt for every IDENTITY of the ESP, after the
**            driver has taken the controller serial from it. tlvs holds the INFO TLVs
**            [type][len][value] (ESPIF_INFO_*) and is valid only during the call.
** \param     tlvs  The IDENTITY payload.
** \param     len   Its length in bytes.
** \return    none
***************************************************************************************/
void GO_communication_esp_on_identity(const uint8_t *tlvs, uint16_t len);

/**************************************************************************************
** \brief     Called when the ESP reports an MQTT broker connection state change.
** \param     status  ESPIF_MQTT_STATUS_DISCONNECTED / _CONNECTING / _CONNECTED.
** \return    none
***************************************************************************************/
void GO_communication_esp_on_mqtt_status(uint8_t status);

/**************************************************************************************
** \brief     Called from the UART interrupt for every received MQTT message, before
**            the driver writes the registered subscription buffers. Return true to
**            take the message — the driver then writes nothing. The default returns
**            false; GO_communication_mqtt.c overrides it to queue messages once the
**            application calls GO_communication_mqtt_poll(). Runs in interrupt
**            context: keep it short and do not block.
** \return    true when the message was taken.
***************************************************************************************/
bool GO_communication_esp_on_mqtt_message(const char *topic, const uint8_t *payload, uint16_t len);

/**************************************************************************************
** \brief     Called when the ESP sends a GPS fix. gps is valid only for the
**            duration of the callback.
** \param     gps  Pointer to the GPS data struct.
** \return    none
***************************************************************************************/
void GO_communication_esp_on_gps_data(const EspInterface_GpsData_t *gps);

/**************************************************************************************
** \brief     Called when the ESP reports a modem/LTE state change.
** \param     state  ESPIF_MODEM_STATUS_OFF / _CONNECTING / _CONNECTED.
** \param     ip     Null-terminated IP string (empty string when not connected).
** \return    none
***************************************************************************************/
void GO_communication_esp_on_modem_status(uint8_t state, const char *ip);

/**************************************************************************************
** \brief     Called from the UART interrupt for every XCP command the Bluetooth host
**            sent. The default ignores it; GO_xcp.c overrides it to queue the command
**            for the XCP task. Runs in interrupt context: do not block.
** \param     packet  The XCP command packet, valid for the duration of the call.
** \param     len     Its length in bytes (1 or more).
** \return    none
***************************************************************************************/
void GO_communication_esp_on_xcp_cto(const uint8_t *packet, uint8_t len);

/**************************************************************************************
** \brief     Called from the UART interrupt when the Bluetooth host of the XCP tunnel
**            is gone (disconnected or unsubscribed). The default ignores it; GO_xcp.c
**            overrides it to stop the DAQ transmission.
** \return    none
***************************************************************************************/
void GO_communication_esp_on_xcp_close(void);

#endif /* GOCONTROLL_STM */

#ifdef __cplusplus
}
#endif

#endif /* GO_COMMUNICATION_ESP_H */
