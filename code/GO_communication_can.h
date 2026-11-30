/************************************************************************************//**
* \file         GO_communication_can.h
* \brief        Unified CAN communication driver for GOcontroll platforms.
*               Linux: SocketCAN (PF_CAN / SOCK_RAW).
*               S1   : STM32 FDCAN via STM32 HAL.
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

#ifndef GO_COMMUNICATION_CAN_H
#define GO_COMMUNICATION_CAN_H

#ifdef __cplusplus
extern "C" {
#endif

/****************************************************************************************
* S1 platform (STM32 FDCAN via HAL)
****************************************************************************************/
#ifdef GOCONTROLL_STM

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "stm32h5xx_hal.h"
#include "print.h"

/* Baudrate index passed to GO_communication_can_initialize() */
#define CAN125KBPS 0
#define CAN250KBPS 1
#define CAN500KBPS 2
#define CAN1MBPS   3

/* Bit masks used to pack DLC, ExtId and RTR into can_frame.flags */
#define CAN_PACKED_DLC   0b001111
#define CAN_PACKED_EXTID 0b010000
#define CAN_PACKED_RTR   0b100000

/** Compact CAN frame representation used internally by the S1 driver */
struct can_frame {
	uint8_t  data[8];
	uint32_t id;
	uint8_t  flags;  /* DLC (bits 0-3), ExtId (bit 4), RTR (bit 5) */
};

/**************************************************************************************
** \brief     Initialise an FDCAN peripheral (HAL init + global filter). Does NOT
**            start the peripheral; call GO_communication_can_start() afterwards once
**            all callbacks are registered.
** \param     hfdcan   Pointer to the FDCAN handle (Instance must be set by caller).
** \param     baudrate Baudrate index (CAN125KBPS ... CAN1MBPS).
** \param     autort   ENABLE / DISABLE automatic retransmission.
** \return    0 on success, -1 on error.
***************************************************************************************/
int GO_communication_can_initialize(FDCAN_HandleTypeDef *hfdcan, uint32_t baudrate,
                            FunctionalState autort);

/**************************************************************************************
** \brief     Start the FDCAN peripheral and take the transceiver out of silent mode.
**            Call this AFTER all HAL callbacks are registered.
** \param     hfdcan   Pointer to the FDCAN handle (must be initialized with
**                     GO_communication_can_initialize).
** \return    0 on success, -1 on error.
***************************************************************************************/
int GO_communication_can_start(FDCAN_HandleTypeDef *hfdcan);

/**************************************************************************************
** \brief     Pack an FDCAN RX header into the compact can_frame representation.
** \param     frame   Output frame.
** \param     header  FDCAN RX header from HAL_FDCAN_GetRxMessage().
** \return    none
***************************************************************************************/
void GO_communication_can_pack_header(struct can_frame *frame,
                                   FDCAN_RxHeaderTypeDef *header);

/**************************************************************************************
** \brief     Extract the DLC byte count from a packed can_frame.
** \param     frame  Pointer to the packed CAN frame.
** \return    DLC byte count (0-8).
***************************************************************************************/
uint8_t GO_communication_can_packed_dlc(struct can_frame *frame);

/**************************************************************************************
** \brief     Return true when the packed frame carries a 29-bit extended identifier.
** \param     frame  Pointer to the packed CAN frame.
** \return    true if the frame uses an extended (29-bit) identifier, false otherwise.
***************************************************************************************/
bool GO_communication_can_packed_is_ext_id(struct can_frame *frame);

/**************************************************************************************
** \brief     Return true when the packed frame is a Remote Transmission Request.
** \param     frame  Pointer to the packed CAN frame.
** \return    true if the frame is an RTR frame, false otherwise.
***************************************************************************************/
bool GO_communication_can_packed_is_rtr(struct can_frame *frame);

/**************************************************************************************
** \brief     Handle FDCAN error-status interrupt: on bus-off, clears CCCR.INIT to
**            trigger the automatic 128 x 11 recessive-bit recovery sequence.
**            Safe to call from the registered HAL ErrorStatusCallback (ISR context).
** \param     hfdcan         FDCAN handle that raised the error interrupt.
** \param     ErrorStatusITs Error status interrupt flags passed by the HAL callback.
** \return    none
***************************************************************************************/
void GO_communication_can_bus_off_recovery(FDCAN_HandleTypeDef *hfdcan,
                                       uint32_t ErrorStatusITs);

/*==============================================================================================
** Short-name public API — used by generated Simulink code.
** These wrap the GO_communication_can_* functions above and add bitrate bookkeeping.
==============================================================================================*/

int     init_can(FDCAN_HandleTypeDef *hfdcan, uint32_t baudrate, FunctionalState autort);
int     start_can(FDCAN_HandleTypeDef *hfdcan);
void    can_pack_header(struct can_frame *frame, FDCAN_RxHeaderTypeDef *header);
uint8_t can_packed_dlc(struct can_frame *frame);
bool    can_packed_is_ExtId(struct can_frame *frame);
bool    can_packed_is_RTR(struct can_frame *frame);
void    can_bus_off_recovery(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs);

/**************************************************************************************
** \brief     Return the protocol bitrate code for the given CAN channel.
**            Stored by init_can() when the channel is initialised.
** \param     channel  1 = CAN1, 2 = CAN2.
** \return    1=125kbps, 2=250kbps, 3=500kbps, 4=1Mbps, 0=channel not initialised.
***************************************************************************************/
uint8_t can_get_esp_bitrate(uint8_t channel);

/**************************************************************************************
** \brief     Accumulate the bit-time cost of one CAN frame on a channel.
**            Call from both the TX path (task context) and the FIFO0 RX callback (ISR).
** \param     channel   1 = CAN1, 2 = CAN2.
** \param     dlc       Data length code in bytes (0–8).
** \param     extended  true for 29-bit extended ID, false for 11-bit standard ID.
** \return    none
***************************************************************************************/
void can_busload_count_frame(uint8_t channel, uint8_t dlc, bool extended);

/**************************************************************************************
** \brief     Return the CAN bus load for the given channel and reset the accumulator.
**            Call periodically (e.g. every 200 ms from GO_communication_esp_send_cyclic_info).
** \param     channel  1 = CAN1, 2 = CAN2.
** \return    Bus load in percent (0–100), or 0 if the channel is not initialised.
***************************************************************************************/
uint8_t can_get_busload(uint8_t channel);

/*==============================================================================================
** Shared per-bus receive buffer — used by the legacy CAN receive block (dynamic CAN ID).
** All non-matching frames arrive in FIFO0 via the global filter. The FIFO0 callback
** calls GO_communication_can_rx_push(); the model step calls GO_communication_can_rx_get().
==============================================================================================*/

/** Maximum number of CAN IDs buffered per bus (override before including if needed). */
#ifndef CAN_RX_BUF_SIZE
#define CAN_RX_BUF_SIZE 10
#endif

/** One slot in the per-bus receive buffer. */
struct can_rx_slot_t {
	uint32_t         id;
	volatile bool    new_flag;
	struct can_frame frame;
};

/**************************************************************************************
** \brief     Push a received frame into the shared per-bus buffer.
**            Call from the FDCAN FIFO0 RX callback (ISR context).
**            Finds the slot whose id matches frame->id and updates it.
**            Frames for which no slot is registered are silently discarded.
** \param     canInterface  CAN bus index (0 = FDCAN1, 1 = FDCAN2).
** \param     frame         Pointer to the received frame.
** \return    none
***************************************************************************************/
void GO_communication_can_rx_push(uint8_t canInterface, struct can_frame *frame);

/**************************************************************************************
** \brief     Retrieve a buffered frame by CAN ID (call from model step, task context).
**            Copies the frame into frame_out, writes the new_flag, and clears the slot.
** \param     canInterface  CAN bus index (0 = FDCAN1, 1 = FDCAN2).
** \param     can_id        CAN identifier to look up.
** \param     frame_out     Destination for the copied frame.
** \param     new_flag      Set to true if a new frame arrived since the last call.
** \return    0 on success, -1 if the ID is not registered.
***************************************************************************************/
int GO_communication_can_rx_get(uint8_t canInterface, uint32_t can_id,
                                 struct can_frame *frame_out, bool *new_flag);

/**************************************************************************************
** \brief     Update the CAN ID of an existing buffer slot (dynamic ID change).
**            Replaces old_id with new_id. If old_id is 0 (uninitialised), the first
**            empty slot is claimed instead.
** \param     canInterface  CAN bus index (0 = FDCAN1, 1 = FDCAN2).
** \param     old_id        Current CAN ID to replace (0 = claim empty slot).
** \param     new_id        New CAN ID to register.
** \return    0 on success, -1 if no matching or empty slot was found.
***************************************************************************************/
int GO_communication_can_rx_update_id(uint8_t canInterface, uint32_t old_id,
                                       uint32_t new_id);

/*==============================================================================================
** CAN FD (S1) — beside the classic API above, which stays as it is.
**
** A bus is initialised either with GO_communication_can_initialize() (classic CAN only) or with
** GO_communication_can_fd_initialize() (CAN FD: frames of up to 64 bytes, and a data bitrate for
** the data phase of a frame with bit rate switching). A bus in FD mode still receives and sends
** classic frames. Everything that reads a received frame on such a bus needs a buffer of
** CANFD_MAX_DATA bytes: the HAL copies as many bytes as the frame says it has.
**
** NOT TESTED ON A BUS (2026-11-30): built for the S1, never run with a second CAN FD node.
** The data bit timing and the transmitter delay compensation are computed, not measured.
==============================================================================================*/

/* Data bitrate index passed to GO_communication_can_fd_initialize() */
#define CANFD500KBPS 0
#define CANFD1MBPS   1
#define CANFD2MBPS   2

#define CANFD_MAX_DATA 64

/* Flags of a canfd_frame */
#define CANFD_FLAG_EXTID 0x01u  /* 29-bit identifier */
#define CANFD_FLAG_FDF   0x02u  /* a CAN FD frame; clear: a classic frame (at most 8 bytes) */
#define CANFD_FLAG_BRS   0x04u  /* its data phase runs at the data bitrate */
#define CANFD_FLAG_ESI   0x08u  /* received: the sender was error passive */
#define CANFD_FLAG_RTR   0x10u  /* a remote frame (classic only) */

/** A CAN or CAN FD frame on the S1: its length in bytes, not as a DLC code. */
struct canfd_frame {
	uint32_t id;
	uint8_t  len;    /* 0-8, 12, 16, 20, 24, 32, 48 or 64 */
	uint8_t  flags;  /* CANFD_FLAG_* */
	uint8_t  data[CANFD_MAX_DATA];
};

/**************************************************************************************
** rief     Initialise an FDCAN peripheral for CAN FD (HAL init + global filter). Does
**            NOT start the peripheral; call GO_communication_can_start() afterwards once
**            all callbacks are registered. Use it instead of
**            GO_communication_can_initialize(), not after it.
** param     hfdcan        Pointer to the FDCAN handle (Instance must be set by caller).
** param     baudrate      Nominal baudrate index (CAN125KBPS ... CAN1MBPS): arbitration,
**                          and every classic frame.
** param     data_baudrate Data baudrate index (CANFD500KBPS ... CANFD2MBPS): the data
**                          phase of an FD frame sent with CANFD_FLAG_BRS. Not below the
**                          nominal baudrate.
** param     autort        ENABLE / DISABLE automatic retransmission.
** eturn    0 on success, -1 on error.
***************************************************************************************/
int GO_communication_can_fd_initialize(FDCAN_HandleTypeDef *hfdcan, uint32_t baudrate,
                                        uint32_t data_baudrate, FunctionalState autort);

/**************************************************************************************
** rief     Turn an FDCAN RX header into a canfd_frame: identifier, length in bytes and
**            flags. The data is read by HAL_FDCAN_GetRxMessage() into frame->data.
**            Safe from the FIFO RX callback (ISR context).
** param     frame   Output frame.
** param     header  FDCAN RX header from HAL_FDCAN_GetRxMessage().
** eturn    none
***************************************************************************************/
void GO_communication_can_fd_pack_header(struct canfd_frame *frame,
                                          FDCAN_RxHeaderTypeDef *header);

/**************************************************************************************
** rief     Send a classic or CAN FD frame (task context). A length that is no CAN FD
**            length, or more than 8 bytes without CANFD_FLAG_FDF, is refused.
** param     hfdcan  FDCAN handle of a started bus. An FD frame needs a bus initialised
**                    with GO_communication_can_fd_initialize().
** param     frame   The frame to send.
** eturn    0 when the frame is in the transmit FIFO, -1 for a frame that cannot be
**            sent as it is, -2 when the transmit FIFO is full (3 frames).
***************************************************************************************/
int GO_communication_can_fd_send(FDCAN_HandleTypeDef *hfdcan,
                                  const struct canfd_frame *frame);

/** Maximum number of CAN IDs buffered per bus for CAN FD (override before including if needed). */
#ifndef CANFD_RX_BUF_SIZE
#define CANFD_RX_BUF_SIZE 10
#endif

/** One slot in the per-bus CAN FD receive buffer. */
struct canfd_rx_slot_t {
	uint32_t           id;
	volatile bool      new_flag;
	struct canfd_frame frame;
};

/**************************************************************************************
** rief     Push a received frame into the per-bus CAN FD buffer (ISR context: call
**            from the FDCAN FIFO0 RX callback). The last frame of an ID wins; a frame
**            whose ID has no slot is discarded.
** param     canInterface  CAN bus index (0 = FDCAN1, 1 = FDCAN2).
** param     frame         Pointer to the received frame.
** eturn    none
***************************************************************************************/
void GO_communication_can_fd_rx_push(uint8_t canInterface, const struct canfd_frame *frame);

/**************************************************************************************
** rief     Retrieve a buffered CAN FD frame by CAN ID (task context).
** param     canInterface  CAN bus index (0 = FDCAN1, 1 = FDCAN2).
** param     can_id        CAN identifier to look up.
** param     frame_out     Destination for the copied frame.
** param     new_flag      Set to true if a new frame arrived since the last call.
** eturn    0 on success, -1 if the ID is not registered.
***************************************************************************************/
int GO_communication_can_fd_rx_get(uint8_t canInterface, uint32_t can_id,
                                    struct canfd_frame *frame_out, bool *new_flag);

/**************************************************************************************
** rief     Register a CAN ID in the per-bus CAN FD buffer, or replace one.
** param     canInterface  CAN bus index (0 = FDCAN1, 1 = FDCAN2).
** param     old_id        Current CAN ID to replace (0 = claim an empty slot).
** param     new_id        New CAN ID to register.
** eturn    0 on success, -1 if no matching or empty slot was found.
***************************************************************************************/
int GO_communication_can_fd_rx_update_id(uint8_t canInterface, uint32_t old_id,
                                          uint32_t new_id);

#endif /* GOCONTROLL_STM */


/****************************************************************************************
* Linux platform (SocketCAN)
****************************************************************************************/
#ifdef GOCONTROLL_LINUX

#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>
#include <netinet/in.h>
#include <netdb.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <fcntl.h>
#include <errno.h>

#ifndef CANBUFSIZE
#define CANBUFSIZE 10
#endif

/** Struct to hold a buffered CAN message */
struct CANbuffer_t {
	canid_t can_id;
	bool newFlag;
	struct can_frame frame;
};

typedef struct {
	uint8_t  socketCreated[4];
	uint16_t initErrorCounter[4];
	int      socket[4];
} _canConnection;

/**************************************************************************************
** \brief     Creates a CAN socket to be able to read and write CAN messages from.
** \param     canInterface  Index of the CAN bus (0-3).
** \return    none
***************************************************************************************/
void GO_communication_can_socket(uint8_t canInterface);

/**************************************************************************************
** \brief     Gets a CAN message from the receive buffer.
** \param     can_id        Identifier of the CAN message to retrieve.
** \param     canInterface  CAN bus index.
** \param     frame         Output pointer to the stored can_frame.
** \param     newFlag       Output flag indicating whether the message is new.
** \return    0 on success, -1 on error.
***************************************************************************************/
int GO_communication_can_get_buffer(canid_t can_id, uint8_t canInterface,
                                 struct can_frame **frame, bool *newFlag);

/**************************************************************************************
** \brief     Update the SocketCAN receive filter for a given ID slot.
** \param     oldCANid      Identifier to replace.
** \param     canInterface  CAN bus index.
** \param     newCANid      New identifier.
** \return    0 on success, -1 on error.
***************************************************************************************/
int GO_communication_can_update_receive_filter(canid_t oldCANid, uint8_t canInterface,
                                           canid_t newCANid);

/**************************************************************************************
** \brief     Update the receive buffer slot for a given ID.
** \param     oldCANid      Identifier to replace.
** \param     canInterface  CAN bus index.
** \param     newCANid      New identifier.
** \return    0 on success, -1 on error.
***************************************************************************************/
int GO_communication_can_update_receive_buffer(canid_t oldCANid, uint8_t canInterface,
                                           canid_t newCANid);

/**************************************************************************************
** \brief     Drain all open SocketCAN sockets and copy received frames into the buffer.
** \return    0 on success, -1 on error.
***************************************************************************************/
int GO_communication_can_serve_connection(void);

#endif /* GOCONTROLL_LINUX */

#ifdef __cplusplus
}
#endif

#endif /* GO_COMMUNICATION_CAN_H */
