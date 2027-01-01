/**************************************************************************************
 * \file   GO_controller_info.h
 * \brief  Controller runtime information interface for GOcontroll targets.
 *         Covers model/XCP task stack high-water marks, free heap and CPU load.
 *         Compile with -DGOCONTROLL_STM for STM32-based S1 targets.
 *         On Linux, all functions return 0.
 * \internal
 *----------------------------------------------------------------------------------------
 *                          C O P Y R I G H T
 *----------------------------------------------------------------------------------------
 * Copyright 2025 (c)  by GOcontroll http://www.gocontroll.com All rights reserved
 *
 *----------------------------------------------------------------------------------------
 *                            L I C E N S E
 *----------------------------------------------------------------------------------------
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 * \endinternal
 ****************************************************************************************/
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/****************************************************************************************
 * Module information
 ****************************************************************************************/

typedef struct {
	uint32_t article_number; /* e.g. 20100105 reconstructed from 4 bytes */
	uint8_t  sw_major;
	uint8_t  sw_minor;
	uint8_t  sw_patch;
} _moduleInfo;

/**************************************************************************************
** \brief     Get hardware and software version of a registered module.
** \param     slot  Module slot index (0-based).
** \param     info  Pointer to _moduleInfo struct to fill.
** \return    0 on success, -1 if slot is out of range or not registered.
***************************************************************************************/
int GO_controller_info_get_module_info(uint8_t slot, _moduleInfo *info);

/****************************************************************************************
 * Model version
 ****************************************************************************************/

typedef struct {
	uint8_t major;
	uint8_t minor;
	uint8_t patch;
} _modelVersion;

/**************************************************************************************
** \brief     Set the version of the application. Call it once at start-up (the Simulink
**            Software Version block does so in its Start code).
**            S1:     kept in memory; the ESP reads it and shows it over Bluetooth.
**            Linux:  kept in memory and written to /usr/mem-sim/MODEL_MAJOR,
**                    MODEL_FEATURE and MODEL_FIX (one number per file), where go-bt
**                    and go-web-ui read the version of the running application.
** \param     major  Major version number.
** \param     minor  Minor version number.
** \param     patch  Patch version number.
***************************************************************************************/
void GO_controller_info_set_model_version(uint8_t major, uint8_t minor, uint8_t patch);

/**************************************************************************************
** \brief     Linux: remove the version files a previous application left in
**            /usr/mem-sim, so an application that sets no version shows none instead
**            of the version of the one before. Does nothing once the running
**            application has set its version, and nothing on the S1.
**            GO_board_get_hardware_version() calls it; an application does not.
***************************************************************************************/
void GO_controller_info_reset_published_model_version(void);

/**************************************************************************************
** \brief     Retrieve the model software version.
** \param     ver  Pointer to _modelVersion struct to fill.
** \return    Always 0.
***************************************************************************************/
int GO_controller_info_get_model_version(_modelVersion *ver);

/****************************************************************************************
 * Application configuration (set once from TLC-generated Start code)
 ****************************************************************************************/

typedef struct {
	char    app_id[9];            /* 8-char ASCII application identifier (space-padded) + null */
	uint8_t signing_enabled;      /* 1 = future updates must be signed, 0 = unsigned accepted */
	uint8_t public_key[65];       /* ECDSA P-256 public key uncompressed (0x04||X||Y, 65 bytes); zeroed if signing off */
	char    distribution_url[257];/* Base URL where firmware manifests are hosted */
	uint8_t latest_only;       /* 1 = app only offers the latest firmware version, 0 = all versions selectable */
} _appConfig;

/**************************************************************************************
** \brief     Store the application configuration (called from TLC-generated Start code).
** \param     app_id     8-character ASCII application identifier, space-padded (null-terminated).
** \param     signing    1 to require signed future updates, 0 for unsigned.
** \param     public_key 32-byte Ed25519 public key; may be NULL or all-zero if signing is off.
** \param     url        Base distribution URL (null-terminated, max 256 chars).
***************************************************************************************/
void GO_controller_info_set_app_config(const char *app_id, uint8_t signing,
                                        const uint8_t *public_key, const char *url,
                                        uint8_t latest_only);

/**************************************************************************************
** \brief     Retrieve a pointer to the stored application configuration.
** \return    Pointer to the internal _appConfig struct (read-only).
***************************************************************************************/
const _appConfig *GO_controller_info_get_app_config(void);

/****************************************************************************************
 * RTC time
 ****************************************************************************************/

typedef struct {
	uint16_t year;
	uint8_t  month;
	uint8_t  day;
	uint8_t  hour;
	uint8_t  minute;
	uint8_t  second;
} _rtcTime;

/**************************************************************************************
** \brief     Read the current RTC date and time.
** \param     time  Pointer to _rtcTime struct to fill.
***************************************************************************************/
void GO_controller_info_get_rtc_time(_rtcTime *time);

/**************************************************************************************
** \brief     Return the minimum free stack ever recorded for the model step task
**            (high-water mark). Call at low frequency — scans the full stack.
** \return    Remaining stack in bytes (S1 only; returns 0 on Linux).
***************************************************************************************/
uint32_t GO_controller_info_get_model_stack(void);

/**************************************************************************************
** \brief     Return the minimum free stack ever recorded for the XCP thread
**            (high-water mark). Call at low frequency — scans the full stack.
** \return    Remaining stack in bytes (S1 only; returns 0 on Linux).
***************************************************************************************/
uint32_t GO_controller_info_get_xcp_stack(void);

/**************************************************************************************
** \brief     Return the current FreeRTOS free heap size.
**            Updated every ~1 s by ControllerInfoTask in GO_board.c.
** \return    Free heap in bytes (S1 only; returns 0 on Linux).
***************************************************************************************/
uint32_t GO_controller_info_get_free_heap(void);

/**************************************************************************************
** \brief     Return the CPU load as a percentage (0-100).
**            Computed as 100% minus the FreeRTOS IDLE task share over the last ~1 s.
**            Updated every ~1 s by ControllerInfoTask in GO_board.c.
** \return    CPU load percentage (S1 only; returns 0 on Linux).
***************************************************************************************/
uint8_t GO_controller_info_get_cpu_load(void);

#ifdef __cplusplus
}
#endif
