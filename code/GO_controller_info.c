/**************************************************************************************
 * \file   GO_controller_info.c
 * \brief  Controller runtime information for GOcontroll targets.
 *         Provides model/XCP task stack high-water marks, free heap and CPU load
 *         (S1 only; Linux stubs return 0).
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

#include "GO_controller_info.h"
#include "GO_board.h"
#include <stddef.h>
#include <string.h>

#ifdef GOCONTROLL_LINUX
#include <fcntl.h>
#include <stdio.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#endif

extern _hardwareConfig hardwareConfig;

/****************************************************************************************
 * Platform-independent implementation
 ****************************************************************************************/

/**************************************************************************************
** \brief     Get hardware and software version of a registered module.
** \param     slot  Module slot index (0-based).
** \param     info  Pointer to _moduleInfo struct to fill.
** \return    0 on success, -1 if slot is out of range or not registered.
***************************************************************************************/
static _modelVersion model_version = {0, 0, 0};

#ifdef GOCONTROLL_LINUX

/* Where a Linux controller publishes the version of its application: one number per
 * file. go-bt (RPC system.software) and go-web-ui read these three files. */
#define MODEL_VERSION_DIR	"/usr/mem-sim"

static const char *const model_version_files[3] = {
	MODEL_VERSION_DIR "/MODEL_MAJOR",
	MODEL_VERSION_DIR "/MODEL_FEATURE",
	MODEL_VERSION_DIR "/MODEL_FIX",
};

/* Set once the running application has published its version. */
static uint8_t model_version_published = 0u;

static void model_version_publish(void) {
	const uint8_t parts[3] = {model_version.major, model_version.minor, model_version.patch};
	struct stat st;

	/* GO_memory_emulation_initialize() makes this directory too, but need not have run yet. */
	if (stat(MODEL_VERSION_DIR, &st) == -1) {
		mkdir(MODEL_VERSION_DIR, 0555);
	}
	for (int i = 0; i < 3; i++) {
		char text[4];
		int  length = snprintf(text, sizeof(text), "%u", (unsigned)parts[i]);
		int  fileId = open(model_version_files[i], O_WRONLY | O_CREAT | O_TRUNC, 0555);
		if (fileId < 0) {
			continue;
		}
		if (write(fileId, text, (size_t)length) != length) {
			/* Nothing to fall back on: the version then reads as not set. */
		}
		close(fileId);
	}
	model_version_published = 1u;
}

#endif /* GOCONTROLL_LINUX */

void GO_controller_info_set_model_version(uint8_t major, uint8_t minor, uint8_t patch) {
	model_version.major = major;
	model_version.minor = minor;
	model_version.patch = patch;
#ifdef GOCONTROLL_LINUX
	model_version_publish();
#endif
}

void GO_controller_info_reset_published_model_version(void) {
#ifdef GOCONTROLL_LINUX
	if (model_version_published) {
		return;
	}
	for (int i = 0; i < 3; i++) {
		unlink(model_version_files[i]);
	}
#endif
}

int GO_controller_info_get_model_version(_modelVersion *ver) {
	*ver = model_version;
	return 0;
}

/****************************************************************************************/

/* No App ID and no distribution URL unless the model sets them: the ESP no longer takes
 * either from APP_CONFIG (S1-kennisbank uart-stm32.md §4.3), and a controller without an App ID
 * is in factory mode. */
static _appConfig app_config = {
	.app_id           = "",
	.signing_enabled  = 0u,
	.public_key       = {0},
	.distribution_url = "",
	.latest_only   = 0u,
};

void GO_controller_info_set_app_config(const char *app_id, uint8_t signing,
                                        const uint8_t *public_key, const char *url,
                                        uint8_t latest_only) {
	if (app_id != NULL) {
		strncpy(app_config.app_id, app_id, 8u);
		app_config.app_id[8] = '\0';
	}
	app_config.signing_enabled = signing;
	if (public_key != NULL) {
		memcpy(app_config.public_key, public_key, 65u);
	} else {
		memset(app_config.public_key, 0, 65u);
	}
	if (url != NULL) {
		strncpy(app_config.distribution_url, url, 256u);
		app_config.distribution_url[256] = '\0';
	}
	app_config.latest_only = latest_only;
}

const _appConfig *GO_controller_info_get_app_config(void) {
	return &app_config;
}

/****************************************************************************************/

int GO_controller_info_get_module_info(uint8_t slot, _moduleInfo *info) {
	if (slot >= 8 || hardwareConfig.moduleOccupancy[slot][0] == 0)
		return -1;
	info->article_number =
		(uint32_t)hardwareConfig.moduleOccupancy[slot][0] * 1000000U +
		(uint32_t)hardwareConfig.moduleOccupancy[slot][1] * 10000U +
		(uint32_t)hardwareConfig.moduleOccupancy[slot][2] * 100U +
		(uint32_t)hardwareConfig.moduleOccupancy[slot][3];
	info->sw_major = hardwareConfig.moduleOccupancy[slot][4];
	info->sw_minor = hardwareConfig.moduleOccupancy[slot][5];
	info->sw_patch = hardwareConfig.moduleOccupancy[slot][6];
	return 0;
}

/****************************************************************************************
 * S1 implementation — reads high-water marks updated by ControllerInfoTask in GO_board.c
 ****************************************************************************************/
#ifdef GOCONTROLL_STM

#include "rtc.h"
extern RTC_HandleTypeDef hrtc;

void GO_controller_info_get_rtc_time(_rtcTime *t) {
	RTC_TimeTypeDef sTime = {0};
	RTC_DateTypeDef sDate = {0};
	HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
	HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN); /* Must follow GetTime (shadow register) */
	t->year   = (uint16_t)(sDate.Year + 2000u);
	t->month  = sDate.Month;
	t->day    = sDate.Date;
	t->hour   = sTime.Hours;
	t->minute = sTime.Minutes;
	t->second = sTime.Seconds;
}

#elif defined(GOCONTROLL_LINUX)

void GO_controller_info_get_rtc_time(_rtcTime *t) {
	t->year = 0; t->month = 0; t->day = 0;
	t->hour = 0; t->minute = 0; t->second = 0;
}

#endif /* GOCONTROLL_STM / GOCONTROLL_LINUX (RTC) */

#ifdef GOCONTROLL_STM

extern uint32_t go_board_model_stack_hwm;
extern uint32_t go_board_xcp_stack_hwm;
extern uint32_t go_board_free_heap;
extern uint8_t  go_board_cpu_load;

/**************************************************************************************
** \brief     Return the minimum free stack ever recorded for the model step task
**            (high-water mark). Call at low frequency — scans the full stack.
** \return    Remaining stack in bytes (S1 only; returns 0 on Linux).
***************************************************************************************/
uint32_t GO_controller_info_get_model_stack(void) {
	return go_board_model_stack_hwm;
}

/**************************************************************************************
** \brief     Return the minimum free stack ever recorded for the XCP thread
**            (high-water mark). Call at low frequency — scans the full stack.
** \return    Remaining stack in bytes (S1 only; returns 0 on Linux).
***************************************************************************************/
uint32_t GO_controller_info_get_xcp_stack(void) {
	return go_board_xcp_stack_hwm;
}

/**************************************************************************************
** \brief     Return the current FreeRTOS free heap size.
** \return    Free heap in bytes (S1 only; returns 0 on Linux).
***************************************************************************************/
uint32_t GO_controller_info_get_free_heap(void) {
	return go_board_free_heap;
}

/**************************************************************************************
** \brief     Return the CPU load as a percentage (0-100).
** \return    CPU load percentage (S1 only; returns 0 on Linux).
***************************************************************************************/
uint8_t GO_controller_info_get_cpu_load(void) {
	return go_board_cpu_load;
}

/****************************************************************************************
 * Linux implementation — not available on Linux; return 0
 ****************************************************************************************/
#elif defined(GOCONTROLL_LINUX)

/**************************************************************************************
** \brief     Return the minimum free stack ever recorded for the model step task.
** \return    Remaining stack in bytes (S1 only; returns 0 on Linux).
***************************************************************************************/
uint32_t GO_controller_info_get_model_stack(void) { return 0; }

/**************************************************************************************
** \brief     Return the minimum free stack ever recorded for the XCP thread.
** \return    Remaining stack in bytes (S1 only; returns 0 on Linux).
***************************************************************************************/
uint32_t GO_controller_info_get_xcp_stack(void)   { return 0; }

/**************************************************************************************
** \brief     Return the current free heap size.
** \return    Free heap in bytes (S1 only; returns 0 on Linux).
***************************************************************************************/
uint32_t GO_controller_info_get_free_heap(void)   { return 0; }

/**************************************************************************************
** \brief     Return the CPU load percentage.
** \return    CPU load percentage (S1 only; returns 0 on Linux).
***************************************************************************************/
uint8_t GO_controller_info_get_cpu_load(void)     { return 0; }

#endif /* GOCONTROLL_STM / GOCONTROLL_LINUX */
