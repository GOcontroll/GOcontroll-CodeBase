/**************************************************************************************
 * \file   loadcell_module_s1.c
 * \brief  Read a loadcell module from a Moduline S1 (STM32H5 / FreeRTOS).
 *
 *         NOT RUN ON HARDWARE. This example compiles and links in an S1 build, and its
 *         frames were checked against the module firmware source (Module-Loadcell
 *         @ 0fb0c53, firmware 0.0.1). It has not been run on a Moduline S1 with a
 *         loadcell module: the settle delays below are the ones measured for the
 *         6-channel output module, and nothing here says they are right for this module.
 *         Read `loadcell_module_s1.md` next to this file for what is confirmed and what
 *         is not, and `../output_module_6ch_s1/` for the bring-up rules this follows.
 *
 *         Wiring for this example:
 *           CH1..CH4   one load cell each (4-wire bridge), 2 mV/V, rated 200 kg.
 *                      Readings are in steps of 10 g: FullScale is given as 20000.
 *
 *         This example demonstrates:
 *           - The bring-up order: set_module_type -> initialize(slot) -> set_module_slot
 *             -> configure_channel per channel -> configuration() ONCE
 *           - Checking EVERY return value, and refusing to upload a rejected configuration
 *           - The fixed 10 ms receive_values loop the module needs before it sends data
 *           - Telling "no fresh reading" apart from a weight of 0
 *           - Taring a channel from another task without a second owner on the SPI bus
 *
 *         Build: this file is a subsystem for an S1 application, not a standalone main().
 *         Drop it in an application unit directory (see `make/README.md`), call
 *         loadcell_module_s1_init() from main() before osKernelStart(), and define
 *         `osThreadId_t model_step_thread` (AGENTS.md rule 12).
 **************************************************************************************/

#include <errno.h>
#include <stdint.h>

#include "GO_board.h"
#include "GO_communication_modules.h"
#include "GO_module_loadcell.h"
#include "cmsis_os2.h"
#include "print.h"

/****************************************************************************************
 * Configuration
 ****************************************************************************************/

#define LOADCELL_SLOT        MODULESLOT1   /* physical slot 1 (0-based macro) */
#define LOADCELL_CHANNELS    4u

/* Rated output of the load cells. The module computes
 *   value = measured mV * FullScale / (sensitivity * 5 mV)
 * so 2 mV/V on its 5 V excitation is 10 mV at rated load. Do NOT use
 * LOADCELLSENSITIVITY_RAW: firmware 0.0.1 divides by the sensitivity. */
#define CELL_SENSITIVITY     LOADCELLSENSITIVITY_2MVV

/* Rated capacity, in the unit value[] should have. The module truncates to a whole
 * number, so this is also the resolution: 200 kg in steps of 10 g = 20000. */
#define CELL_FULL_SCALE      20000u

/* 128x is the +/-20 mV input range, which holds the 10 mV of a 2 mV/V cell (and the
 * 15 mV of a 3 mV/V cell). 64x is +/-40 mV, 32x is +/-80 mV on the B input. */
#define CELL_GAIN            LOADCELLGAIN_128

/* 10 samples per second: the quiet setting. 80 is LOADCELLDATARATE_80. */
#define CELL_DATARATE        LOADCELLDATARATE_10

/* --- Timing ---------------------------------------------------------------------------
 * BOOT_SETTLE_MS, POST_DETECT_MS and POST_CONFIG_MS are copied from the 6-channel output
 * module bring-up (`../output_module_6ch_s1/`), where they were measured. They are NOT
 * confirmed on a loadcell module. */

/* The module powers up together with the MCU on S1; do not reset a module that is still
 * booting. */
#define BOOT_SETTLE_MS       50u

/* Between detect and the configuration upload: the module leaves its bootloader and
 * starts its own application, and initialize() only waits 3 ms for that. */
#define POST_DETECT_MS       300u

/* Between the configuration frame and the first receive_values. */
#define POST_CONFIG_MS       100u

/* The module loop period. AGENTS.md rule 8: at least 10 ms. For this module the period
 * must also be FIXED: its firmware refreshes the data frame only after three successive
 * intervals within 3 ms of their mean, 5 ms before the next frame is due. An irregular
 * loop keeps getting the previous frame. */
#define LOOP_MS              10u

/* A reading older than this is reported as not valid (cycles of LOOP_MS). */
#define STALE_CYCLES         100u

/****************************************************************************************
 * Local data
 ****************************************************************************************/

/* File-scope, never on the stack: the CodeBase module drivers keep shared static message
 * buffers and expect the struct to live as long as the module does. */
static _loadcellModule loadcellModule;

static volatile uint8_t s_configured = 0u;              /* 1 once bring-up completed      */
static volatile uint32_t s_age       = UINT32_MAX;      /* cycles since the last reading  */
static volatile int32_t  s_value[LOADCELL_CHANNELS];    /* copy other tasks may read      */

/* Tare request from another task: handled inside the module task, so the SPI bus keeps
 * one owner. One byte per channel: a byte write is atomic, a shared bit mask is not. */
static volatile uint8_t s_tare_request[LOADCELL_CHANNELS];
static int32_t          s_tare_offset[LOADCELL_CHANNELS];   /* what the module subtracts  */
static uint8_t          s_tare_trigger[LOADCELL_CHANNELS];

static const osThreadAttr_t s_task_attrs = {
	.name       = "loadcell",
	/* 2048, not the default 1024: printf/dbg() frames in the detect path overflow 1024
	 * and hard-fault the MCU in a way that looks like a module problem. */
	.stack_size = 2048u,
	.priority   = (osPriority_t)osPriorityNormal,
};

/****************************************************************************************
 * Step 1 — reset + detect, EXACTLY ONCE
 ****************************************************************************************/

/* AGENTS.md rule 2: initialize() before set_module_slot(). AGENTS.md rule 13: never call
 * initialize() in a loop. Returns 0 when a loadcell module is registered in the slot. */
static int detect_module(void)
{
	int rc = GO_module_loadcell_set_module_type(&loadcellModule, LOADCELLMODULE);
	if (rc != 0) {
		err("loadcell: set_module_type rejected (%d)\n", rc);
		return rc;
	}

	osDelay(BOOT_SETTLE_MS);

	/* Reset + bootloader escape + registration of the module's ID and firmware stamp.
	 * A failure here shows up below as well, but log it: it is the first thing that
	 * goes wrong when the module is absent or the SPI settings are off (rule 14). */
	rc = GO_communication_modules_initialize(LOADCELL_SLOT);
	if (rc != 0) {
		err("loadcell: no module answered in slot %u (%d)\n",
		    (unsigned)(LOADCELL_SLOT + 1u), rc);
	}

	/* Verifies the registered ID against {20, 10, 5}. A negative return means another
	 * module type, or none, is in the slot: do NOT press on, because every call after
	 * this returns -ENODEV or talks to the wrong module, and value[] just stays 0. */
	rc = GO_module_loadcell_set_module_slot(&loadcellModule, LOADCELL_SLOT);
	if (rc != 0) {
		err("loadcell: slot %u does not hold a loadcell module (%d)\n",
		    (unsigned)(LOADCELL_SLOT + 1u), rc);
	}
	return rc;
}

/****************************************************************************************
 * Step 2 — build the configuration (memory only, no SPI)
 ****************************************************************************************/

/* AGENTS.md rule 4: every configure_channel() before configuration(). AGENTS.md rule 17:
 * a rejected call leaves that channel unconfigured, and configuration() ships it anyway.
 * For this module an unconfigured channel has sensitivity 0 and FullScale 0.
 *
 * All four channels are configured, also the ones without a load cell: the module
 * converts and scales all four in every pass. Returns 0 only when every call was
 * accepted. */
static int build_config(void)
{
	int rc = 0;

	for (uint8_t ch = LOADCELLCHANNEL1; ch <= LOADCELLCHANNEL4; ch++) {
		int rc_ = GO_module_loadcell_configure_channel(&loadcellModule, ch, CELL_GAIN,
		                                               CELL_DATARATE, CELL_SENSITIVITY,
		                                               CELL_FULL_SCALE);
		if (rc_ != 0) {
			err("loadcell: channel %u rejected (%d), left UNCONFIGURED\n",
			    (unsigned)(ch + 1u), rc_);
			rc = rc_;
		}
	}

	/* The bytes that will be shipped: (datarate << 2) | gain. Expect 0x06 for 10 samples
	 * per second at 128x. */
	info("loadcell: config byte CH1 = 0x%02X, sensitivity = %u, full scale = %u, rc=%d\n",
	     (unsigned)loadcellModule.configuration[LOADCELLCHANNEL1],
	     (unsigned)loadcellModule.sensitivity[LOADCELLCHANNEL1],
	     (unsigned)loadcellModule.FullScale[LOADCELLCHANNEL1], rc);

	return rc;
}

/****************************************************************************************
 * Step 3 — tare, on request
 ****************************************************************************************/

/* The module stores the value it is sent as the offset of that channel and reports
 * scaled reading - offset from then on. The offset is absolute, so zeroing a channel
 * means sending the reading plus the offset already in the module. The module keeps it
 * in RAM: after a module reset it is 0 again, and so is s_tare_offset after an MCU reset
 * — both restart together on an S1.
 *
 * The frame is transmit-only. Whether it landed shows in the readings a few cycles later
 * (the extra frame disturbs the fixed period for a moment), not in the return value. */
static uint8_t tare_requested(void)
{
	for (uint8_t ch = 0u; ch < LOADCELL_CHANNELS; ch++) {
		if (s_tare_request[ch] != 0u) { return 1u; }
	}
	return 0u;
}

/* Handles ONE request: one tare frame per cycle keeps 10 ms between frames (AGENTS.md
 * rule 8). `fresh` says whether value[] is a recent reading; a tare computed from a stale
 * one would zero the channel at the wrong weight, so it is refused. */
static void handle_tare_request(uint8_t fresh)
{
	for (uint8_t ch = 0u; ch < LOADCELL_CHANNELS; ch++) {
		if (s_tare_request[ch] == 0u) { continue; }
		s_tare_request[ch] = 0u;

		if (!fresh) {
			err("loadcell: tare CH%u refused, no fresh reading\n", (unsigned)(ch + 1u));
			return;
		}

		int32_t offset  = loadcellModule.value[ch] + s_tare_offset[ch];
		uint8_t trigger = (uint8_t)!s_tare_trigger[ch];   /* the driver sends on a change */

		int rc = GO_module_loadcell_tare(&loadcellModule, ch, offset, trigger);
		if (rc != 0) {
			err("loadcell: tare CH%u failed (%d)\n", (unsigned)(ch + 1u), rc);
		} else {
			s_tare_offset[ch]  = offset;
			s_tare_trigger[ch] = trigger;
			info("loadcell: tare CH%u, offset %ld\n", (unsigned)(ch + 1u), (long)offset);
		}
		return;
	}
}

/****************************************************************************************
 * Step 4 — the read loop
 ****************************************************************************************/

static void loadcell_module_s1_task(void *argument)
{
	(void)argument;

	if (detect_module() != 0) {
		/* Nothing below this point can work. Say so instead of reporting zeros. */
		for (;;) { osDelay(1000u); }
	}

	osDelay(POST_DETECT_MS);   /* let the module's own application come up */

	if (build_config() != 0) {
		err("loadcell: ABORTED, channel configuration rejected, not uploading\n");
		for (;;) { osDelay(1000u); }
	}

	/* AGENTS.md rule 15: exactly once, never in a retry loop. AGENTS.md rule 16: a 0
	 * return says the transfer ran, not that the module took the configuration. */
	int cfg = GO_module_loadcell_configuration(&loadcellModule);
	if (cfg != 0) {
		err("loadcell: configuration() failed (%d)\n", cfg);
		for (;;) { osDelay(1000u); }
	}

	osDelay(POST_CONFIG_MS);

	s_configured = 1u;

	uint32_t next     = osKernelGetTickCount();
	uint32_t age      = UINT32_MAX;   /* no reading yet */
	uint32_t refused  = 0u;           /* answers that were not a data frame */
	uint32_t failed   = 0u;           /* SPI or checksum failures           */
	uint16_t cycle    = 0u;
	int      last_res = 0;

	for (;;) {
		/* At most one frame per cycle: a tare replaces the read of that cycle. */
		if (tare_requested()) {
			handle_tare_request((uint8_t)(age < STALE_CYCLES));
		} else {
			int res = GO_module_loadcell_receive_values(&loadcellModule);
			last_res = res;

			if (res == 0) {
				for (uint8_t ch = 0u; ch < LOADCELL_CHANNELS; ch++) {
					s_value[ch] = loadcellModule.value[ch];
				}
				age = 0u;
			} else if (res == -EBADMSG) {
				/* Checksum fine, but not a loadcell data frame. Expected for the first
				 * cycles: the module still answers with its module-information frame
				 * until it has seen a steady period. If this never stops, the module
				 * does not see a fixed rate, or it is another firmware. */
				refused++;
			} else {
				failed++;   /* value[] is unchanged: never read it as a new weight */
			}
		}

		if (age != UINT32_MAX && age < UINT32_MAX - 1u) { age++; }
		s_age = age;

		if (++cycle >= 100u) {
			cycle = 0u;
			info("loadcell: res=%d age=%lu ch=[%ld,%ld,%ld,%ld] refused=%lu failed=%lu\n",
			     last_res, (unsigned long)age,
			     (long)loadcellModule.value[LOADCELLCHANNEL1],
			     (long)loadcellModule.value[LOADCELLCHANNEL2],
			     (long)loadcellModule.value[LOADCELLCHANNEL3],
			     (long)loadcellModule.value[LOADCELLCHANNEL4],
			     (unsigned long)refused, (unsigned long)failed);
		}

		/* osDelayUntil, not osDelay: the period must not drift with the time the
		 * exchange and the logging take. */
		next += LOOP_MS;
		if (osDelayUntil(next) != osOK) {
			/* The cycle overran its period: start a new schedule instead of catching
			 * up with frames closer together than 10 ms. */
			osDelay(LOOP_MS);
			next = osKernelGetTickCount();
		}
	}
}

/****************************************************************************************
 * Public entry points
 ****************************************************************************************/

/* 1 once detection + configuration have completed. */
uint8_t loadcell_module_s1_ready(void) { return s_configured; }

/* The last reading of a channel (LOADCELLCHANNEL1..4), in the unit of CELL_FULL_SCALE.
 * Returns 0 and writes *value only when a data frame arrived less than STALE_CYCLES ago;
 * otherwise -ENODATA, and *value is untouched. A weight of 0 and "no reading" are
 * different answers: never substitute one for the other.
 *
 * A reading can be up to one ADC conversion old (100 ms at 10 samples per second) even
 * when it is "fresh" here: the module repeats its last conversion in every frame. */
int loadcell_module_s1_get(uint8_t channel, int32_t *value)
{
	if (channel >= LOADCELL_CHANNELS || value == NULL) { return -EINVAL; }
	if (s_age >= STALE_CYCLES) { return -ENODATA; }
	*value = s_value[channel];
	return 0;
}

/* Ask the module task to zero a channel on its next cycle. Safe from any task. */
void loadcell_module_s1_tare(uint8_t channel)
{
	if (channel < LOADCELL_CHANNELS) {
		s_tare_request[channel] = 1u;
	}
}

/* Spawn the task. Call from main() BEFORE osKernelStart(): all module SPI on S1 blocks on
 * an RTOS semaphore, so no module I/O may happen before the scheduler runs.
 *
 * If a SECOND module shares the SPI bus (the S1 has two slots), guard every module call
 * with one shared mutex — the CodeBase drivers have no internal bus lock and use shared
 * static buffers — and let the other slot wait until this task has finished its detect
 * handshake. That also covers two loadcell modules, which share one pair of static
 * buffers in the driver: under the mutex each call completes before the next starts. */
void loadcell_module_s1_init(void)
{
	if (osThreadNew(loadcell_module_s1_task, NULL, &s_task_attrs) == NULL) {
		err("loadcell: failed to create task\n");
	}
}
