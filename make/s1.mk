# =============================================================================
# GOcontroll Moduline S1 — generieke build-laag (include vanuit een dunne Makefile)
# =============================================================================
# Toolchain : arm-none-eabi-gcc 14.2 (GNU Arm Embedded)
# Programmer: SEGGER J-Link CLI (JLink.exe, JLinkGDBServerCL.exe)
# Doel-MCU  : STM32H573RI (Cortex-M33 + single-precision FPU) + FreeRTOS
#
# Dit bestand bevat ALLE generieke, stabiele build-regels voor de S1. Een
# applicatie-repo levert enkel een DUNNE root-Makefile die deze variabelen zet en
# dit bestand include't:
#
#   PROJECT     := <slug>                            (application-builder marker-blok)
#   UNIT_DIRS   := application/modem application/...  (application-builder marker-blok)
#   CODEBASE    := GOcontroll-CodeBase               (pad naar deze submodule op de repo-root)
#   APP_DIR     := application                       (gegenereerde C)
#   BUILD_DIR   := build                             (objecten/intermediates)
#   DEPLOY_DIR  := deploy                            (binaries)
#
#   include $(CODEBASE)/make/s1.mk
#
# LET OP: al deze paden zijn relatief aan de map waarin `make` draait — niet aan
# dit bestand. Bovenstaand voorbeeld toont de layout waarin de Makefile op de
# repo-root staat. In de standalone project-layout staat de Makefile in
# application/ en zijn de waarden navenant anders (APP_DIR := ., BUILD_DIR :=
# ../build, DEPLOY_DIR := ../deploy, UNIT_DIRS zonder application/-prefix).
# Deze build-laag ondersteunt beide: schrijf niets pad-afhankelijks hard, maar
# leid het af van de variabelen hierboven (zie het gegenereerde flash-script).
#
# Targets:
#   make            Build everything (default).
#   make build      Same as above.
#   make clean      Remove build/ and the binaries in deploy/ (keeps CHANGELOG.md).
#   make flash      Flash via J-Link (SWD).
#   make erase      Mass-erase the STM32 via J-Link.
#   make reset      Reset target via J-Link.
#   make gdbserver  Start JLinkGDBServer in foreground (port 2331).
#   make debug      Start arm-none-eabi-gdb attached to gdbserver and loaded.
#   make rtt        Open JLinkRTTClient (after a build/flash with RTT enabled).
#   make rtt_watch  Heap/stack critical monitor — hides noise, shows only events.
#   make size       Print section sizes of the ELF.
# =============================================================================

# ----- Defaults (overschrijfbaar door de dunne Makefile) ---------------------
PROJECT    ?= app
CODEBASE   ?= GOcontroll-CodeBase
APP_DIR    ?= application
BUILD_DIR  ?= build
DEPLOY_DIR ?= deploy
UNIT_DIRS  ?=

# ----- Shell -------------------------------------------------------------
# Windows: use Git Bash so mkdir -p / rm -rf work. Linux/macOS: system bash.
ifeq ($(OS),Windows_NT)
GIT_USR_BIN := C:/PROGRA~1/Git/usr/bin
SHELL := $(GIT_USR_BIN)/bash.exe
# SHELL alleen is niet genoeg: make op Windows omzeilt de shell voor recepten
# zonder shell-metateken en start die regel direct met CreateProcess. `mkdir -p`,
# `rm -rf` en `nproc` zijn dan onvindbaar zodra make niet vanuit Git Bash start
# (PowerShell, cmd, de Configurator) -- Git's usr/bin staat immers alleen binnen
# Git Bash in het PATH. Vooraan het PATH zetten dekt alle recepten in een keer.
export PATH := $(GIT_USR_BIN);$(PATH)
else
SHELL := /bin/bash
endif

TARGET_MCU := STM32H573xx
CHIP_JLINK := STM32H573RI

# ----- Toolchain -------------------------------------------------------------
CROSS_COMPILE ?= arm-none-eabi-
CC      := $(CROSS_COMPILE)gcc
CXX     := $(CROSS_COMPILE)g++
AS      := $(CROSS_COMPILE)gcc -x assembler-with-cpp
LD      := $(CROSS_COMPILE)gcc
OBJCOPY := $(CROSS_COMPILE)objcopy
SIZE    := $(CROSS_COMPILE)size
GDB     := $(CROSS_COMPILE)gdb

# Python voor de hulpscripts (rtt_watch, stack-check). Op Windows heet de
# interpreter `python`; `python3` is daar vaak alleen de Microsoft Store-stub.
ifeq ($(OS),Windows_NT)
PYTHON  ?= python
else
PYTHON  ?= python3
endif

# J-Link CLI.
# Windows: installed under "Program Files\SEGGER\JLink_Vxxx\". Override on the
# command line if your install path or version differs:
#   make flash JLINK_DIR="C:/Program Files/SEGGER/JLink_V880"
# Linux: the SEGGER .deb symlinks JLinkExe/JLinkGDBServerCLExe/JLinkRTTClientExe
# onto PATH, so JLINK_DIR is empty by default. Set it for a non-standard install:
#   make flash JLINK_DIR=/opt/SEGGER/JLink
ifeq ($(OS),Windows_NT)
JLINK_DIR    ?= C:/Program Files/SEGGER/JLink_V876
JLINK        := "$(JLINK_DIR)/JLink.exe"
JLINK_GDB    := "$(JLINK_DIR)/JLinkGDBServerCL.exe"
JLINK_RTT    := "$(JLINK_DIR)/JLinkRTTClient.exe"
else
JLINK_DIR    ?=
JLINK        := $(if $(JLINK_DIR),$(JLINK_DIR)/JLinkExe,JLinkExe)
JLINK_GDB    := $(if $(JLINK_DIR),$(JLINK_DIR)/JLinkGDBServerCLExe,JLinkGDBServerCLExe)
JLINK_RTT    := $(if $(JLINK_DIR),$(JLINK_DIR)/JLinkRTTClientExe,JLinkRTTClientExe)
endif
JLINK_IF     ?= SWD
JLINK_SPEED  ?= 4000

# ----- Linker script & startup ----------------------------------------------
LINKER_SCRIPT := $(CODEBASE)/code/stm/STM32H573RITX_FLASH.ld
STARTUP_SRC   := $(CODEBASE)/code/stm/Core/Startup/startup_stm32h573ritx.s

# ----- CPU / FPU flags -------------------------------------------------------
# STM32H573 = Cortex-M33 + single-precision FPU (fpv5-sp-d16).
# We use the FreeRTOS ARM_CM33_NTZ (non-TrustZone) port, so no -mcmse.
CPU_FLAGS := -mcpu=cortex-m33 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard

# ----- Defines ---------------------------------------------------------------
# GOCONTROLL_STM selects the S1 platform inside the codebase.
DEFINES := \
	-D$(TARGET_MCU) \
	-DUSE_HAL_DRIVER \
	-DGOCONTROLL_STM \
	-DUSE_FULL_LL_DRIVER=0

# ----- Include paths ---------------------------------------------------------
# Per-unit -I entries worden afgeleid uit UNIT_DIRS (door de dunne Makefile gezet).
UNIT_INCLUDES := $(foreach d,$(UNIT_DIRS),-I$(d))
INCLUDES = \
	-I$(APP_DIR)/app/src \
	$(UNIT_INCLUDES) \
	-I$(CODEBASE)/code \
	-I$(CODEBASE)/code/modules \
	-I$(CODEBASE)/code/stm/Core/Inc \
	-I$(CODEBASE)/code/stm/Drivers/CMSIS/Include \
	-I$(CODEBASE)/code/stm/Drivers/CMSIS/Device/ST/STM32H5xx/Include \
	-I$(CODEBASE)/code/stm/Drivers/STM32H5xx_HAL_Driver/Inc \
	-I$(CODEBASE)/code/stm/Drivers/STM32H5xx_HAL_Driver/Inc/Legacy \
	-I$(CODEBASE)/code/stm/Drivers/segger/Inc \
	-I$(CODEBASE)/code/stm/Middlewares/Third_Party/FreeRTOS/Source/include \
	-I$(CODEBASE)/code/stm/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2 \
	-I$(CODEBASE)/code/stm/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM33_NTZ/non_secure

# ----- Sources ---------------------------------------------------------------
# Application sources (every .c under $(APP_DIR)/app/src/).
APP_SOURCES := $(wildcard $(APP_DIR)/app/src/*.c)

# Unit sources - elke unit-map (uit UNIT_DIRS) levert zijn src/*.c aan.
UNIT_SOURCES := $(foreach d,$(UNIT_DIRS),$(wildcard $(d)/src/*.c))

# GOcontroll public codebase - root .c files. We compile them all; each has an
# internal GOCONTROLL_STM branch (or is platform-agnostic).
#
# Module drivers: ALL types the configurator offers (input, 4-20 mA, bridge,
# output, loadcell), not only the ones a project uses. The application-builder never edits
# the build rules, so a list with only GO_module_input.c let every project with an
# output or bridge module fail at link time (undefined reference to
# GO_module_output_*). -ffunction-sections plus --gc-sections drop the drivers a
# project does not call, so this costs no flash.
CODEBASE_ROOT_SOURCES := \
	$(CODEBASE)/code/GO_board.c \
	$(CODEBASE)/code/GO_communication_can.c \
	$(CODEBASE)/code/GO_communication_esp.c \
	$(CODEBASE)/code/GO_communication_modules.c \
	$(CODEBASE)/code/GO_communication_mqtt.c \
	$(CODEBASE)/code/GO_controller_info.c \
	$(CODEBASE)/code/GO_fault.c \
	$(CODEBASE)/code/GO_gps.c \
	$(CODEBASE)/code/GO_memory.c \
	$(CODEBASE)/code/modules/GO_module_bridge.c \
	$(CODEBASE)/code/modules/GO_module_input.c \
	$(CODEBASE)/code/modules/GO_module_input_420ma.c \
	$(CODEBASE)/code/modules/GO_module_loadcell.c \
	$(CODEBASE)/code/modules/GO_module_output.c \
	$(CODEBASE)/code/print.c

# STM32H5 platform glue (peripheral inits, IRQ vectors, system clock, etc.).
STM_CORE_SOURCES := $(wildcard $(CODEBASE)/code/stm/Core/Src/*.c)

# STM32H5 HAL drivers - every Src/*.c is compiled; each is internally gated
# by HAL_<MODULE>_MODULE_ENABLED defines in stm32h5xx_hal_conf.h, so unused
# modules emit nothing.
HAL_SOURCES := $(wildcard $(CODEBASE)/code/stm/Drivers/STM32H5xx_HAL_Driver/Src/*.c)

# SEGGER RTT for SEGGER_RTT_printf() / info() output over J-Link.
SEGGER_SOURCES := $(wildcard $(CODEBASE)/code/stm/Drivers/segger/Src/*.c)

# FreeRTOS V10.6.2 - kernel + ARM_CM33_NTZ port + heap_4 + CMSIS_RTOS_V2.
FREERTOS_DIR := $(CODEBASE)/code/stm/Middlewares/Third_Party/FreeRTOS/Source
FREERTOS_SOURCES := \
	$(FREERTOS_DIR)/tasks.c \
	$(FREERTOS_DIR)/list.c \
	$(FREERTOS_DIR)/queue.c \
	$(FREERTOS_DIR)/timers.c \
	$(FREERTOS_DIR)/event_groups.c \
	$(FREERTOS_DIR)/stream_buffer.c \
	$(FREERTOS_DIR)/croutine.c \
	$(FREERTOS_DIR)/CMSIS_RTOS_V2/cmsis_os2.c \
	$(FREERTOS_DIR)/portable/GCC/ARM_CM33_NTZ/non_secure/port.c \
	$(FREERTOS_DIR)/portable/GCC/ARM_CM33_NTZ/non_secure/portasm.c \
	$(FREERTOS_DIR)/portable/MemMang/heap_4.c

C_SOURCES := \
	$(APP_SOURCES) \
	$(UNIT_SOURCES) \
	$(CODEBASE_ROOT_SOURCES) \
	$(STM_CORE_SOURCES) \
	$(HAL_SOURCES) \
	$(SEGGER_SOURCES) \
	$(FREERTOS_SOURCES)

ASM_SOURCES := $(STARTUP_SRC)

# ----- Object files (mirror source tree under build/) ------------------------
OBJECTS := \
	$(addprefix $(BUILD_DIR)/, $(C_SOURCES:.c=.o)) \
	$(addprefix $(BUILD_DIR)/, $(ASM_SOURCES:.s=.o))

DEPS := $(OBJECTS:.o=.d)

# ----- Compiler flags --------------------------------------------------------
OPT      ?= -Og
CSTD     := -std=gnu11
WARNINGS := -Wall -Wextra -Wshadow -Wundef
COMMON_CFLAGS := \
	$(CPU_FLAGS) \
	$(DEFINES) \
	$(INCLUDES) \
	$(OPT) \
	-g3 -gdwarf-2 \
	-ffunction-sections -fdata-sections \
	-fno-common \
	-fstack-usage \
	-MMD -MP

CFLAGS   := $(COMMON_CFLAGS) $(CSTD) $(WARNINGS)
ASFLAGS  := $(CPU_FLAGS) -g3 -gdwarf-2 -MMD -MP

# ----- Linker flags ----------------------------------------------------------
LDFLAGS := \
	$(CPU_FLAGS) \
	-T$(LINKER_SCRIPT) \
	-specs=nano.specs \
	-specs=nosys.specs \
	-u _printf_float \
	-Wl,--gc-sections \
	-Wl,--print-memory-usage \
	-Wl,-Map=$(DEPLOY_DIR)/$(PROJECT).map \
	-Wl,--no-warn-rwx-segments

LDLIBS := -lc -lm -lnosys

# =============================================================================
# Build rules
# =============================================================================
ELF := $(DEPLOY_DIR)/$(PROJECT).elf
HEX := $(DEPLOY_DIR)/$(PROJECT).hex
BIN := $(DEPLOY_DIR)/$(PROJECT).bin

# Project-independent deploy artifact (application repos track it for rollback).
# Always a copy of the current $(HEX). `make flash` itself loads $(BIN).
FIRMWARE := $(DEPLOY_DIR)/firmware.hex

# Load address for $(BIN). A raw binary carries no address, so this MUST equal
# ORIGIN(FLASH) in $(LINKER_SCRIPT): objcopy -O binary starts the image at the
# lowest loadable section, .isr_vector at the start of FLASH.
FLASH_BASE := 0x08000000

.PHONY: all build clean flash erase reset gdbserver debug rtt rtt_watch size stack-check help
.DEFAULT_GOAL := all

all: build
build: $(ELF) $(HEX) $(BIN) $(FIRMWARE) size

# Compile C
$(BUILD_DIR)/%.o: %.c
	@mkdir -p $(dir $@)
	@echo "  CC   $<"
	@$(CC) $(CFLAGS) -c $< -o $@

# Assemble startup
$(BUILD_DIR)/%.o: %.s
	@mkdir -p $(dir $@)
	@echo "  AS   $<"
	@$(AS) $(ASFLAGS) -c $< -o $@

# Link
$(ELF): $(OBJECTS) $(LINKER_SCRIPT)
	@mkdir -p $(dir $@)
	@echo "  LD   $@"
	@$(LD) $(OBJECTS) $(LDFLAGS) $(LDLIBS) -o $@

# Binary outputs
$(HEX): $(ELF)
	@echo "  HEX  $@"
	@$(OBJCOPY) -O ihex $< $@

$(BIN): $(ELF)
	@echo "  BIN  $@"
	@$(OBJCOPY) -O binary $< $@

# Stable-named copy for the J-Link flash script.
$(FIRMWARE): $(HEX)
	@echo "  CP   $@"
	@cp $< $@

size: $(ELF)
	@echo "---"
	@$(SIZE) $(ELF)

# Verwijdert build-output: de hele build/-map + de binaries in deploy/.
# deploy/CHANGELOG.md (release-historie, geschreven door de Deploy-stap van de
# Configurator) blijft staan: clean wist alleen wat de build zelf genereert.
clean:
	@echo "  RM   $(BUILD_DIR)"
	@rm -rf $(BUILD_DIR)
	@echo "  RM   $(DEPLOY_DIR) binaries  (CHANGELOG.md blijft behouden)"
	@rm -f $(ELF) $(HEX) $(BIN) $(DEPLOY_DIR)/$(PROJECT).map $(FIRMWARE)

# =============================================================================
# Flash / debug via J-Link CLI
# =============================================================================
JLINK_BASE_OPTS := -Device $(CHIP_JLINK) -If $(JLINK_IF) -Speed $(JLINK_SPEED) -AutoConnect 1

# ----- flash: script wordt gegenereerd, niet statisch ingelezen ---------------
# J-Link Commander kent geen variabelen, dus een statisch .jlink-script moet het
# firmware-pad hardcoderen. Dat pad is relatief aan de werkdirectory van
# JLink.exe — en die verschilt per project-layout ($(DEPLOY_DIR) is `deploy` als
# make op de repo-root draait, `../deploy` in de standalone layout waarin make in
# application/ draait). Een statisch script kan dus maar één layout kloppen.
#
# Dat faalde bovendien STIL: JLink meldt "Failed to open file", loopt daarna
# gewoon door met `r` + `g`, en geeft exit-code 0. De controller reset dan op de
# OUDE firmware terwijl `make flash` succes rapporteert.
#
# Daarom genereren we het script per build met een absoluut pad, afgeleid van
# $(BIN). Werkt in elke layout, ongeacht waar make draait.
#
# We flashen de .bin (loadbin op $(FLASH_BASE)), niet de .hex. Inhoudelijk
# identiek; alleen de alignment-gaatjes tussen secties worden 0x00 i.p.v.
# ongemoeid gelaten. verifybin leest daarna de volledige image terug.
#
# Ook s1.mk zelf is prerequisite: anders blijft na een CodeBase-update het oude
# gegenereerde script staan (de firmware is dan niet nieuwer) en flasht make
# stil met het vorige recept. Prerequisites worden direct geëxpandeerd, en er
# is hierboven niets ge-include'd, dus lastword(MAKEFILE_LIST) is dit bestand.
JLINK_FLASH_SCRIPT := $(BUILD_DIR)/flash.jlink

$(JLINK_FLASH_SCRIPT): $(BIN) $(lastword $(MAKEFILE_LIST))
	@mkdir -p $(dir $@)
	@printf '// Generated by make/s1.mk - do not edit.\nr\nhalt\nloadbin %s %s\nverifybin %s %s\nr\ng\nq\n' \
	    '$(abspath $(BIN))' '$(FLASH_BASE)' '$(abspath $(BIN))' '$(FLASH_BASE)' > $@

flash: $(JLINK_FLASH_SCRIPT)
	@echo "  FLASH $(BIN) @ $(FLASH_BASE)  (via J-Link, $(CHIP_JLINK))"
	@$(JLINK) $(JLINK_BASE_OPTS) -CommanderScript $(JLINK_FLASH_SCRIPT)

erase:
	@echo "  ERASE $(CHIP_JLINK)"
	@$(JLINK) $(JLINK_BASE_OPTS) -CommanderScript $(CODEBASE)/make/jlink/erase.jlink

reset:
	@echo "  RESET $(CHIP_JLINK)"
	@$(JLINK) $(JLINK_BASE_OPTS) -CommanderScript $(CODEBASE)/make/jlink/reset.jlink

# ----- gdbserver: draait standaard ZONDER de target te halten ----------------
# JLinkGDBServer halt de core by default zodra hij verbindt, en wacht dan op een
# GDB-client die `continue` geeft. Wie de server alleen start om RTT of
# `make rtt_watch` te voeden, ziet zijn applicatie daardoor stilvallen op het
# moment dat de server opkomt. Dat leest als een crash of een hang in de
# firmware, terwijl de CPU simpelweg gehalt is en er niets mis is — een
# faalmodus die kostbaar is omdat je hem in de firmware gaat zoeken.
#
# De twee gebruiken zijn niet in één default te verenigen, dus `-nohalt` aan:
# dit target wordt vooral als RTT-doorgeefluik gebruikt (`rtt` en `rtt_watch`
# hangen er allebei aan en willen per definitie een lopende target). Stap-voor-
# stap debuggen doe je met `make debug`, dat zelf `monitor reset` + `load`
# stuurt en dus niet op de connect-halt leunt.
#
# Oude gedrag terug: `make gdbserver HALT=1`.
gdbserver:
	@echo "  GDB-SERVER  $(CHIP_JLINK)  (port 2331, RTT on,$(if $(HALT), halt-on-connect, nohalt))"
	@$(JLINK_GDB) -select USB -device $(CHIP_JLINK) -if $(JLINK_IF) -speed $(JLINK_SPEED) -port 2331 -rtos GDBServer/RTOSPlugin_FreeRTOS $(if $(HALT),,-nohalt)

# Interactive GDB session. Run `make gdbserver` in a second terminal first.
debug: $(ELF)
	@$(GDB) -ex "target remote :2331" -ex "monitor reset" -ex "load" -ex "monitor reset" $(ELF)

rtt:
	@echo "  RTT  client (connect to running JLinkGDBServer or after flash)"
	@$(JLINK_RTT)

# Heap/stack critical monitor — shows only memory events, hides all other output.
# Requires JLinkGDBServer on telnet port 19021 (make gdbserver in a second terminal).
# AUTO=1    start JLinkGDBServer automatically (single terminal)
# VERBOSE=1 also show OK (green) heap/stack readings
rtt_watch:
	@echo "  RTT-WATCH  heap/stack monitor (Ctrl-C to stop)"
	@echo "             heap warn<4096B crit<1024B  |  stack warn<64w crit<16w"
	@$(PYTHON) $(CODEBASE)/make/rtt_watch.py \
	    --jlink-dir "$(JLINK_DIR)" \
	    --device $(CHIP_JLINK) \
	    --jlink-if $(JLINK_IF) \
	    --speed $(JLINK_SPEED) \
	    $(if $(AUTO),--auto,) \
	    $(if $(VERBOSE),--verbose,)

# Analyse .su files from the last build. Run 'make build' first.
stack-check:
	@$(PYTHON) $(CODEBASE)/make/stack_check.py $(BUILD_DIR)

help:
	@echo "Targets:  all  clean  flash  erase  reset  gdbserver  debug  rtt  rtt_watch  size  stack-check"
	@echo "Vars:     OPT=-Og|-O2|-O0   JLINK_DIR=<path>   JLINK_SPEED=<kHz>"
	@echo "          AUTO=1  (rtt_watch: start gdbserver automatically)"
	@echo "          VERBOSE=1  (rtt_watch: also show OK heap/stack values)"

-include $(DEPS)
