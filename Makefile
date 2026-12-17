# CamBot developer shortcuts — `make help` lists targets.
#
# Thin wrapper around CMake/Ninja, OpenOCD and the host tools. Toolchain
# binaries are taken from PATH if present, otherwise from the VS Code Pico
# extension's install under ~/.pico-sdk (override any of them on the command
# line, e.g. `make flash OPENOCD=/usr/local/bin/openocd`).
#
# VARIANT selects the wheel-loop trigger and the build directory:
#   VARIANT=hw   (default) hardware timer -> ISR -> task notification   build/
#   VARIANT=tick vTaskDelayUntil on the RTOS tick                         build-tick/

PICO_HOME ?= $(HOME)/.pico-sdk
latest     = $(lastword $(sort $(wildcard $(PICO_HOME)/$(1))))
which      = $(shell command -v $(1) 2>/dev/null)

CMAKE    ?= $(or $(call which,cmake),$(call latest,cmake/*/CMake.app/Contents/bin/cmake))
NINJA    ?= $(or $(call which,ninja),$(call latest,ninja/*/ninja))
# Prefer the Pico extension's OpenOCD: it carries the RP2350 target scripts.
OPENOCD  ?= $(or $(call latest,openocd/*/openocd),$(call which,openocd))
OPENOCD_SCRIPTS ?= $(dir $(OPENOCD))scripts
GDB      ?= $(or $(call latest,toolchain/*/bin/arm-none-eabi-gdb),$(call which,arm-none-eabi-gdb))
SIZE     ?= $(or $(call latest,toolchain/*/bin/arm-none-eabi-size),$(call which,arm-none-eabi-size))
PYTHON3  ?= python3

VARIANT ?= hw
ifeq ($(VARIANT),tick)
  BUILD_DIR := build-tick
  CMAKE_FLAGS := -DCAMBOT_WHEEL_TICK_TRIGGER=ON -DCAMBOT_MOTOR_TEST=OFF
else ifeq ($(VARIANT),hw)
  BUILD_DIR := build
  CMAKE_FLAGS := -DCAMBOT_WHEEL_TICK_TRIGGER=OFF -DCAMBOT_MOTOR_TEST=OFF
else ifeq ($(VARIANT),motortest)
  BUILD_DIR := build-motortest
  CMAKE_FLAGS := -DCAMBOT_WHEEL_TICK_TRIGGER=OFF -DCAMBOT_MOTOR_TEST=DUTY
else ifeq ($(VARIANT),speedtest)
  BUILD_DIR := build-speedtest
  CMAKE_FLAGS := -DCAMBOT_WHEEL_TICK_TRIGGER=OFF -DCAMBOT_MOTOR_TEST=SPEED
else
  $(error VARIANT must be hw, tick, motortest or speedtest, got '$(VARIANT)')
endif
ELF := $(BUILD_DIR)/cambot.elf

OPENOCD_ARGS := -s "$(OPENOCD_SCRIPTS)" -f interface/cmsis-dap.cfg -f target/rp2350.cfg \
                -c "adapter speed 5000"

VENV   := .venv
VENV_PY := $(VENV)/bin/python

# Serial monitor / jitter analysis knobs
PORT    ?=
BAUD    ?= 115200
CSV     ?=
CH      ?= 1
NOMINAL ?= 2000
PLOT    ?=

.DEFAULT_GOAL := build
.PHONY: help test build both flash reset run monitor size gdbserver gdb jitter venv doctor clean distclean

help:  ## show this help
	@grep -hE '^[a-z-]+:.*## ' $(MAKEFILE_LIST) | \
	  awk -F':.*## ' '{printf "  \033[1m%-10s\033[0m %s\n", $$1, $$2}'
	@echo "  options: VARIANT=hw|tick  PORT=/dev/cu.xxx  CSV=capture.csv CH=1 NOMINAL=2000 PLOT=doc/x.png"

# Configure once; afterwards Ninja re-runs CMake by itself when CMakeLists changes.
$(BUILD_DIR)/build.ninja:
	"$(CMAKE)" -S . -B $(BUILD_DIR) -G Ninja -DCMAKE_MAKE_PROGRAM="$(NINJA)" $(CMAKE_FLAGS)

build: $(BUILD_DIR)/build.ninja  ## compile firmware (default target)
	"$(NINJA)" -C $(BUILD_DIR)
	@"$(SIZE)" $(ELF)

both:  ## compile both wheel-loop variants (hw + tick)
	$(MAKE) build VARIANT=hw
	$(MAKE) build VARIANT=tick

flash: build  ## compile and program via the Debug Probe, then run
	"$(OPENOCD)" $(OPENOCD_ARGS) -c "program $(ELF) verify reset exit"

reset:  ## reset the target without reflashing
	"$(OPENOCD)" $(OPENOCD_ARGS) -c "init" -c "reset run" -c "shutdown"

monitor: $(VENV)/.stamp  ## serial console (UART0 via Debug Probe), logged to logs/
	$(VENV_PY) tools/serial_log.py $(if $(PORT),--port $(PORT)) --baud $(BAUD)

run: flash monitor  ## flash, then open the serial console

size: build  ## section sizes of the current ELF

gdbserver:  ## start OpenOCD as a GDB server on :3333 (leave running)
	"$(OPENOCD)" $(OPENOCD_ARGS)

gdb: build  ## attach GDB to a running `make gdbserver`, load and halt at main
	"$(GDB)" $(ELF) -ex "target extended-remote :3333" -ex "monitor reset init" \
	  -ex "load" -ex "break main" -ex "continue"

jitter: $(VENV)/.stamp  ## period/jitter stats: make jitter CSV=cap.csv [CH=1 NOMINAL=2000 PLOT=x.png]
	@test -n "$(CSV)" || { echo "usage: make jitter CSV=capture.csv [CH=1] [NOMINAL=2000] [PLOT=doc/x.png]"; exit 2; }
	$(VENV_PY) tools/jitter_hist.py "$(CSV)" --channel "$(CH)" --nominal-us $(NOMINAL) $(if $(PLOT),--plot "$(PLOT)")

HOST_CC ?= cc
HOST_TEST_BIN := build-host/test_pi

test:  ## host unit tests for control code (PI, closed-loop sim, kinematics)
	@mkdir -p build-host
	$(HOST_CC) -std=c11 -O2 -Wall -Wextra -Werror -Ifirmware/src \
	  -o $(HOST_TEST_BIN) tests/test_pi.c firmware/src/control/pi.c -lm
	./$(HOST_TEST_BIN)
	$(HOST_CC) -std=c11 -O2 -Wall -Wextra -Werror -Ifirmware/src \
	  -o build-host/test_diff_drive tests/test_diff_drive.c firmware/src/control/diff_drive.c -lm
	./build-host/test_diff_drive

venv: $(VENV)/.stamp  ## create .venv with the host-tool requirements

$(VENV)/.stamp: tools/requirements.txt
	test -x $(VENV_PY) || $(PYTHON3) -m venv $(VENV)
	$(VENV_PY) -m pip install -q -r tools/requirements.txt
	@touch $@

doctor:  ## print the tool paths this Makefile resolved
	@printf "  %-8s %s\n" CMAKE "$(CMAKE)" NINJA "$(NINJA)" OPENOCD "$(OPENOCD)" \
	  SCRIPTS "$(OPENOCD_SCRIPTS)" GDB "$(GDB)" SIZE "$(SIZE)" BUILD "$(BUILD_DIR)"
	@for f in "$(CMAKE)" "$(NINJA)" "$(OPENOCD)" "$(GDB)" "$(SIZE)"; do \
	  test -x "$$f" || echo "  missing: $$f"; done

clean:  ## remove build outputs of the current VARIANT (keeps CMake cache)
	-"$(NINJA)" -C $(BUILD_DIR) clean

distclean:  ## delete all build directories
	rm -rf build build-tick build-motortest build-speedtest build-host
