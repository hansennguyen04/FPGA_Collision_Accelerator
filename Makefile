# FPGA Collision Accelerator: top-level Makefile
#
#   make program ARCH=robocore      Program a prebuilt bitstream (no synthesis)
#   make prog    ARCH=robocore      Build bootloader + synthesize + program
#   make run                        Build firmware, upload over JTAG, open UART console
#
# ARCH is robocore (default) or tta_plus. COLLISION_ARCH=1|2 from the
# environment is also accepted (1 = TTA+, 2 = RoboCore).

ROOT_DIR     := $(shell pwd)
BUILD_DIR    := $(ROOT_DIR)/build
FW_DIR       := $(ROOT_DIR)/firmware
BOOT_DIR     := $(ROOT_DIR)/hw/boot
PREBUILT_DIR := $(ROOT_DIR)/prebuilt
COLLISION_DIR := $(FW_DIR)/project/collision_detection

ARCH ?= robocore
ifeq ($(origin COLLISION_ARCH),undefined)
  ifeq ($(ARCH),robocore)
    COLLISION_ARCH := 2
  else ifeq ($(ARCH),tta_plus)
    COLLISION_ARCH := 1
  else
    $(error ARCH must be robocore or tta_plus)
  endif
else
  ARCH := $(if $(filter 1,$(COLLISION_ARCH)),tta_plus,robocore)
endif
export COLLISION_ARCH

BIT ?= $(PREBUILT_DIR)/out_$(ARCH).bit

VIVADO_JUNK := *.str *.debug *.log *.jou *.pb vivado*.backup.* .Xil/

.PHONY: help program prog run fw_build verify host-test sim-equivalence \
        kill_server clean_logs clean fw_clean hw_clean

help:
	@echo "FPGA Collision Accelerator (Arty A7-100T)"
	@echo ""
	@echo "  make program [ARCH=robocore|tta_plus]  Program a prebuilt bitstream"
	@echo "  make prog    [ARCH=robocore|tta_plus]  Synthesize from RTL and program (~30-60 min)"
	@echo "  make run                               Build firmware, upload, open UART menu"
	@echo "  make fw_build                          Build firmware only (build/fw/main.bin)"
	@echo "  make verify                            Python architecture checks (no board)"
	@echo "  make host-test                         Host-side C++ model test (no board)"
	@echo "  make sim-equivalence                   xsim cycle-equivalence testbenches (no board)"
	@echo "  make clean                             Remove build/"

# ---------------------------------------------------------------- hardware
program: kill_server
	@echo ">> [HW] Programming prebuilt $(ARCH) bitstream: $(BIT)"
	bash ./hw/program_bit.sh "$(BIT)"
	@$(MAKE) --no-print-directory clean_logs

prog: kill_server clean_logs
	@echo ">> [BOOT] Building bootloader (boot.hex is baked into the bitstream)..."
	$(MAKE) -C $(BOOT_DIR) all BUILD_DIR=$(BUILD_DIR)/boot
	@echo ">> [HW] Synthesizing $(ARCH) (COLLISION_ARCH=$(COLLISION_ARCH)) and programming..."
	bash ./hw/run_hw.sh
	@$(MAKE) --no-print-directory clean_logs

# ---------------------------------------------------------------- firmware
run: kill_server
	@echo ">> [SERVER] Starting Vivado JTAG-to-AXI server in background..."
	@mkdir -p $(BUILD_DIR)
	@python3 -c "import socket; socket.create_connection(('localhost', 3122), 0.1)" 2>/dev/null || \
	(nohup vivado -mode tcl -source $(ROOT_DIR)/hw/jtag_server.tcl -notrace -nolog -nojournal > $(BUILD_DIR)/jtag_server.log 2>&1 &)
	@$(MAKE) --no-print-directory fw_build
	@echo ">> [UART] Uploading firmware and opening console..."
	@$(MAKE) --no-print-directory clean_logs
	python3 $(FW_DIR)/upload.py $(BUILD_DIR)/fw/main.bin

fw_build:
	@echo ">> [FW] Building collision firmware..."
	@mkdir -p $(BUILD_DIR)/fw
	$(MAKE) -C $(FW_DIR) all BUILD_DIR=$(BUILD_DIR)/fw

# ---------------------------------------------------------------- verification (no board)
verify:
	$(MAKE) -C $(COLLISION_DIR) verify-architecture

host-test:
	$(MAKE) -C $(COLLISION_DIR) host-test

sim-equivalence:
	$(MAKE) -C $(COLLISION_DIR) verify-cycle-equivalence
	$(MAKE) -C $(COLLISION_DIR) verify-spatial-equivalence

# ---------------------------------------------------------------- housekeeping
kill_server:
	@echo ">> [SERVER] Stopping background Vivado / hw_server processes..."
	-@killall -9 vivado hw_server 2>/dev/null || true

clean_logs:
	@rm -rf $(VIVADO_JUNK)

fw_clean:
	$(MAKE) -C $(FW_DIR) clean BUILD_DIR=$(BUILD_DIR)/fw

hw_clean:
	$(MAKE) -C $(BOOT_DIR) clean BUILD_DIR=$(BUILD_DIR)/boot
	rm -rf $(BUILD_DIR)/hw

clean: kill_server clean_logs
	rm -rf $(BUILD_DIR)
