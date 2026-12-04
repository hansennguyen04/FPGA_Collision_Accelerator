# FPGA Collision Accelerator (TTA+ / RoboCore on TinyRISC-V)

This folder runs collision detection from RoboGPU (Liu et al., [`../2603.01517v1.pdf`](../2603.01517v1.pdf)) on an **Arty A7-100T** FPGA.
A TinyRISC-V RV32IM CPU drives a custom collision accelerator (the `NPU` block) through `CUSTOM-0` instructions.
The accelerator walks a prebuilt environment octree breadth-first and runs a 15-axis OBB-vs-AABB separating-axis test in FP32.

You can build the accelerator as one of two architectures, selected at synthesis time:

| `ARCH`               | `COLLISION_ARCH` | Description |
|----------------------|:---:|---|
| `robocore` (default) | 2 | RoboCore: preprocessing, then up to 6 box-normal and 9 edge tests, with early return |
| `tta_plus`           | 1 | TTA+: fixed 44-operation transport-triggered program; all 15 axes always evaluated |

Both run at 50 MHz in the scaled-down Arty configuration: 1 function unit, 1 active context, admission width 1.
They produce the same collision results and the same operation order as the published RoboGPU design.
They do **not** reproduce its throughput: the paper uses 4 function units and 128 contexts.
See [`docs/ARTY_A7_SCALED_ARCHITECTURE.md`](docs/ARTY_A7_SCALED_ARCHITECTURE.md) for the full comparison.

---

## 1. Folder layout

```
FPGA_Collision_Accelerator/
├── Makefile                      Top-level entry point (program / prog / run / verify)
├── prebuilt/
│   ├── out_robocore.bit          Ready-to-flash bitstreams (Vivado 2024.1, built 2026-10-04)
│   ├── out_tta_plus.bit
│   └── reports/                  Post-route NPU utilization for each variant
├── hw/                           ── FPGA IMPLEMENTATION ──
│   ├── srcs/
│   │   ├── collision_common/     ★ Accelerator RTL: tta_core, robocore_core, sact_core,
│   │   │                           traversal_engine, fp32_{addsub,mul,cmp}, schedulers, ...
│   │   ├── NPU.v                 ★ Accelerator top: CUSTOM-0 command decoder + AXI4 master
│   │   ├── sources_1/imports/    TinyRISC-V CPU, caches, MMU, SoC.v
│   │   ├── sources_1/bd/MMIO/    Vivado block design (MIG DDR3, AXI interconnect, UART, JTAG-AXI)
│   │   └── constrs_1/new/        Arty A7-100T pin and DDR3 constraints
│   ├── boot/                     BRAM bootloader (baked into the bitstream)
│   ├── sim/                      SystemVerilog testbenches + xsim run scripts
│   ├── tools/                    Python generators and verifiers for microcode/traces/config
│   ├── build_SoC.tcl             Full Vivado project → synth → impl → bitstream
│   ├── run_hw.sh                 Incremental build wrapper + programming
│   ├── program_bit.sh            Program an existing .bit file
│   ├── program.tcl / jtag_server.tcl
│   ├── create_collision_fp_ips.tcl  Xilinx floating-point IP generation
│   └── run_*_synth.tcl           Stand-alone synthesis of accelerator sub-blocks
├── firmware/                     ── FIRMWARE (runs on the RISC-V CPU) ──
│   ├── main.cc                   Main UART menu
│   ├── app/                      Menu, perf counters, CUSTOM-0 (cfu) wrappers, cache ops
│   ├── project/
│   │   ├── proj_menu.cc          Collision sub-menu
│   │   └── collision_detection/  ★ Driver (collision_accel), benchmarks, CPU reference,
│   │                               packed Cubby dataset, test vectors, host tests
│   ├── runtime/                  crt0.s, linker.ld, syscalls.c
│   ├── Makefile, collision_project.mk
│   └── upload.py                 JTAG-to-AXI firmware loader + UART console
└── docs/                         Architecture scope, Arty scaling, cycle-equivalence notes
```

Generated files go to `build/`, which git ignores.

---

## 2. Requirements

| Item | Version used / notes |
|---|---|
| Board | Digilent **Arty A7-100T** (`xc7a100tcsg324-1`) and a micro-USB cable |
| OS | Linux (tested on Ubuntu 22.04). On Windows, use WSL. |
| Vivado | **2024.1** (2023.2 also works). `vivado` must be in `PATH`. Install the Artix-7 device files and the **cable drivers**. |
| RISC-V GCC | SiFive `riscv64-unknown-elf-gcc` 10.1.0 (2020.08), in `PATH` |
| Python | `python3` with `pyserial` (`pip install pyserial`) |
| Host C++ | `g++` (only for `make host-test`) |

Pre-flight check:

```bash
vivado -version
riscv64-unknown-elf-g++ --version
python3 -c "import serial; print('pyserial OK')"
```

USB permissions. The Arty shows up as two devices: `/dev/ttyUSB0` (JTAG) and `/dev/ttyUSB1` (UART).

```bash
# one-time: install Xilinx cable drivers (path depends on your install)
sudo <Vivado>/2024.1/data/xicom/cable_drivers/lin64/install_script/install_drivers/install_drivers
# one-time: allow serial access without sudo (log out / in afterwards)
sudo usermod -aG dialout $USER
```

---

## 3. Running on the FPGA

Run every command from this folder (`FPGA_Collision_Accelerator/`).

### Step 1: Put the hardware on the board

Plug the Arty into USB. Then choose **one** of the two options below.

**Option A: Flash a prebuilt bitstream (about 1 minute, no synthesis)**

```bash
make program                  # RoboCore
make program ARCH=tta_plus    # TTA+
```

**Option B: Rebuild from RTL (about 30–60 minutes)**

Use this after changing the RTL, the bootloader, or `PLATFORM_CLOCK_HZ`.

```bash
make prog                     # RoboCore
make prog ARCH=tta_plus       # TTA+
```

`make prog` runs these steps:
1. Builds the bootloader into `build/boot/boot.hex`. This file becomes the CPU's boot ROM.
2. Runs `hw/build_SoC.tcl`, which:
   - creates the Vivado project in `build/hw/SoC/`
   - generates the FP32 IPs and the MMIO block design
   - synthesizes, implements and writes the bitstream
3. Copies the result to `build/out.bit` and `build/out_<arch>.bit`.
4. Writes timing and NPU utilization reports to `build/reports/`.
5. Programs the board.

`run_hw.sh` skips synthesis if `build/out.bit` is newer than every file under `hw/srcs`, `boot.hex` and `platform_config.h`, **and** the architecture you asked for matches `build/collision_arch.txt`.
Switching `ARCH` always forces a rebuild.

> The bitstream is loaded into SRAM, so it is lost on power-off. Repeat Step 1 after every power cycle.

### Step 2: Build, upload and run the firmware

```bash
make run
```

This runs four steps:
1. Starts a background Vivado JTAG-to-AXI server on port 3122.
2. Builds `build/fw/main.bin`.
3. Opens the UART at 115200 baud and prints `>> Listening on /dev/ttyUSBx ...`.
4. Waits for the bootloader.

**When you see `Listening on ...`, press the red `RESET` button on the Arty** (pin C2, `CPU_RESETN`).
The bootloader prints `SYNC` and the script writes the firmware into DDR3 at `0x60000000` over JTAG.
It then tells the CPU to jump to `0x60000000`. You get an interactive menu:

```
TinyRISC-V SoC Platform
 c: Collision accelerator
 p: Performance counter tests
 i: System info
main>
```

Press `c` to open the collision menu:

| Key | Test | What it does |
|:---:|---|---|
| `f` | Phase F OBB-AABB hardware test | 66 directed OBB/AABB pairs through the accelerator, checked against the CPU reference |
| `g` | Phase G-I scaled traversal test | Full octree traversal for 1, 16, 64 and 256 queries, checked against the reference |
| `c` | Full Cubby accelerator benchmark | 256 OBB queries against the 1,557-node Cubby octree. Prints CPU and accelerator cycles, breakdowns and PASS/FAIL |
| `x` | Back to main menu | |

Press `Ctrl+C` to leave the console. It also stops the background Vivado processes.

You don't need to re-flash the bitstream to change firmware: edit it, run `make run` again, and press RESET.

### Expected results (Full Cubby benchmark, 50 MHz)


All three tests should end in `PASS` with `Mismatches: 0`.
The line `Architecture: ...` tells you which bitstream is on the board.

---

## 4. Verifying without a board

```bash
make verify            # Python checks: source contract, config, microcode, TTA program, RoboCore schedule, 5,001 random cases
make host-test         # Host C++ build of the driver + reference vs. RoboGPU code (Phases A–F)
make sim-equivalence   # xsim RTL testbenches: cycle and spatial equivalence vs. the RoboGPU timing model (~30 s)
make fw_build          # Cross-compile the firmware only
```

These targets read the original RoboGPU sources in the parent folder: [`../collision_detection/`](../collision_detection/) (octree headers, OBB CSVs, simulator configs) and [`../RoboGPU/src/`](../RoboGPU/src/).
Keep this folder next to them. **Running on the FPGA (Section 3) does not need them.**

Simulation output goes to `build/sim/`. The sim scripts look for Vivado in `/home/Vivado/2024.1/bin` by default; override this with `VIVADO_BIN=/path/to/Vivado/2024.1/bin`.

---
