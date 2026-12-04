# Arty A7 scaled RoboGPU architecture

## Selected FPGA scale

The result-producing Arty A7-100T implementation uses one collision function
unit, one active collision context, and admission bandwidth one. Command 21
returns `0x53010101`, encoded as:

| Bits | Meaning | Value |
| --- | --- | ---: |
| 31:24 | Scaled-implementation marker (`S`) | `0x53` |
| 23:16 | Collision function units | 1 |
| 15:8 | Maximum active collision contexts | 1 |
| 7:0 | New-context admission bandwidth | 1 |

The published RoboGPU comparison configuration has four RT function units,
two admissions per function unit per cycle, and four 32-thread warps, giving
up to 128 collision contexts.

## What is the same

* The FPGA and RoboGPU execute the same OBB/AABB separating-axis collision
  algorithm and return the same collision bit.
* TTA+ dispatches the same 44 named operations in the same order and applies
  the same same-operation bypass/type-change routing rule.
* RoboCore executes Cluster C, up to six Cluster A stages, and up to nine
  Cluster B stages, followed by the source-defined `RT_RETURN` dispatch for an
  early separation on axes 1-14.
* Operation, skipped-stage, transition, and scalar-transfer counters use the
  same source-derived meanings.
* Both architecture selections use node configuration 8 and the frozen
  options recorded in `collision_comparison_config.mk`.

## What is different

* The FPGA processes one collision context at a time rather than as many as
  128 contexts across four function units.
* The current result-producing cores share FPGA floating-point resources over
  several cycles. RoboGPU models separate queued operation units with their
  configured latency and initiation interval.
* With one context there is no competition between contexts, so FPGA
  arbitration retries and operation-stall counters remain zero.
* Large batches take more cycles and have much lower throughput. The final
  collision answers remain unchanged, but total workload timing is not
  RoboGPU-cycle-equivalent.
* RoboGPU is a GPU simulator architecture model. The FPGA is synthesizable RTL,
  so it is not gate-for-gate identical to the simulator implementation.

## Correct claim

The Arty design is a **functionally equivalent, operation-compatible, scaled
hardware realization** of TTA+ or RoboCore. It is not a structurally identical
or end-to-end cycle-accurate reproduction of the published four-unit,
128-context RoboGPU configuration.

The separate `robogpu_spatial_scheduler.sv` verifies the full scheduling
contract, but that four-unit/128-context fabric is not connected to the
result-producing datapath because the combined design exceeds the A7-100T.

## Measured synthesis

Standalone result-producing NPU synthesis for the A7-100T at 70 MHz gives:

| Selection | LUTs | Registers | BRAM | DSPs | Setup slack |
| --- | ---: | ---: | ---: | ---: | ---: |
| TTA+ scaled | 4,235 | 6,590 | 2 | 6 | +6.981 ns |
| RoboCore scaled | 4,801 | 7,821 | 2 | 12 | +6.985 ns |

Both scaled NPU variants meet the 70 MHz synthesis constraint. Previous full
SoC place-and-route runs also fit with these single-context datapaths; changing
the implementation descriptor adds only constant/status decode logic.

## Run on an Arty A7-100T

From `Platform`, build and program TTA+, then open the UART terminal:

```sh
COLLISION_ARCH=1 make prog
make run
```

To switch to RoboCore, rebuild and program the other hardware selection, then
open the UART terminal again:

```sh
COLLISION_ARCH=2 make prog
make run
```

Run `make prog` once for each architecture selection. TTA+ and RoboCore are
different FPGA bitstreams; changing only the software cannot switch the RTL.
The build stamp now includes `1:1:1`, so an older or differently scaled
bitstream is rebuilt automatically.

The UART report should identify `TTA+ (Arty scaled)` or
`RoboCore (Arty scaled)`, print implementation config `0x53010101`, report one
function unit and one context, and finish with `PASS`. A different descriptor
or `FAIL` means the software and programmed bitstream do not match.
