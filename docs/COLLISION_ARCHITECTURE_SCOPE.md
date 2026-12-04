# Collision architecture comparison scope

## Frozen configurations

The checked configuration is recorded in `collision_comparison_config.mk`.
TTA+ uses `func_type=1`, `allow_return=0`, `optimize=0`, and node
configuration 8. RoboCore uses `func_type=0`, `allow_return=1`,
`run_parallel=0`, `optimize=0`, and node configuration 8.

The NPU returns `0x54544108` for this TTA+ point and `0x524f4208` for this
RoboCore point through command 20.

## Source contract

The TTA+ operation order follows `RoboGPU/src/cuda-sim/vulkan_ray_tracing.cc`:
44 collision operations consisting of 10 `RT_VEC_SUB`, one
`RT_RAY_XFORM_FUNC_OP`, nine `RT_DOT`, nine `RT_CROSS`, and 15
`RT_VEC_CMP` operations. This released-source sequence is the executable FPGA
contract, so metric 0 and `operation_dispatches` both report 44 per pair.
FPGA-local LOAD, REDUCE, and result-return states are not source operations and
are not added to that count. The paper's 47-uop decomposition is retained as a
separate paper-level description; it is not conflated with these controller
states. The operation opcodes are the values in
`RoboGPU/src/abstract_hardware_model.h`.

The TTA+ operation interconnect follows the rule in
`RoboGPU/src/gpgpu-sim/rt_func_units.cc`: consecutive operations with the same
type bypass it; a type change traverses it. The fixed sequence therefore has
38 transitions. The 207 primitive result writes are retained as a separate
scalar FP transfer metric and are not called RoboGPU interconnect traffic.

RoboCore follows one cluster-C preprocessing dispatch, up to six cluster-A
box-normal dispatches, and up to nine cluster-B edge-edge dispatches.
Conditional separation after axes 1-14 dispatches an explicit one-cycle
`RT_RETURN`; separation at axis 15 is ordinary completion because no collision
stage remains to skip.

## Implemented architectures

The result-producing NPU RoboCore is a **single-context realization**. One OBB/AABB pair is
in flight at a time. The four multiplier lanes expose parallel arithmetic
inside a stage, but the design does not reproduce RoboGPU's queues, multiple
in-flight thread contexts, cluster initiation intervals, arbitration, or
throughput under contention. Consequently it is operation- and result-
comparable at the frozen configuration, but it is not cycle-accurate or
structurally identical to the RoboGPU simulator model.

The result-producing NPU TTA+ is also a single-context operation-level
realization. Its named RoboGPU
operations own real scalar FP schedules and route through a physical
operation interconnect, but its internal scalar implementation and latency
are FPGA-specific. It is not a cycle-accurate copy of RoboGPU.

This fit-safe board configuration is identified as the Arty scaled
implementation (`1 FU / 1 context / width 1`) through ABI command 21. See
`ARTY_A7_SCALED_ARCHITECTURE.md` for the direct same/different comparison with
the published four-FU/128-context RoboGPU configuration.

`robogpu_rt_scheduler.sv` is the executable source-order oracle for the frozen
RoboGPU RT scheduling model. `robogpu_spatial_scheduler.sv` is a separately
implemented, synthesizable spatial realization. It contains four function
units, bandwidth two per unit, per-operation queues and pipelines, rotating
operation order, same-operation bypass, fixed-function direct routing, TTA+
interconnect pipelines, per-destination arbitration/retry queues, and
predicated RoboCore return behavior.

The spatial implementation matches the oracle cycle by cycle with the full
128-context frozen capacity. This checks 5,632 TTA+ and 1,244 RoboCore physical
pipeline dispatch tuples, including function-unit assignment, context ID,
operation, all counters, and every-cycle queue/execution/interconnect
occupancy. A separate adversarial oracle test checks 64 arbitration retries.

These spatial pipelines currently transport scheduling tokens, not collision
operands or results. They are not connected to `traversal_engine.sv`; the
programmed NPU therefore remains the result-producing single-context design
described above. Functional equivalence and scheduler cycle equivalence are
both proved, but in separate implementations. End-to-end FPGA cycle
equivalence is not proved.

## A7-100T feasibility

Vivado 2024.1 synthesis of the full frozen scheduling-only configurations gives:

| Architecture | LUTs | Registers | 70 MHz WNS |
| --- | ---: | ---: | ---: |
| TTA+, 4 FUs, 128 contexts | 41,853 | 5,223 | +2.800 ns |
| RoboCore, 4 FUs, 128 contexts | 48,222 | 5,809 | -5.696 ns |

The existing placed SoC uses 31,718 of the A7-100T's 63,400 LUTs. Replacing
its current TTA+ NPU (3,907 LUTs) with only the TTA+ scheduler would require
about 69,664 LUTs. Replacing its current RoboCore NPU (4,459 LUTs) with only
the RoboCore scheduler would require about 75,481 LUTs. Both estimates already
exceed the device and exclude the required multi-context arithmetic datapaths.
RoboCore also misses the 70 MHz scheduler constraint before integration.

Consequently, exact frozen-configuration end-to-end equivalence cannot be
placed on this Arty A7-100T implementation as it stands. It requires further
state/queue compaction plus real pipelined datapaths, a reduced comparison
configuration, or a larger FPGA. Reducing function units or contexts can make
an A7 implementation fit, but that is explicitly a scaled realization rather
than the frozen RoboGPU structure.

## Cycle-equivalence verification

Run `make verify-cycle-equivalence` and `make verify-spatial-equivalence` from
`Platform/sw/project/collision_detection`. The first test compares every acceptance,
operation start/completion, interconnect entry/start/exit, arbitration retry,
return, final completion, and per-cycle queue occupancy. The expected results
are 6,528 events over 410 cycles for TTA+, 674 events over 279 cycles for
RoboCore, and 352 events over 24 cycles for the forced-contention test.
The second test compares the full 128-context spatial implementation against
that oracle and checks 5,632 TTA+ and 1,244 RoboCore dispatches.

Set `ROBOGPU_RT_ARCH_TRACE=/path/to/trace.csv` when running a rebuilt RoboGPU
to enable the optional source trace added to `rt_func_units.cc`. The RoboGPU
source snapshot in this workspace is incomplete (its top-level build support,
including `version_detection.mk`, is absent), so it could not be rebuilt here.

## Counter meanings

* `operation_dispatches`: actual source-level operation/cluster dispatches.
  RoboCore includes an `RT_RETURN` dispatch for an axis-1..14 early exit.
* `interconnect transitions`: TTA+ operation type changes only.
* `scalar FP transfers`: primitive TTA+ result-bus writes (207 per pair).
* `skipped operations`: remaining RoboCore A/B cluster stages omitted by a
  conditional return; always zero for the frozen TTA+ configuration.
* `operation stall cycles`: failed dispatch/arbitration cycles. Both current
  single-context realizations report zero because there is no competing
  context. Fixed FP and interconnect delay is included in operation latency,
  not mislabeled as a stall.
* completion trace events carry an individual operation's measured latency
  and stall count in simulation.
