# RoboGPU RT cycle-equivalence work

## Completed

* Frozen TTA+ and RoboCore option overlays are in
  `collision_detection/robogpu_frozen_*.options`.
* `make_frozen_gpgpusim_config.py` creates complete simulator configurations.
* `robogpu_timing_model.py` independently reproduces the ordering in
  `rt_func_units.cc`, including effective interconnect sequencing.
* `robogpu_rt_scheduler.sv` models four RT function units, two admissions per
  unit per cycle, multiple contexts, operation latency/initiation, rotating
  operation order, bypass/direct routing, interconnect arbitration, retry,
  and one-cycle predicated returns.
* `verify_cycle_equivalence.py` compares all events and per-cycle occupancy.
* Optional `ROBOGPU_RT_ARCH_TRACE` instrumentation was added to RoboGPU.
* The scheduler now uses fixed-bound arbitration and divider-free queue/index
  wrapping, so Vivado can synthesize the source-order RTL.
* A separate spatial implementation maps TTA+ operations and RoboCore clusters
  to physical queue/pipeline modules and preserves the oracle's cycle behavior.
* The full four-function-unit, 128-context configuration is checked cycle by
  cycle, including physical operation-dispatch traces and occupancy.

## Verified results

| Workload | Contexts | Events | Cycles | Failed arbitration |
| --- | ---: | ---: | ---: | ---: |
| TTA+ frozen sequence | 32 | 6,528 | 410 | 0 |
| RoboCore axes 1-15 | 32 | 674 | 279 | 0 |
| Forced contention | 32 | 352 | 24 | 64 |
| Spatial TTA+ | 128 | 5,632 dispatches | 695 | 13,544 |
| Spatial RoboCore | 128 | 1,244 dispatches | 359 | 0 |

The host regression also passes 6,921 direct SACT comparisons, 256 packed
queries, and all 66 shared one-pair vectors.

## Synthesis feasibility result

Vivado 2024.1 synthesizes the full spatial scheduling configuration as follows:

| Architecture | LUTs | A7-100T LUT use | Registers | 70 MHz WNS |
| --- | ---: | ---: | ---: | ---: |
| TTA+, 4 FUs/128 contexts | 41,853 | 66.01% | 5,223 | +2.800 ns |
| RoboCore, 4 FUs/128 contexts | 48,222 | 76.06% | 5,809 | -5.696 ns |

The placed SoC already uses 31,718 LUTs. Removing its current single-context
NPU and adding either scheduling-only result still exceeds the 63,400-LUT
device, before adding parallel arithmetic. The reports are under
`Platform/build/reports`; `run_robogpu_spatial_scheduler_synth.tcl` accepts
`<func_type> <max_contexts> <function_units> <queue_depth>`.

## Remaining before the FPGA claim

1. Reduce scheduler area and close RoboCore timing, or select a larger FPGA.
2. Add operand/result storage and real multi-context arithmetic to every
   modeled operation pipeline.
3. Connect scheduler admission/completion and memory flow to the traversal engine.
4. Supply results from those arithmetic pipelines without extending
   the modeled completion cycle.
5. Place and route both architecture selections at 70 MHz.
6. Compare a complete RoboGPU run against post-route FPGA cycle traces.

Until those items are complete, the correct claim is: **the standalone spatial
RTL scheduler is cycle/trace-equivalent and synthesis-proven at the full frozen
point; the programmed collision NPU is still functionally and operation-
sequence comparable, not end-to-end cycle-equivalent.**
