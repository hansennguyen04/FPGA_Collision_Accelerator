#!/usr/bin/env python3
"""Compare XSim's complete RT scheduler trace with the RoboGPU source model."""

from pathlib import Path

import robogpu_timing_model


TRACE_NAMES = (
    "ACCEPT", "START", "COMPLETE", "DONE", "IC_ENTER", "ARB_FAIL",
    "IC_EXIT", "IC_START",
)
TRACE_PATHS = {
    "tta": Path("/tmp/robogpu_rtl_tta.csv"),
    "robocore": Path("/tmp/robogpu_rtl_robocore.csv"),
    "contention": Path("/tmp/robogpu_rtl_contention.csv"),
}


def load_actual(path: Path):
    if not path.exists():
        raise RuntimeError(f"missing RTL trace {path}; run the XSim scheduler test first")
    events = []
    snapshots = []
    for line_number, line in enumerate(path.read_text(encoding="ascii").splitlines(), 1):
        fields = [int(value) for value in line.split(",")]
        if len(fields) != 9:
            raise RuntimeError(f"{path}:{line_number}: expected 9 CSV fields")
        cycle, unit, event, context, op, op_input, op_exec, ic, awaiting = fields
        if event == 8:
            snapshots.append((cycle, op_input, op_exec, ic, awaiting))
        elif 0 <= event < len(TRACE_NAMES):
            events.append((cycle, unit, TRACE_NAMES[event], context, op))
        else:
            raise RuntimeError(f"{path}:{line_number}: invalid event {event}")
    return events, snapshots


def first_difference(expected, actual):
    for index, (left, right) in enumerate(zip(expected, actual)):
        if left != right:
            return index, left, right
    if len(expected) != len(actual):
        return min(len(expected), len(actual)), "end", "end"
    return None


def verify(architecture: str) -> tuple[int, int]:
    if architecture == "contention":
        expected_events, expected_snapshots = \
            robogpu_timing_model.run_contention(count=32)
    else:
        expected_events, expected_snapshots = robogpu_timing_model.run(
            architecture, count=32)
    actual_events, actual_snapshots = load_actual(TRACE_PATHS[architecture])
    difference = first_difference(expected_events, actual_events)
    if difference:
        raise RuntimeError(f"{architecture} event mismatch: {difference}")
    difference = first_difference(expected_snapshots, actual_snapshots)
    if difference:
        raise RuntimeError(f"{architecture} occupancy mismatch: {difference}")
    return len(actual_events), len(actual_snapshots)


def main():
    tta_events, tta_cycles = verify("tta")
    robo_events, robo_cycles = verify("robocore")
    contention_events, contention_cycles = verify("contention")
    print("RoboGPU/RTL cycle equivalence PASS")
    print(f"  TTA+: {tta_events} events across {tta_cycles} cycles")
    print(f"  RoboCore: {robo_events} events across {robo_cycles} cycles")
    print(f"  Contention: {contention_events} events across "
          f"{contention_cycles} cycles, including forced arbitration retries")
    print("  Compared acceptance, operation start/completion, routing, arbitration, "
          "return, completion, and every-cycle queue occupancy")


if __name__ == "__main__":
    main()
