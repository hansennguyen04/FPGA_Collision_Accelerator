#!/usr/bin/env python3
"""Compare physical-pipeline dispatches with the source-equivalent RTL trace."""

from collections import defaultdict
from pathlib import Path

import robogpu_timing_model
from verify_cycle_equivalence import first_difference, load_actual


REFERENCE_PATHS = {
    "TTA+": Path("/tmp/robogpu_rtl_tta.csv"),
    "RoboCore": Path("/tmp/robogpu_rtl_robocore.csv"),
}
SPATIAL_PATHS = {
    "TTA+": Path("/tmp/robogpu_spatial_tta_ops.csv"),
    "RoboCore": Path("/tmp/robogpu_spatial_robocore_ops.csv"),
}


def read_reference(path: Path):
    if not path.exists():
        raise RuntimeError(f"missing reference trace {path}")
    starts = []
    for line_number, line in enumerate(path.read_text(encoding="ascii").splitlines(), 1):
        fields = [int(value) for value in line.split(",")]
        if len(fields) != 9:
            raise RuntimeError(f"{path}:{line_number}: expected 9 fields")
        cycle, unit, event, context, operation = fields[:5]
        if event == 1:
            starts.append((cycle, unit, context, operation))
    return starts


def read_spatial(path: Path):
    if not path.exists():
        raise RuntimeError(f"missing spatial trace {path}")
    starts = []
    for line_number, line in enumerate(path.read_text(encoding="ascii").splitlines(), 1):
        fields = tuple(int(value) for value in line.split(","))
        if len(fields) != 4:
            raise RuntimeError(f"{path}:{line_number}: expected 4 fields")
        starts.append(fields)
    return starts


def context_sequences(events):
    sequences = defaultdict(list)
    for cycle, unit, context, operation in sorted(events):
        sequences[context].append((cycle, unit, operation))
    return dict(sequences)


def verify(name: str) -> int:
    architecture = "tta" if name == "TTA+" else "robocore"
    expected_events, expected_snapshots = robogpu_timing_model.run(
        architecture, count=128)
    actual_events, actual_snapshots = load_actual(REFERENCE_PATHS[name])
    difference = first_difference(expected_events, actual_events)
    if difference:
        raise RuntimeError(f"{name} 128-context oracle event mismatch: {difference}")
    difference = first_difference(expected_snapshots, actual_snapshots)
    if difference:
        raise RuntimeError(
            f"{name} 128-context oracle occupancy mismatch: {difference}")

    reference = read_reference(REFERENCE_PATHS[name])
    spatial = read_spatial(SPATIAL_PATHS[name])

    difference = first_difference(sorted(reference), sorted(spatial))
    if difference:
        raise RuntimeError(f"{name} dispatch mismatch: {difference}")

    reference_sequences = context_sequences(reference)
    spatial_sequences = context_sequences(spatial)
    if reference_sequences != spatial_sequences:
        raise RuntimeError(f"{name} per-context operation sequence mismatch")
    return len(spatial)


def main():
    tta_dispatches = verify("TTA+")
    robo_dispatches = verify("RoboCore")
    print("RoboGPU spatial operation trace verification PASS")
    print(f"  TTA+: {tta_dispatches} cycle/FU/context/operation dispatches")
    print(f"  RoboCore: {robo_dispatches} cycle/FU/context/operation dispatches")
    print("  Full oracle event/occupancy traces match the independent source model")
    print("  Every physical-pipeline dispatch matches that verified oracle")


if __name__ == "__main__":
    main()
