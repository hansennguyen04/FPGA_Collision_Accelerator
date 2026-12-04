#!/usr/bin/env python3
"""Cycle reference for RoboGPU's rt_func_unit scheduling contract.

This intentionally models rt_func_units.cc, not floating-point computation.
RoboGPU also separates its functional collision result from this timing model.
"""

from __future__ import annotations

import argparse
import json
import re
from collections import deque
from dataclasses import dataclass
from pathlib import Path


ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / "collision_detection" / "gpgpusim.config"

OP_COUNT = 18
RETURN = 14
CLUSTER_A = 15
CLUSTER_B = 16
CLUSTER_C = 17


def _csv_option(text: str, name: str) -> list[int]:
    match = re.search(rf"^-{re.escape(name)}\s+([0-9,]+)$", text, re.MULTILINE)
    if not match:
        raise RuntimeError(f"missing -{name} in {CONFIG}")
    return [int(value) for value in match.group(1).split(",")]


def _scalar_option(text: str, name: str) -> int:
    match = re.search(rf"^-{re.escape(name)}\s+(\d+)$", text, re.MULTILINE)
    if not match:
        raise RuntimeError(f"missing -{name} in {CONFIG}")
    return int(match.group(1))


@dataclass(frozen=True)
class Config:
    latencies: tuple[int, ...]
    units: tuple[int, ...]
    initiation: tuple[int, ...]
    interconnect_initiation: int
    interconnect_latency: int
    function_units: int
    function_bandwidth: int


def load_config() -> Config:
    text = CONFIG.read_text(encoding="ascii")
    interconnect = _csv_option(text, "gpgpu_rt_interconnect")
    config = Config(
        tuple(_csv_option(text, "gpgpu_rt_intersection_latency")),
        tuple(_csv_option(text, "gpgpu_rt_n_func_units")),
        tuple(_csv_option(text, "gpgpu_rt_init_cycles")),
        interconnect[0], interconnect[1],
        _scalar_option(text, "gpgpu_rt_func_units"),
        _scalar_option(text, "gpgpu_rt_func_bw"),
    )
    if not all(len(values) == OP_COUNT for values in
               (config.latencies, config.units, config.initiation)):
        raise RuntimeError("RoboGPU operation configuration must contain 18 entries")
    return config


def tta_sequence() -> tuple[int, ...]:
    # Source-derived and checked independently by verify_robogpu_source_contract.py.
    from verify_tta_program import EXPECTED_OPERATIONS
    return tuple(EXPECTED_OPERATIONS)


def robocore_sequence(return_axis: int) -> tuple[int, ...]:
    if not 1 <= return_axis <= 15:
        raise ValueError("return_axis must be in [1, 15]")
    sequence = [CLUSTER_C]
    sequence += [CLUSTER_A] * min(return_axis, 6)
    sequence += [CLUSTER_B] * max(0, return_axis - 6)
    if return_axis < 15:
        sequence.append(RETURN)
    return tuple(sequence)


@dataclass
class Context:
    uid: int
    sequence: tuple[int, ...]
    pc: int = 0
    predicate: bool = True


class OperationUnit:
    def __init__(self, latency: int, initiation: int, units: int):
        self.latency = latency
        self.initiation = initiation
        self.inputs: deque[int] = deque()
        self.outputs: deque[int] = deque()
        self.execution: list[list[int]] = []
        self.wait = [0] * units

    def cycle(self, contexts: dict[int, Context], start_event) -> None:
        for lane in range(len(self.wait)):
            if self.wait[lane]:
                self.wait[lane] -= 1
            elif self.inputs:
                uid = self.inputs.popleft()
                latency = self.latency if contexts[uid].predicate else 1
                self.execution.append([uid, latency])
                self.wait[lane] = self.initiation - 1
                start_event(uid)
        remaining = []
        for uid, cycles in self.execution:
            if cycles:
                remaining.append([uid, cycles - 1])
            else:
                self.outputs.append(uid)
        self.execution = remaining

    def occupancy(self) -> int:
        return len(self.inputs) + len(self.execution) + len(self.outputs)


class FunctionUnit:
    def __init__(self, unit_id: int, config: Config, contexts, events, func_type):
        self.unit_id = unit_id
        self.config = config
        self.contexts = contexts
        self.events = events
        self.func_type = func_type
        self.last_op = 0
        self.active = 0
        self.ops = [OperationUnit(config.latencies[op], config.initiation[op],
                                  config.units[op]) for op in range(OP_COUNT)]
        self.interconnect = OperationUnit(config.interconnect_latency,
                                          config.interconnect_initiation,
                                          OP_COUNT)

    def event(self, cycle: int, kind: str, uid: int, op: int = -1) -> None:
        self.events.append((cycle, self.unit_id, kind, uid, op))

    def cycle(self, cycle: int, awaiting: deque[int]) -> None:
        for _ in range(self.config.function_bandwidth):
            if awaiting:
                uid = awaiting.popleft()
                op = self.contexts[uid].sequence[0]
                self.ops[op].inputs.append(uid)
                self.active += 1
                self.event(cycle, "ACCEPT", uid, op)

        for offset in range(OP_COUNT):
            op = (self.last_op + offset) % OP_COUNT
            unit = self.ops[op]
            unit.cycle(self.contexts,
                       lambda uid, op=op: self.event(cycle, "START", uid, op))
            for _ in range(self.config.units[op]):
                if not unit.outputs:
                    break
                uid = unit.outputs.popleft()
                self.event(cycle, "COMPLETE", uid, op)
                context = self.contexts[uid]
                context.pc += 1
                if context.pc == len(context.sequence):
                    self.active -= 1
                    self.event(cycle, "DONE", uid, op)
                    continue
                next_op = context.sequence[context.pc]
                if next_op == RETURN:
                    context.predicate = False
                if next_op == op or self.func_type == 0:
                    self.ops[next_op].inputs.append(uid)
                else:
                    self.interconnect.inputs.append(uid)
                    self.event(cycle, "IC_ENTER", uid, next_op)
        self.last_op = (self.last_op + 1) % OP_COUNT

        arbitration = list(self.config.units)
        retry = deque()
        while self.interconnect.outputs:
            uid = self.interconnect.outputs.popleft()
            next_op = self.contexts[uid].sequence[self.contexts[uid].pc]
            if arbitration[next_op] == 0:
                retry.append(uid)
                self.event(cycle, "ARB_FAIL", uid, next_op)
            else:
                arbitration[next_op] -= 1
                self.ops[next_op].inputs.append(uid)
                self.event(cycle, "IC_EXIT", uid, next_op)
        self.interconnect.outputs = retry
        self.interconnect.cycle(
            self.contexts, lambda uid: self.event(
                cycle, "IC_START", uid,
                self.contexts[uid].sequence[self.contexts[uid].pc]))

    def occupancy(self) -> tuple[int, int, int]:
        op_input = sum(len(unit.inputs) for unit in self.ops)
        op_execution = sum(len(unit.execution) for unit in self.ops)
        interconnect = self.interconnect.occupancy()
        return op_input, op_execution, interconnect


def _run_contexts(contexts: dict[int, Context], func_type: int,
                  max_cycles: int, arrival_bandwidth: int):
    config = load_config()
    ingress = deque(contexts)
    awaiting: deque[int] = deque()
    events = []
    units = [FunctionUnit(index, config, contexts, events, func_type)
             for index in range(config.function_units)]
    last_unit = 0
    snapshots = []
    for cycle in range(max_cycles):
        for _ in range(arrival_bandwidth):
            if ingress:
                awaiting.append(ingress.popleft())
        for offset in range(config.function_units):
            unit = units[(last_unit + offset) % config.function_units]
            unit.cycle(cycle, awaiting)
        last_unit = (last_unit + 1) % config.function_units
        occupancy = tuple(sum(values) for values in zip(
            *(unit.occupancy() for unit in units)))
        snapshots.append((cycle,) + occupancy + (len(awaiting),))
        if not ingress and not awaiting and not any(unit.active for unit in units):
            return events, snapshots
    raise RuntimeError(f"timing model did not finish in {max_cycles} cycles")


def run(architecture: str, count: int = 32, max_cycles: int = 20000,
        arrival_bandwidth: int = 8):
    contexts: dict[int, Context] = {}
    for uid in range(count):
        sequence = (tta_sequence() if architecture == "tta" else
                    robocore_sequence((uid % 15) + 1))
        contexts[uid] = Context(uid, sequence)
    return _run_contexts(contexts, 1 if architecture == "tta" else 0,
                         max_cycles, arrival_bandwidth)


def run_contention(count: int = 32, max_cycles: int = 20000,
                   arrival_bandwidth: int = 8):
    contexts = {uid: Context(uid, (8 if uid % 2 else 9, 6))
                for uid in range(count)}
    return _run_contexts(contexts, 1, max_cycles, arrival_bandwidth)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--arch", choices=("tta", "robocore"), required=True)
    parser.add_argument("--contexts", type=int, default=32)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    events, snapshots = run(args.arch, args.contexts)
    result = {
        "architecture": args.arch,
        "contexts": args.contexts,
        "cycles": snapshots[-1][0] + 1,
        "events": [dict(cycle=e[0], unit=e[1], event=e[2], context=e[3], op=e[4])
                   for e in events],
        "snapshots": [dict(cycle=s[0], op_input=s[1], op_execution=s[2],
                           interconnect=s[3], awaiting=s[4]) for s in snapshots],
    }
    encoded = json.dumps(result, indent=2) + "\n"
    if args.output:
        args.output.write_text(encoded, encoding="ascii")
    else:
        print(encoded, end="")


if __name__ == "__main__":
    main()
