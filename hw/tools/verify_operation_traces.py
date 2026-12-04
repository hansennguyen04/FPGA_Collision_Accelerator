#!/usr/bin/env python3

from collections import Counter

from robogpu_source_sequences import load_source_sequences
import verify_robocore_schedule
import verify_tta_program


NAMES = {
    1: "VEC_SUB", 6: "VEC_CMP", 8: "CROSS", 9: "DOT", 13: "XFORM",
    14: "RETURN", 15: "CLUSTER_A", 16: "CLUSTER_B", 17: "CLUSTER_C",
}


def main():
    source_tta, source_robo, source_early = load_source_sequences()
    tta_trace = list(source_tta)
    expected_counts = {1: 10, 6: 15, 8: 9, 9: 9, 13: 1}
    if dict(Counter(tta_trace)) != expected_counts:
        raise RuntimeError(f"invalid TTA operation counts: {Counter(tta_trace)}")

    obbs, aabbs, golden = verify_robocore_schedule.parse_vectors()
    robocore_traces = []
    for pair, (obb, aabb, expected) in enumerate(zip(obbs, aabbs, golden)):
        actual, early, box_tests, edge_tests = verify_robocore_schedule.robocore(
            obb, aabb)
        if actual != expected:
            raise RuntimeError(f"pair {pair}: result mismatch")
        return_axis = box_tests + edge_tests
        trace = (list(source_early[return_axis]) if early else
                 list(source_robo))
        skipped = ((15 - box_tests) if box_tests < 6 else
                   (9 - edge_tests) if early else 0)
        expected_total = 17 if early else 16
        if len(trace) + skipped != expected_total:
            raise RuntimeError(f"pair {pair}: trace/skipped accounting mismatch")
        robocore_traces.append(trace)

    transitions = sum(a != b for a, b in zip(tta_trace, tta_trace[1:]))
    tta_preview = " -> ".join(NAMES[value] for value in tta_trace[:8])
    longest_robo = max(robocore_traces, key=len)
    robo_preview = " -> ".join(NAMES[value] for value in longest_robo)
    print("Operation trace verification PASS")
    print(f"  TTA+: {len(tta_trace)} dispatches, {transitions} transitions, "
          f"trace starts {tta_preview} -> ...")
    print(f"  RoboCore full path: {robo_preview}")
    print(f"  RoboCore: all {len(robocore_traces)} pair traces and skipped-stage "
          "counts agree with the source-derived model")


if __name__ == "__main__":
    main()
