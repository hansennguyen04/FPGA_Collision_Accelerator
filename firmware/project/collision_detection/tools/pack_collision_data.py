#!/usr/bin/env python3

import argparse
import csv
import struct
from pathlib import Path


def float_bits(text):
    return struct.unpack("<I", struct.pack("<f", float(text)))[0]


def read_tree(path):
    lines = Path(path).read_text(encoding="ascii").splitlines()
    header = lines[0].split()
    if len(header) != 2 or header[0] != "CUBBY_TREE":
        raise ValueError("invalid Cubby export header")
    node_count = int(header[1])
    if len(lines) != node_count + 1:
        raise ValueError("Cubby export node count mismatch")

    nodes = []
    for expected_index, line in enumerate(lines[1:]):
        fields = line.split()
        if len(fields) != 60 or fields[0] != "NODE":
            raise ValueError("invalid node record")
        values = [int(value) for value in fields[1:]]
        node_index, child_address, level = values[:3]
        if node_index != expected_index:
            raise ValueError("non-sequential node index")
        statuses = values[3:11]
        if any(status not in (0, 1, 2) for status in statuses):
            raise ValueError("invalid child status")
        status_word = sum(status << (2 * child) for child, status in enumerate(statuses))
        aabbs = [values[11 + child * 6:17 + child * 6] for child in range(8)]
        nodes.append((child_address, status_word, level, aabbs))
    return nodes


def read_obbs(path, limit):
    orientation_columns = (5, 8, 11, 6, 9, 12, 7, 10, 13)
    center_columns = (2, 3, 4)
    extent_columns = (14, 15, 16)
    obbs = []
    with Path(path).open(newline="", encoding="ascii") as csv_file:
        rows = csv.reader(csv_file)
        next(rows)
        for row in rows:
            if len(row) != 17:
                raise ValueError("invalid Cubby OBB CSV row")
            words = [float_bits(row[column]) for column in orientation_columns]
            words.extend(float_bits(row[column]) for column in center_columns)
            words.extend(float_bits(row[column]) for column in extent_columns)
            words.append(0)
            obbs.append(words)
            if len(obbs) == limit:
                break
    if len(obbs) != limit:
        raise ValueError("not enough Cubby OBB rows")
    return obbs


def word(value):
    return f"0x{value:08x}u"


def write_header(path, node_count, obb_count):
    content = f"""#ifndef PLATFORM_SW_PROJECT_COLLISION_DETECTION_COLLISION_DATA_H_
#define PLATFORM_SW_PROJECT_COLLISION_DETECTION_COLLISION_DATA_H_

#include <stdint.h>

#include "collision_types.h"

static constexpr uint32_t kCubbyNodeCount = {node_count}u;
static constexpr uint32_t kCubbyObbCount = {obb_count}u;

extern const PackedNode g_cubby_tree[kCubbyNodeCount];
extern const PackedObb g_cubby_obbs[kCubbyObbCount];
extern uint32_t g_collision_results[kCubbyObbCount];

#endif  // PLATFORM_SW_PROJECT_COLLISION_DETECTION_COLLISION_DATA_H_
"""
    Path(path).write_text(content, encoding="ascii")


def write_source(path, nodes, obbs):
    with Path(path).open("w", encoding="ascii") as output:
        output.write('#include "collision_data.h"\n\n')
        output.write("const PackedNode g_cubby_tree[kCubbyNodeCount] = {\n")
        for child_address, status_word, level, aabbs in nodes:
            output.write("    {\n")
            output.write(f"        {child_address}u, {word(status_word)}, {level}u, 0u,\n")
            output.write("        {\n")
            for aabb in aabbs:
                output.write("            {" + ", ".join(word(value) for value in aabb) + "},\n")
            output.write("        },\n")
            output.write("        {0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u},\n")
            output.write("    },\n")
        output.write("};\n\n")

        output.write("const PackedObb g_cubby_obbs[kCubbyObbCount] = {\n")
        for obb in obbs:
            output.write("    {{" + ", ".join(word(value) for value in obb) + "}},\n")
        output.write("};\n\n")
        output.write("uint32_t g_collision_results[kCubbyObbCount] = {};\n")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--tree", required=True)
    parser.add_argument("--obbs", required=True)
    parser.add_argument("--header", required=True)
    parser.add_argument("--source", required=True)
    parser.add_argument("--limit", type=int, default=256)
    args = parser.parse_args()

    nodes = read_tree(args.tree)
    obbs = read_obbs(args.obbs, args.limit)
    write_header(args.header, len(nodes), len(obbs))
    write_source(args.source, nodes, obbs)


if __name__ == "__main__":
    main()
