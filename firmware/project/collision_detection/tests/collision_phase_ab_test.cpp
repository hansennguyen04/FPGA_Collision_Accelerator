// Host-only validation against the released RoboGPU headers and Cubby tree.
#include <assert.h>
#include <stdint.h>

#include <cmath>
#include <cstring>
#include <cstdio>
#include <queue>
#include <type_traits>
#include <vector>

#include "collision_accel.h"
#include "collision_data.h"
#include "collision_pair_test.h"
#include "collision_ref.h"
#include "cuda_helpers.h"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wsign-compare"
#include "csv_reader.h"
#pragma GCC diagnostic pop
#include "octrees/mpinet_cubby_octree.h"

namespace {

const uint32_t kCubbyNodeCount = 1557;

#ifndef ROBOGPU_CUBBY_CSV
#error "ROBOGPU_CUBBY_CSV must name the source Cubby CSV"
#endif

uint32_t FloatBits(float value) {
  uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  return bits;
}

ObbF32 CubbyObbZero() {
  const ObbF32 obb = {
      {{0.9813f, -0.1926f, 0.0f},
       {0.1926f, 0.9813f, -0.0f},
       {-0.0f, 0.0f, 1.0f}},
      {-0.0408f, -0.0079f, 0.0700f},
      {0.2577f, 0.2263f, 0.1400f},
  };
  return obb;
}

ObbF32 CubbyObbEight() {
  const ObbF32 obb = {
      {{-0.3010f, -0.9252f, -0.2312f},
       {-0.9536f, 0.2921f, 0.0726f},
       {0.0004f, 0.2424f, -0.9702f}},
      {0.5983f, 0.2779f, 0.6848f},
      {0.0831f, 0.2046f, 0.1050f},
  };
  return obb;
}

geometry::OBB<float> ToRoboGpuObb(const ObbF32& input) {
  geometry::OBB<float> output = {};
  for (uint32_t row = 0; row < 3; ++row) {
    for (uint32_t column = 0; column < 3; ++column) {
      output.u[row][column] = input.u[row][column];
    }
    output.c[row] = input.c[row];
    output.e[row] = input.e[row];
  }
  return output;
}

geometry::AABB<float> ToRoboGpuAabb(const AabbF32& input) {
  geometry::AABB<float> output = {};
  for (uint32_t axis = 0; axis < 3; ++axis) {
    output.c[axis] = input.c[axis];
    output.e[axis] = input.e[axis];
  }
  return output;
}

AabbF32 ToReferenceAabb(const geometry::AABB<double>& input) {
  AabbF32 output = {};
  for (uint32_t axis = 0; axis < 3; ++axis) {
    output.c[axis] = static_cast<float>(input.c[axis]);
    output.e[axis] = static_cast<float>(input.e[axis]);
  }
  return output;
}

ObbF32 ToReferenceObb(const geometry::OBB<double>& input) {
  ObbF32 output = {};
  for (uint32_t row = 0; row < 3; ++row) {
    for (uint32_t column = 0; column < 3; ++column) {
      output.u[row][column] = static_cast<float>(input.u[row][column]);
    }
    output.c[row] = static_cast<float>(input.c[row]);
    output.e[row] = static_cast<float>(input.e[row]);
  }
  return output;
}

std::vector<CollisionNodeF32> MakeReferenceTree() {
  std::vector<CollisionNodeF32> tree(kCubbyNodeCount);
  for (uint32_t node_index = 0; node_index < kCubbyNodeCount; ++node_index) {
    const entry<double>& source = mpinet_cubby_octree[0][node_index];
    CollisionNodeF32& destination = tree[node_index];
    destination.child_address = static_cast<uint32_t>(source.child_address);
    destination.level = static_cast<uint32_t>(source.level);
    for (uint32_t child = 0; child < 8; ++child) {
      destination.child_status[child] =
          static_cast<uint32_t>(source.child_status[child]);
      destination.children_box[child] =
          ToReferenceAabb(source.children_box[child]);
    }
  }
  return tree;
}

bool RoboGpuOverlap(const geometry::OBB<float>& obb,
                    const geometry::AABB<float>& aabb) {
  const float delta[3] = {
      aabb.c[0] - obb.c[0],
      aabb.c[1] - obb.c[1],
      aabb.c[2] - obb.c[2],
  };
  const float translation[3] = {
      DOT(, obb.u, [0], delta, ),
      DOT(, obb.u, [1], delta, ),
      DOT(, obb.u, [2], delta, ),
  };
  float rotation[3][3];
  for (uint32_t row = 0; row < 3; ++row) {
    for (uint32_t column = 0; column < 3; ++column) {
      rotation[row][column] = obb.u[column][row];
    }
  }

  // RoboGPU's wrapper uses a double literal that prevents a strict host
  // compiler from instantiating it for float. Call its original SACT routine
  // directly with the intended FP32 epsilon.
  return cudaObbDisjoint<float>(rotation, translation, obb.e, aabb.e,
                                1.0e-6f) == 0;
}

bool RoboGpuOverlap(const ObbF32& obb, const AabbF32& aabb) {
  return RoboGpuOverlap(ToRoboGpuObb(obb), ToRoboGpuAabb(aabb));
}

bool RoboGpuTraversal(const ObbF32& obb, uint32_t* nodes_visited,
                      uint32_t* boxes_tested) {
  const geometry::OBB<float> original_obb = ToRoboGpuObb(obb);
  std::queue<uint32_t> queue;
  queue.push(0);
  *nodes_visited = 0;
  *boxes_tested = 0;

  while (!queue.empty()) {
    const uint32_t node_index = queue.front();
    queue.pop();
    ++*nodes_visited;
    assert(node_index < kCubbyNodeCount);

    const entry<double>& node = mpinet_cubby_octree[0][node_index];
    uint32_t offset = 0;
    for (uint32_t child = 0; child < 8; ++child) {
      const int status = node.child_status[child];
      if (status == 0) {
        continue;
      }

      const AabbF32 reference_aabb = ToReferenceAabb(node.children_box[child]);
      const geometry::AABB<float> original_aabb = ToRoboGpuAabb(reference_aabb);
      ++*boxes_tested;
      if (status == 1) {
        if (RoboGpuOverlap(original_obb, original_aabb)) {
          queue.push(static_cast<uint32_t>(node.child_address) + offset);
        }
        ++offset;
      } else {
        assert(status == 2);
        if (RoboGpuOverlap(original_obb, original_aabb)) {
          return true;
        }
      }
    }
  }
  return false;
}

void RunPhaseAMathTest(const std::vector<CollisionNodeF32>& tree) {
  const ObbF32 obb = CubbyObbZero();
  uint32_t comparisons = 0;
  for (uint32_t node = 0; node < kCubbyNodeCount; ++node) {
    for (uint32_t child = 0; child < 8; ++child) {
      if (tree[node].child_status[child] == kCollisionChildEmpty) {
        continue;
      }
      const AabbF32& aabb = tree[node].children_box[child];
      assert(obb_aabb_overlap(obb, aabb) == RoboGpuOverlap(obb, aabb));
      ++comparisons;
    }
  }

  const AabbF32 overlapping = {{0.0f, 0.0f, 0.0f}, {0.5f, 0.5f, 0.5f}};
  const AabbF32 separated = {{10.0f, 0.0f, 0.0f}, {0.5f, 0.5f, 0.5f}};
  const ObbF32 identity = {
      {{1.0f, 0.0f, 0.0f},
       {0.0f, 1.0f, 0.0f},
       {0.0f, 0.0f, 1.0f}},
      {0.0f, 0.0f, 0.0f},
      {1.0f, 1.0f, 1.0f},
  };
  assert(obb_aabb_overlap(identity, overlapping));
  assert(!obb_aabb_overlap(identity, separated));

  std::printf("Phase A PASS: %u Cubby OBB/AABB SACT comparisons match "
              "RoboGPU\n",
              comparisons);
}

void RunChildOffsetTest() {
  const ObbF32 obb = {
      {{1.0f, 0.0f, 0.0f},
       {0.0f, 1.0f, 0.0f},
       {0.0f, 0.0f, 1.0f}},
      {0.0f, 0.0f, 0.0f},
      {0.5f, 0.5f, 0.5f},
  };
  const AabbF32 far_box = {{10.0f, 0.0f, 0.0f}, {0.5f, 0.5f, 0.5f}};
  const AabbF32 near_box = {{0.0f, 0.0f, 0.0f}, {0.5f, 0.5f, 0.5f}};
  CollisionNodeF32 tree[3] = {};

  tree[0].child_address = 1;
  tree[0].child_status[0] = kCollisionChildInternal;
  tree[0].children_box[0] = far_box;
  tree[0].child_status[2] = kCollisionChildInternal;
  tree[0].children_box[2] = near_box;
  tree[2].child_status[0] = kCollisionChildOccupiedLeaf;
  tree[2].children_box[0] = near_box;

  // Child 0 misses, but still consumes offset 0. Child 2 must therefore map
  // to child_address + 1 (node 2), where the occupied leaf is stored.
  assert(collision_query_ref(obb, tree, 3));
}

void RunPhaseBTraversalTest(const std::vector<CollisionNodeF32>& tree) {
  const ObbF32 obb = CubbyObbEight();
  uint32_t nodes_visited = 0;
  uint32_t boxes_tested = 0;
  const bool expected = RoboGpuTraversal(obb, &nodes_visited, &boxes_tested);
  const bool actual = collision_query_ref(obb, tree.data(), tree.size());
  assert(actual == expected);

  uint32_t result = 0;
  collision_run_ref(&obb, 1, tree.data(), tree.size(), &result);
  assert(result == (expected ? 1u : 0u));

  std::printf("Phase B PASS: Cubby OBB 8 result=%u, nodes=%u, AABBs=%u, "
              "tree_nodes=%u\n",
              result, nodes_visited, boxes_tested, kCubbyNodeCount);
}

uint32_t CountCollisions(const uint32_t* results, uint32_t count) {
  uint32_t collisions = 0;
  for (uint32_t i = 0; i < count; ++i) {
    collisions += results[i] != 0 ? 1u : 0u;
  }
  return collisions;
}

void ValidatePackedTree() {
  assert(::kCubbyNodeCount == kCubbyNodeCount);
  for (uint32_t node_index = 0; node_index < kCubbyNodeCount; ++node_index) {
    const entry<double>& source = mpinet_cubby_octree[0][node_index];
    const PackedNode& packed = g_cubby_tree[node_index];
    assert(packed.child_address == static_cast<uint32_t>(source.child_address));
    assert(packed.level == static_cast<uint32_t>(source.level));
    assert(packed.reserved == 0);
    uint32_t expected_status = 0;
    for (uint32_t child = 0; child < 8; ++child) {
      expected_status |= static_cast<uint32_t>(source.child_status[child])
                         << (2 * child);
      for (uint32_t axis = 0; axis < 3; ++axis) {
        assert(packed.aabb[child][axis] ==
               FloatBits(static_cast<float>(source.children_box[child].c[axis])));
        assert(packed.aabb[child][axis + 3] ==
               FloatBits(static_cast<float>(source.children_box[child].e[axis])));
      }
    }
    assert(packed.child_status == expected_status);
  }
}

std::vector<ObbF32> ValidatePackedObbs() {
  const std::vector<geometry::OBB<double> > source_obbs =
      load_obbs(ROBOGPU_CUBBY_CSV);
  assert(source_obbs.size() >= kCubbyObbCount);
  std::vector<ObbF32> unpacked_obbs(kCubbyObbCount);
  for (uint32_t i = 0; i < kCubbyObbCount; ++i) {
    unpacked_obbs[i] = ToReferenceObb(source_obbs[i]);
    const ObbF32 decoded = collision_unpack_obb(g_cubby_obbs[i]);
    uint32_t word = 0;
    for (uint32_t row = 0; row < 3; ++row) {
      for (uint32_t column = 0; column < 3; ++column) {
        const uint32_t expected = FloatBits(unpacked_obbs[i].u[row][column]);
        assert(g_cubby_obbs[i].value[word] == expected);
        assert(FloatBits(decoded.u[row][column]) == expected);
        ++word;
      }
    }
    for (uint32_t axis = 0; axis < 3; ++axis) {
      assert(g_cubby_obbs[i].value[9 + axis] ==
             FloatBits(unpacked_obbs[i].c[axis]));
      assert(g_cubby_obbs[i].value[12 + axis] ==
             FloatBits(unpacked_obbs[i].e[axis]));
    }
    assert(g_cubby_obbs[i].value[15] == 0);
  }
  return unpacked_obbs;
}

void RunPhaseCPackedDataTest(const std::vector<CollisionNodeF32>& tree,
                             const std::vector<ObbF32>& obbs,
                             uint32_t* packed_results) {
  uint32_t unpacked_results[kCubbyObbCount] = {};
  collision_run_ref(obbs.data(), kCubbyObbCount, tree.data(), tree.size(),
                    unpacked_results);
  collision_run_packed_ref(g_cubby_obbs, kCubbyObbCount, g_cubby_tree,
                           kCubbyNodeCount, packed_results);
  for (uint32_t i = 0; i < kCubbyObbCount; ++i) {
    assert(unpacked_results[i] == packed_results[i]);
  }
  std::printf("Phase C PASS: 256 packed Cubby queries match unpacked reference "
              "(%u collisions)\n",
              CountCollisions(packed_results, kCubbyObbCount));
}

void RunPhaseDSoftwareCfuTest(const uint32_t* reference_results) {
  for (uint32_t i = 0; i < kCubbyObbCount; ++i) {
    g_collision_results[i] = 0xffffffffu;
  }
  const uint32_t reported_collisions =
      collision_run_accel(g_cubby_tree, kCubbyNodeCount, g_cubby_obbs,
                          kCubbyObbCount, g_collision_results);
  for (uint32_t i = 0; i < kCubbyObbCount; ++i) {
    assert(g_collision_results[i] == reference_results[i]);
  }
  const uint32_t status = collision_accel_status();
  assert((status & ACCEL_STATUS_DONE) != 0);
  assert((status & ACCEL_STATUS_ERROR) == 0);
  assert(collision_accel_arch_id() == ACCEL_ARCH_SOFTWARE);
  assert(reported_collisions ==
         CountCollisions(reference_results, kCubbyObbCount));
  std::printf("Phase D PASS: software CFU matches direct reference "
              "(%u collisions, status=0x%08x)\n",
              reported_collisions, status);
}

void RunPhaseEFPairAbiTest() {
  alignas(256) PackedNode node = {};
  alignas(64) PackedObb obb = {};
  alignas(64) uint32_t result = 0;
  uint32_t overlap_count = 0;

  for (uint32_t pair = 0; pair < kCollisionPhaseFPairCount; ++pair) {
    const bool expected = collision_prepare_phase_f_pair(pair, &obb, &node);
    result = 0xffffffffu;
    const uint32_t reported = collision_run_accel(&node, 1, &obb, 1, &result);
    const uint32_t status = collision_accel_status();
    assert(result == (expected ? 1u : 0u));
    assert(reported == result);
    assert((status & ACCEL_STATUS_DONE) != 0);
    assert((status & ACCEL_STATUS_ERROR) == 0);
    overlap_count += result;
  }

  assert(overlap_count == 9);
  std::printf("Phase E/F PASS: common ABI checks %u one-pair SACT vectors "
              "(%u overlaps)\n",
              kCollisionPhaseFPairCount, overlap_count);
}

}  // namespace

int main() {
  const std::vector<CollisionNodeF32> tree = MakeReferenceTree();
  RunPhaseAMathTest(tree);
  RunChildOffsetTest();
  RunPhaseBTraversalTest(tree);
  ValidatePackedTree();
  const std::vector<ObbF32> obbs = ValidatePackedObbs();
  uint32_t packed_results[kCubbyObbCount] = {};
  RunPhaseCPackedDataTest(tree, obbs, packed_results);
  RunPhaseDSoftwareCfuTest(packed_results);
  RunPhaseEFPairAbiTest();
  return 0;
}
