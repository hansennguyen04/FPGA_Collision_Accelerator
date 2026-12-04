#include "collision_pair_test.h"

#include <string.h>

#include "collision_data.h"
#include "collision_ref.h"

namespace {

const uint32_t kEdgeReturnObbs[2][15] = {
    {0x3f57e9c9, 0xbee040d5, 0xbe9f4ff1, 0x3dc6d2aa, 0xbee407d7,
     0x3f63db69, 0xbf0746dd, 0xbf47e909, 0xbeaa8d7e, 0x00000000,
     0x00000000, 0x00000000, 0x3ff679d1, 0x3e8caebb, 0x3efdab7b},
    {0xbe831224, 0xbe96e17a, 0x3f6bb0af, 0xbf1b2e58, 0xbf3164fe,
     0xbec7dc42, 0x3f40c4e9, 0xbf28739c, 0xbaa29535, 0x00000000,
     0x00000000, 0x00000000, 0x3f237c7c, 0x3ee79cec, 0x3feef0cd},
};

const uint32_t kEdgeReturnAabbs[2][6] = {
    {0xbfd00a8f, 0x3e70772f, 0xc003b828, 0x3ffc2690, 0x3fd9570b,
     0x3ef0e41f},
    {0xbf2e2fe3, 0xc022bfd0, 0x3f9db1b7, 0x3f675e27, 0x3fc65af0,
     0x3f2cc41a},
};

bool CopyDatasetAabb(uint32_t pair_index, PackedNode* node) {
  uint32_t node_index = (pair_index * 23u) % kCubbyNodeCount;
  for (uint32_t checked = 0; checked < kCubbyNodeCount; ++checked) {
    const PackedNode& source = g_cubby_tree[node_index];
    for (uint32_t child_offset = 0; child_offset < 8; ++child_offset) {
      const uint32_t child = (pair_index + child_offset) & 7u;
      const uint32_t status = (source.child_status >> (child * 2)) & 3u;
      if (status != kCollisionChildEmpty) {
        memcpy(node->aabb[0], source.aabb[child], sizeof(node->aabb[0]));
        return true;
      }
    }
    node_index = (node_index + 1u) % kCubbyNodeCount;
  }
  return false;
}

}  // namespace

bool collision_prepare_phase_f_pair(uint32_t pair_index, PackedObb* obb,
                                    PackedNode* node) {
  if (obb == NULL || node == NULL || pair_index >= kCollisionPhaseFPairCount) {
    return false;
  }

  memset(node, 0, sizeof(*node));
  node->child_status = kCollisionChildOccupiedLeaf;

  if (pair_index >= 64) {
    const uint32_t edge_case = pair_index - 64;
    memcpy(obb->value, kEdgeReturnObbs[edge_case], sizeof(obb->value));
    memcpy(node->aabb[0], kEdgeReturnAabbs[edge_case],
           sizeof(node->aabb[0]));
    return collision_query_packed_ref(*obb, node, 1);
  }

  *obb = g_cubby_obbs[pair_index % kCubbyObbCount];

  if (pair_index < 48) {
    if (!CopyDatasetAabb(pair_index, node)) {
      return false;
    }
  } else {
    // Eight centered boxes guarantee overlap and eight distant boxes
    // guarantee box-normal separation. Pairs 64 and 65 exercise edge return.
    const bool should_overlap = pair_index < 56;
    const uint32_t center = should_overlap ? 0u : 0x60ad78ecu;  // 1.0e20f
    for (uint32_t axis = 0; axis < 3; ++axis) {
      node->aabb[0][axis] =
          should_overlap ? obb->value[9 + axis] : center;
      node->aabb[0][axis + 3] = 0x3f000000u;  // 0.5f
    }
  }

  return collision_query_packed_ref(*obb, node, 1);
}
