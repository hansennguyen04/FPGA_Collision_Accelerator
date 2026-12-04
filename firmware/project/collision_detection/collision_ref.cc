#include "collision_ref.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

namespace {

const float kSactEpsilon = 1.0e-6f;
const uint32_t kTraversalQueueCapacity = 2048;

float Dot(const float lhs[3], const float rhs[3]) {
  // Preserve RoboGPU's z + y + x evaluation order.
  return lhs[2] * rhs[2] + lhs[1] * rhs[1] + lhs[0] * rhs[0];
}

float DotColumn(const float matrix[3][3], uint32_t column,
                const float vector[3]) {
  return matrix[2][column] * vector[2] +
         matrix[1][column] * vector[1] +
         matrix[0][column] * vector[0];
}

int ObbDisjoint(const float b_matrix[3][3], const float translation[3],
                const float obb_extent[3], const float aabb_extent[3]) {
  float absolute_matrix[3][3];
  for (uint32_t i = 0; i < 3; ++i) {
    for (uint32_t j = 0; j < 3; ++j) {
      absolute_matrix[i][j] = fabsf(b_matrix[i][j]) + kSactEpsilon;
    }
  }

  float value = fabsf(translation[0]);
  if (value > obb_extent[0] + Dot(absolute_matrix[0], aabb_extent)) {
    return 1;
  }

  value = fabsf(DotColumn(b_matrix, 0, translation));
  if (value > aabb_extent[0] +
                  DotColumn(absolute_matrix, 0, obb_extent)) {
    return 2;
  }

  value = fabsf(translation[1]);
  if (value > obb_extent[1] + Dot(absolute_matrix[1], aabb_extent)) {
    return 3;
  }

  value = fabsf(translation[2]);
  if (value > obb_extent[2] + Dot(absolute_matrix[2], aabb_extent)) {
    return 4;
  }

  value = fabsf(DotColumn(b_matrix, 1, translation));
  if (value > aabb_extent[1] +
                  DotColumn(absolute_matrix, 1, obb_extent)) {
    return 5;
  }

  value = fabsf(DotColumn(b_matrix, 2, translation));
  if (value > aabb_extent[2] +
                  DotColumn(absolute_matrix, 2, obb_extent)) {
    return 6;
  }

  value = fabsf(translation[2] * b_matrix[1][0] -
                translation[1] * b_matrix[2][0]);
  if (value > obb_extent[1] * absolute_matrix[2][0] +
                  obb_extent[2] * absolute_matrix[1][0] +
                  aabb_extent[1] * absolute_matrix[0][2] +
                  aabb_extent[2] * absolute_matrix[0][1]) {
    return 7;
  }

  value = fabsf(translation[2] * b_matrix[1][1] -
                translation[1] * b_matrix[2][1]);
  if (value > obb_extent[1] * absolute_matrix[2][1] +
                  obb_extent[2] * absolute_matrix[1][1] +
                  aabb_extent[0] * absolute_matrix[0][2] +
                  aabb_extent[2] * absolute_matrix[0][0]) {
    return 8;
  }

  value = fabsf(translation[2] * b_matrix[1][2] -
                translation[1] * b_matrix[2][2]);
  if (value > obb_extent[1] * absolute_matrix[2][2] +
                  obb_extent[2] * absolute_matrix[1][2] +
                  aabb_extent[0] * absolute_matrix[0][1] +
                  aabb_extent[1] * absolute_matrix[0][0]) {
    return 9;
  }

  value = fabsf(translation[0] * b_matrix[2][0] -
                translation[2] * b_matrix[0][0]);
  if (value > obb_extent[0] * absolute_matrix[2][0] +
                  obb_extent[2] * absolute_matrix[0][0] +
                  aabb_extent[1] * absolute_matrix[1][2] +
                  aabb_extent[2] * absolute_matrix[1][1]) {
    return 10;
  }

  value = fabsf(translation[0] * b_matrix[2][1] -
                translation[2] * b_matrix[0][1]);
  if (value > obb_extent[0] * absolute_matrix[2][1] +
                  obb_extent[2] * absolute_matrix[0][1] +
                  aabb_extent[0] * absolute_matrix[1][2] +
                  aabb_extent[2] * absolute_matrix[1][0]) {
    return 11;
  }

  value = fabsf(translation[0] * b_matrix[2][2] -
                translation[2] * b_matrix[0][2]);
  if (value > obb_extent[0] * absolute_matrix[2][2] +
                  obb_extent[2] * absolute_matrix[0][2] +
                  aabb_extent[0] * absolute_matrix[1][1] +
                  aabb_extent[1] * absolute_matrix[1][0]) {
    return 12;
  }

  value = fabsf(translation[1] * b_matrix[0][0] -
                translation[0] * b_matrix[1][0]);
  if (value > obb_extent[0] * absolute_matrix[1][0] +
                  obb_extent[1] * absolute_matrix[0][0] +
                  aabb_extent[1] * absolute_matrix[2][2] +
                  aabb_extent[2] * absolute_matrix[2][1]) {
    return 13;
  }

  value = fabsf(translation[1] * b_matrix[0][1] -
                translation[0] * b_matrix[1][1]);
  if (value > obb_extent[0] * absolute_matrix[1][1] +
                  obb_extent[1] * absolute_matrix[0][1] +
                  aabb_extent[0] * absolute_matrix[2][2] +
                  aabb_extent[2] * absolute_matrix[2][0]) {
    return 14;
  }

  value = fabsf(translation[1] * b_matrix[0][2] -
                translation[0] * b_matrix[1][2]);
  if (value > obb_extent[0] * absolute_matrix[1][2] +
                  obb_extent[1] * absolute_matrix[0][2] +
                  aabb_extent[0] * absolute_matrix[2][1] +
                  aabb_extent[1] * absolute_matrix[2][0]) {
    return 15;
  }

  return 0;
}

struct NodeQueue {
  uint32_t data[kTraversalQueueCapacity];
  uint32_t head;
  uint32_t tail;
  uint32_t size;
};

bool QueuePush(NodeQueue* queue, uint32_t value) {
  if (queue->size == kTraversalQueueCapacity) {
    return false;
  }
  queue->data[queue->tail] = value;
  queue->tail = (queue->tail + 1) % kTraversalQueueCapacity;
  ++queue->size;
  return true;
}

uint32_t QueuePop(NodeQueue* queue) {
  const uint32_t value = queue->data[queue->head];
  queue->head = (queue->head + 1) % kTraversalQueueCapacity;
  --queue->size;
  return value;
}

float FloatFromBits(uint32_t bits) {
  float value = 0.0f;
  memcpy(&value, &bits, sizeof(value));
  return value;
}

AabbF32 UnpackAabb(const PackedNode& node, uint32_t child) {
  AabbF32 aabb = {};
  for (uint32_t axis = 0; axis < 3; ++axis) {
    aabb.c[axis] = FloatFromBits(node.aabb[child][axis]);
    aabb.e[axis] = FloatFromBits(node.aabb[child][axis + 3]);
  }
  return aabb;
}

}  // namespace

bool obb_aabb_overlap(const ObbF32& obb, const AabbF32& aabb) {
  const float delta[3] = {
      aabb.c[0] - obb.c[0],
      aabb.c[1] - obb.c[1],
      aabb.c[2] - obb.c[2],
  };
  const float translation[3] = {
      Dot(obb.u[0], delta),
      Dot(obb.u[1], delta),
      Dot(obb.u[2], delta),
  };
  float rotation[3][3];
  for (uint32_t i = 0; i < 3; ++i) {
    for (uint32_t j = 0; j < 3; ++j) {
      rotation[i][j] = obb.u[j][i];
    }
  }
  return ObbDisjoint(rotation, translation, obb.e, aabb.e) == 0;
}

ObbF32 collision_unpack_obb(const PackedObb& packed) {
  ObbF32 obb = {};
  uint32_t word = 0;
  for (uint32_t row = 0; row < 3; ++row) {
    for (uint32_t column = 0; column < 3; ++column) {
      obb.u[row][column] = FloatFromBits(packed.value[word++]);
    }
  }
  for (uint32_t axis = 0; axis < 3; ++axis) {
    obb.c[axis] = FloatFromBits(packed.value[9 + axis]);
    obb.e[axis] = FloatFromBits(packed.value[12 + axis]);
  }
  return obb;
}

bool collision_query_ref(const ObbF32& obb, const void* tree_data,
                         uint32_t node_count) {
  if (tree_data == NULL || node_count == 0) {
    return false;
  }

  const CollisionNodeF32* tree =
      static_cast<const CollisionNodeF32*>(tree_data);
  NodeQueue queue = {};
  QueuePush(&queue, 0);

  while (queue.size != 0) {
    const uint32_t node_index = QueuePop(&queue);
    if (node_index >= node_count) {
      return false;
    }

    const CollisionNodeF32& node = tree[node_index];
    uint32_t offset = 0;
    for (uint32_t child = 0; child < 8; ++child) {
      const uint32_t status = node.child_status[child];
      if (status == kCollisionChildEmpty) {
        continue;
      }
      if (status == kCollisionChildInternal) {
        if (obb_aabb_overlap(obb, node.children_box[child])) {
          const uint32_t child_index = node.child_address + offset;
          if (child_index >= node_count || !QueuePush(&queue, child_index)) {
            return false;
          }
        }
        ++offset;
        continue;
      }
      if (status == kCollisionChildOccupiedLeaf) {
        if (obb_aabb_overlap(obb, node.children_box[child])) {
          return true;
        }
        continue;
      }
      return false;
    }
  }

  return false;
}

void collision_run_ref(const ObbF32* obbs, uint32_t num_obbs,
                       const void* tree, uint32_t node_count,
                       uint32_t* results) {
  if (results == NULL) {
    return;
  }
  for (uint32_t i = 0; i < num_obbs; ++i) {
    results[i] = obbs != NULL && collision_query_ref(obbs[i], tree, node_count)
                     ? 1u
                     : 0u;
  }
}

bool collision_query_packed_ref(const PackedObb& packed_obb,
                                const PackedNode* tree,
                                uint32_t node_count) {
  if (tree == NULL || node_count == 0) {
    return false;
  }

  const ObbF32 obb = collision_unpack_obb(packed_obb);
  NodeQueue queue = {};
  QueuePush(&queue, 0);

  while (queue.size != 0) {
    const uint32_t node_index = QueuePop(&queue);
    if (node_index >= node_count) {
      return false;
    }

    const PackedNode& node = tree[node_index];
    uint32_t offset = 0;
    for (uint32_t child = 0; child < 8; ++child) {
      const uint32_t status = (node.child_status >> (child * 2)) & 0x3u;
      if (status == kCollisionChildEmpty) {
        continue;
      }

      const AabbF32 aabb = UnpackAabb(node, child);
      if (status == kCollisionChildInternal) {
        if (obb_aabb_overlap(obb, aabb)) {
          const uint32_t child_index = node.child_address + offset;
          if (child_index >= node_count || !QueuePush(&queue, child_index)) {
            return false;
          }
        }
        ++offset;
        continue;
      }
      if (status == kCollisionChildOccupiedLeaf) {
        if (obb_aabb_overlap(obb, aabb)) {
          return true;
        }
        continue;
      }
      return false;
    }
  }

  return false;
}

void collision_run_packed_ref(const PackedObb* obbs, uint32_t num_obbs,
                              const PackedNode* tree, uint32_t node_count,
                              uint32_t* results) {
  if (results == NULL) {
    return;
  }
  for (uint32_t i = 0; i < num_obbs; ++i) {
    results[i] = obbs != NULL &&
                         collision_query_packed_ref(obbs[i], tree, node_count)
                     ? 1u
                     : 0u;
  }
}
