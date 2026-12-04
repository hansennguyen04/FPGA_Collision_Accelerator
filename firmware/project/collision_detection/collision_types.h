#ifndef PLATFORM_SW_PROJECT_COLLISION_DETECTION_COLLISION_TYPES_H_
#define PLATFORM_SW_PROJECT_COLLISION_DETECTION_COLLISION_TYPES_H_

#include <stdint.h>

struct AabbF32 {
  float c[3];
  float e[3];
};

struct ObbF32 {
  float u[3][3];
  float c[3];
  float e[3];
};

enum CollisionChildStatus {
  kCollisionChildEmpty = 0,
  kCollisionChildInternal = 1,
  kCollisionChildOccupiedLeaf = 2,
};

// Unpacked CPU-reference form used to validate the packed representation.
struct CollisionNodeF32 {
  uint32_t child_address;
  uint32_t child_status[8];
  AabbF32 children_box[8];
  uint32_t level;
};

struct alignas(64) PackedObb {
  uint32_t value[16];
};

struct alignas(256) PackedNode {
  uint32_t child_address;
  uint32_t child_status;
  uint32_t level;
  uint32_t reserved;
  uint32_t aabb[8][6];
  uint32_t padding[12];
};

static_assert(sizeof(PackedObb) == 64, "PackedObb must be 64 bytes");
static_assert(alignof(PackedObb) == 64, "PackedObb must be 64-byte aligned");
static_assert(sizeof(PackedNode) == 256, "PackedNode must be 256 bytes");
static_assert(alignof(PackedNode) == 256,
              "PackedNode must be 256-byte aligned");

#endif  // PLATFORM_SW_PROJECT_COLLISION_DETECTION_COLLISION_TYPES_H_
