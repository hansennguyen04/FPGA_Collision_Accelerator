#ifndef PLATFORM_SW_PROJECT_COLLISION_DETECTION_COLLISION_DATA_H_
#define PLATFORM_SW_PROJECT_COLLISION_DETECTION_COLLISION_DATA_H_

#include <stdint.h>

#include "collision_types.h"

static constexpr uint32_t kCubbyNodeCount = 1557u;
static constexpr uint32_t kCubbyObbCount = 256u;

extern const PackedNode g_cubby_tree[kCubbyNodeCount];
extern const PackedObb g_cubby_obbs[kCubbyObbCount];
extern uint32_t g_collision_results[kCubbyObbCount];

#endif  // PLATFORM_SW_PROJECT_COLLISION_DETECTION_COLLISION_DATA_H_
