#ifndef PLATFORM_SW_PROJECT_COLLISION_DETECTION_COLLISION_REF_H_
#define PLATFORM_SW_PROJECT_COLLISION_DETECTION_COLLISION_REF_H_

#include <stdint.h>

#include "collision_types.h"

bool obb_aabb_overlap(const ObbF32& obb, const AabbF32& aabb);

ObbF32 collision_unpack_obb(const PackedObb& packed);

bool collision_query_ref(const ObbF32& obb, const void* tree,
                         uint32_t node_count);

void collision_run_ref(const ObbF32* obbs, uint32_t num_obbs,
                       const void* tree, uint32_t node_count,
                       uint32_t* results);

bool collision_query_packed_ref(const PackedObb& obb, const PackedNode* tree,
                                uint32_t node_count);

void collision_run_packed_ref(const PackedObb* obbs, uint32_t num_obbs,
                              const PackedNode* tree, uint32_t node_count,
                              uint32_t* results);

#endif  // PLATFORM_SW_PROJECT_COLLISION_DETECTION_COLLISION_REF_H_
