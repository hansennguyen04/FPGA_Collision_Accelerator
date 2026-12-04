#ifndef PLATFORM_SW_PROJECT_COLLISION_DETECTION_COLLISION_PAIR_TEST_H_
#define PLATFORM_SW_PROJECT_COLLISION_DETECTION_COLLISION_PAIR_TEST_H_

#include <stdint.h>

#include "collision_types.h"

static constexpr uint32_t kCollisionPhaseFPairCount = 66;

bool collision_prepare_phase_f_pair(uint32_t pair_index, PackedObb* obb,
                                    PackedNode* node);
void collision_pair_test(void);

#endif  // PLATFORM_SW_PROJECT_COLLISION_DETECTION_COLLISION_PAIR_TEST_H_
