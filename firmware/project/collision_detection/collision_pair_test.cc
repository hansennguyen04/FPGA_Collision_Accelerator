#include "collision_pair_test.h"

#include <stdio.h>

#include "collision_accel.h"

namespace {

alignas(256) PackedNode g_phase_f_node;
alignas(64) PackedObb g_phase_f_obb;
alignas(64) uint32_t g_phase_f_result;

}  // namespace

void collision_pair_test(void) {
  uint32_t mismatches = 0;
  uint32_t expected_collisions = 0;
  uint32_t accelerator_collisions = 0;
  uint32_t status_errors = 0;
  uint32_t metric_errors = 0;
  uint32_t total_accel_cycles = 0;
  uint32_t total_metric0 = 0;
  uint32_t total_metric1 = 0;
  uint32_t total_metric2 = 0;
  uint32_t robocore_edge_separations = 0;
  const uint32_t architecture = collision_accel_arch_id();
  const uint32_t implementation_config =
      collision_accel_implementation_config();
  const bool implementation_config_valid =
      ((implementation_config >> 24) & 0xffu) == kArtyImplementationMagic &&
      ((implementation_config >> 16) & 0xffu) == kArtyFunctionUnits &&
      ((implementation_config >> 8) & 0xffu) == kArtyActiveContexts &&
      (implementation_config & 0xffu) == kArtyAdmissionBandwidth;

  if (architecture != ACCEL_ARCH_SOFTWARE &&
      !implementation_config_valid) {
    ++metric_errors;
    printf("Implementation config error: 0x%08x\n",
           (unsigned)implementation_config);
  }

  for (uint32_t pair = 0; pair < kCollisionPhaseFPairCount; ++pair) {
    const bool expected =
        collision_prepare_phase_f_pair(pair, &g_phase_f_obb, &g_phase_f_node);
    g_phase_f_result = 0xffffffffu;
    const uint32_t reported = collision_run_accel(
        &g_phase_f_node, 1, &g_phase_f_obb, 1, &g_phase_f_result);
    const uint32_t status = collision_accel_status();
    const uint32_t actual = g_phase_f_result != 0 ? 1u : 0u;
    const uint32_t metric0 = collision_accel_arch_metric0();
    const uint32_t metric1 = collision_accel_arch_metric1();
    const uint32_t metric2 = collision_accel_arch_metric2();

    expected_collisions += expected ? 1u : 0u;
    accelerator_collisions += actual;
    total_accel_cycles += collision_accel_cycles();
    total_metric0 += metric0;
    total_metric1 += metric1;
    total_metric2 += metric2;
    if (actual != static_cast<uint32_t>(expected) || reported != actual) {
      ++mismatches;
      printf("Pair %u mismatch: CPU=%u accelerator=%u reported=%u\n",
             (unsigned)pair, (unsigned)expected, (unsigned)actual,
             (unsigned)reported);
    }
    if ((status & ACCEL_STATUS_DONE) == 0 ||
        (status & ACCEL_STATUS_ERROR) != 0) {
      ++status_errors;
      printf("Pair %u status error: 0x%08x\n", (unsigned)pair,
             (unsigned)status);
    }

    bool metrics_valid = false;
    if (architecture == ACCEL_ARCH_SOFTWARE) {
      metrics_valid = metric0 == 0u && metric1 == 0u && metric2 == 0u;
    } else if (architecture == ACCEL_ARCH_TTA_PLUS) {
      metrics_valid = metric0 == 44u && metric1 == 38u && metric2 == 207u &&
                      collision_accel_operation_dispatches() == 44u &&
                      collision_accel_skipped_operations() == 0u &&
                      collision_accel_scalar_transfers() == 207u;
    } else if (architecture == ACCEL_ARCH_ROBOCORE) {
      if (expected) {
        metrics_valid = metric0 == 0u && metric1 == 6u && metric2 == 9u;
      } else {
        const uint32_t expected_early_return = metric2 < 9u ? 1u : 0u;
        metrics_valid = metric0 == expected_early_return &&
                        metric1 >= 1u && metric1 <= 6u && metric2 <= 9u &&
                        (metric2 == 0u || metric1 == 6u);
        robocore_edge_separations += metric2 != 0u ? 1u : 0u;
      }
      metrics_valid = metrics_valid &&
                      collision_accel_operation_dispatches() ==
                          1u + metric1 + metric2 + metric0;
    }
    if (!metrics_valid) {
      ++metric_errors;
      printf("Pair %u metric error: m0=%u m1=%u m2=%u\n", (unsigned)pair,
             (unsigned)metric0, (unsigned)metric1, (unsigned)metric2);
    }
  }

  if (architecture == ACCEL_ARCH_ROBOCORE &&
      robocore_edge_separations != 2u) {
    ++metric_errors;
  }

  printf("\nPhase F: one OBB vs one AABB\n");
  printf("Architecture ID:         %u\n", (unsigned)architecture);
  printf("Implementation config:   0x%08x\n",
         (unsigned)implementation_config);
  if (architecture != ACCEL_ARCH_SOFTWARE) {
    printf("FPGA scale:              %u FU, %u context, width %u\n",
           (unsigned)((implementation_config >> 16) & 0xffu),
           (unsigned)((implementation_config >> 8) & 0xffu),
           (unsigned)(implementation_config & 0xffu));
    printf("Published RoboGPU scale: %u FUs, %u contexts, width %u/FU\n",
           (unsigned)kPublishedRoboGpuFunctionUnits,
           (unsigned)kPublishedRoboGpuActiveContexts,
           (unsigned)kPublishedRoboGpuFunctionBandwidth);
  }
  printf("Pairs checked:           %u\n",
         (unsigned)kCollisionPhaseFPairCount);
  printf("CPU overlaps:            %u\n", (unsigned)expected_collisions);
  printf("Accelerator overlaps:    %u\n",
         (unsigned)accelerator_collisions);
  printf("Result mismatches:       %u\n", (unsigned)mismatches);
  printf("Status errors:           %u\n", (unsigned)status_errors);
  printf("Metric errors:           %u\n", (unsigned)metric_errors);
  if (architecture == ACCEL_ARCH_TTA_PLUS) {
    printf("TTA source operations:   %u\n", (unsigned)total_metric0);
    printf("TTA unit transitions:    %u\n", (unsigned)total_metric1);
    printf("TTA scalar FP transfers: %u\n", (unsigned)total_metric2);
  } else if (architecture == ACCEL_ARCH_ROBOCORE) {
    printf("RoboCore early returns:  %u\n", (unsigned)total_metric0);
    printf("RoboCore box tests:      %u\n", (unsigned)total_metric1);
    printf("RoboCore edge tests:     %u\n", (unsigned)total_metric2);
    printf("RoboCore edge returns:   %u\n",
           (unsigned)robocore_edge_separations);
  }
  printf("Total accelerator cycles:%u\n", (unsigned)total_accel_cycles);
  printf("\n%s\n", mismatches == 0 && status_errors == 0 && metric_errors == 0
                          ? "PASS"
                          : "FAIL");
}
