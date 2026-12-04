#include "collision_bench.h"

#include <stdint.h>
#include <stdio.h>

#include "collision_accel.h"
#include "collision_data.h"
#include "collision_ref.h"
#include "perf.h"

namespace {

alignas(64) uint32_t g_reference_results[kCubbyObbCount];

const char* ArchitectureName(uint32_t architecture) {
  switch (architecture) {
    case ACCEL_ARCH_SOFTWARE:
      return "Software/common SACT";
    case ACCEL_ARCH_TTA_PLUS:
      return "TTA+ (Arty scaled)";
    case ACCEL_ARCH_ROBOCORE:
      return "RoboCore (Arty scaled)";
    default:
      return "Unknown";
  }
}

uint32_t CountCollisions(const uint32_t* results, uint32_t count) {
  uint32_t collisions = 0;
  for (uint32_t i = 0; i < count; ++i) {
    collisions += results[i] != 0 ? 1u : 0u;
  }
  return collisions;
}

struct AcceleratorMetrics {
  uint32_t total_cycles;
  uint32_t memory_wait_cycles;
  uint32_t compute_cycles;
  uint32_t node_tests;
  uint32_t queries;
  uint32_t axi_reads;
  uint32_t architecture_metric0;
  uint32_t architecture_metric1;
  uint32_t architecture_metric2;
  uint32_t operation_dispatches;
  uint32_t skipped_operations;
  uint32_t operation_stalls;
  uint32_t scalar_transfers;
  uint32_t config_signature;
  uint32_t implementation_config;
};

AcceleratorMetrics ReadAcceleratorMetrics() {
  AcceleratorMetrics metrics = {};
  metrics.total_cycles = collision_accel_cycles();
  metrics.memory_wait_cycles = collision_accel_memory_wait_cycles();
  metrics.compute_cycles = collision_accel_compute_cycles();
  metrics.node_tests = collision_accel_node_tests();
  metrics.queries = collision_accel_queries();
  metrics.axi_reads = collision_accel_axi_reads();
  metrics.architecture_metric0 = collision_accel_arch_metric0();
  metrics.architecture_metric1 = collision_accel_arch_metric1();
  metrics.architecture_metric2 = collision_accel_arch_metric2();
  metrics.operation_dispatches = collision_accel_operation_dispatches();
  metrics.skipped_operations = collision_accel_skipped_operations();
  metrics.operation_stalls = collision_accel_operation_stalls();
  metrics.scalar_transfers = collision_accel_scalar_transfers();
  metrics.config_signature = collision_accel_config_signature();
  metrics.implementation_config = collision_accel_implementation_config();
  return metrics;
}

bool ImplementationConfigValid(uint32_t config) {
  return ((config >> 24) & 0xffu) == kArtyImplementationMagic &&
         ((config >> 16) & 0xffu) == kArtyFunctionUnits &&
         ((config >> 8) & 0xffu) == kArtyActiveContexts &&
         (config & 0xffu) == kArtyAdmissionBandwidth;
}

bool MetricsValid(uint32_t architecture, uint32_t expected_queries,
                  const AcceleratorMetrics& metrics) {
  const bool common_valid =
      metrics.total_cycles != 0 && metrics.node_tests != 0 &&
      metrics.queries == expected_queries && metrics.axi_reads != 0 &&
      metrics.memory_wait_cycles <= metrics.total_cycles &&
      metrics.compute_cycles <= metrics.total_cycles &&
      ImplementationConfigValid(metrics.implementation_config);
  if (!common_valid) {
    return false;
  }
  if (architecture == ACCEL_ARCH_TTA_PLUS) {
    return metrics.architecture_metric0 == metrics.node_tests * 44u &&
           metrics.architecture_metric1 == metrics.node_tests * 38u &&
           metrics.architecture_metric2 == metrics.node_tests * 207u &&
           metrics.operation_dispatches == metrics.node_tests * 44u &&
           metrics.skipped_operations == 0u &&
           metrics.operation_stalls == 0u &&
           metrics.scalar_transfers == metrics.node_tests * 207u &&
           metrics.config_signature == 0x54544108u;
  }
  if (architecture == ACCEL_ARCH_ROBOCORE) {
    return metrics.architecture_metric0 <= metrics.node_tests &&
           metrics.architecture_metric1 >= metrics.node_tests &&
           metrics.architecture_metric1 <= metrics.node_tests * 6u &&
           metrics.architecture_metric2 <= metrics.node_tests * 9u &&
           metrics.operation_dispatches ==
               metrics.node_tests + metrics.architecture_metric1 +
                   metrics.architecture_metric2 +
                   metrics.architecture_metric0 &&
           metrics.skipped_operations <= metrics.node_tests * 14u &&
           metrics.operation_stalls == 0u &&
           metrics.scalar_transfers == 0u &&
           metrics.config_signature == 0x524f4208u;
  }
  return false;
}

void PrintAcceleratorMetrics(uint32_t architecture,
                             const AcceleratorMetrics& metrics) {
  printf("Accelerator cycles:      %u\n", (unsigned)metrics.total_cycles);
  printf("Memory-wait cycles:      %u\n",
         (unsigned)metrics.memory_wait_cycles);
  printf("Compute cycles:          %u\n", (unsigned)metrics.compute_cycles);
  printf("Node tests:              %u\n", (unsigned)metrics.node_tests);
  printf("Queries completed:       %u\n", (unsigned)metrics.queries);
  printf("AXI reads:               %u\n", (unsigned)metrics.axi_reads);
  printf("Operation dispatches:    %u\n",
         (unsigned)metrics.operation_dispatches);
  printf("Skipped operations:      %u\n",
         (unsigned)metrics.skipped_operations);
  printf("Operation stall cycles:  %u\n",
         (unsigned)metrics.operation_stalls);
  printf("Configuration signature: 0x%08x\n",
         (unsigned)metrics.config_signature);
  printf("Implementation config:    0x%08x\n",
         (unsigned)metrics.implementation_config);
  printf("FPGA scale:               %u FU, %u context, width %u\n",
         (unsigned)((metrics.implementation_config >> 16) & 0xffu),
         (unsigned)((metrics.implementation_config >> 8) & 0xffu),
         (unsigned)(metrics.implementation_config & 0xffu));
  printf("RoboGPU comparison scale: %u FUs, %u contexts, width %u/FU\n",
         (unsigned)kPublishedRoboGpuFunctionUnits,
         (unsigned)kPublishedRoboGpuActiveContexts,
         (unsigned)kPublishedRoboGpuFunctionBandwidth);
  printf("Same: collision result and architecture operation sequence\n");
  printf("Limited: parallelism, in-flight work, contention, throughput\n");
  if (architecture == ACCEL_ARCH_TTA_PLUS) {
    printf("TTA source operations:   %u\n",
           (unsigned)metrics.architecture_metric0);
    printf("TTA unit transitions:    %u\n",
           (unsigned)metrics.architecture_metric1);
    printf("TTA scalar FP transfers: %u\n",
           (unsigned)metrics.scalar_transfers);
  } else if (architecture == ACCEL_ARCH_ROBOCORE) {
    printf("RoboCore early returns:  %u\n",
           (unsigned)metrics.architecture_metric0);
    printf("RoboCore box tests:      %u\n",
           (unsigned)metrics.architecture_metric1);
    printf("RoboCore edge tests:     %u\n",
           (unsigned)metrics.architecture_metric2);
  }
}

}  // namespace

void collision_bench(void) {
  const uint64_t cpu_start = perf_get_mcycle64();
  collision_run_packed_ref(g_cubby_obbs, kCubbyObbCount, g_cubby_tree,
                           kCubbyNodeCount, g_reference_results);
  const uint64_t cpu_cycles = perf_get_mcycle64() - cpu_start;

  for (uint32_t i = 0; i < kCubbyObbCount; ++i) {
    g_collision_results[i] = 0xffffffffu;
  }

  const uint64_t accel_start = perf_get_mcycle64();
  const uint32_t reported_collisions =
      collision_run_accel(g_cubby_tree, kCubbyNodeCount, g_cubby_obbs,
                          kCubbyObbCount, g_collision_results);
  const uint64_t cpu_visible_cycles = perf_get_mcycle64() - accel_start;

  uint32_t mismatches = 0;
  for (uint32_t i = 0; i < kCubbyObbCount; ++i) {
    if (g_reference_results[i] != g_collision_results[i]) {
      ++mismatches;
    }
  }

  const uint32_t cpu_collisions =
      CountCollisions(g_reference_results, kCubbyObbCount);
  const uint32_t accel_collisions =
      CountCollisions(g_collision_results, kCubbyObbCount);
  const uint32_t architecture = collision_accel_arch_id();
  const uint32_t status = collision_accel_status();
  const AcceleratorMetrics metrics = ReadAcceleratorMetrics();

  printf("\nCollision benchmark\n");
  printf("Architecture: %s (%u)\n", ArchitectureName(architecture),
         (unsigned)architecture);
  printf("Dataset: Cubby\n");
  printf("Queries: %u\n\n", (unsigned)kCubbyObbCount);
  printf("CPU collisions:          %u\n", (unsigned)cpu_collisions);
  printf("Accelerator collisions:  %u\n", (unsigned)accel_collisions);
  printf("Reported collisions:     %u\n", (unsigned)reported_collisions);
  printf("Mismatches:              %u\n\n", (unsigned)mismatches);
  printf("CPU reference cycles:    ");
  perf_print_cycles(cpu_cycles);
  printf("\nCPU-visible cycles:      ");
  perf_print_cycles(cpu_visible_cycles);
  printf("\n");
  PrintAcceleratorMetrics(architecture, metrics);
  printf("Status:                  0x%08x\n", (unsigned)status);

  const bool pass = mismatches == 0 && cpu_collisions == accel_collisions &&
                    accel_collisions == reported_collisions &&
                    (status & ACCEL_STATUS_DONE) != 0 &&
                    (status & ACCEL_STATUS_ERROR) == 0 &&
                    MetricsValid(architecture, kCubbyObbCount, metrics);
  printf("\n%s\n", pass ? "PASS" : "FAIL");
}

void collision_phase_gh_test(void) {
  const uint32_t kScales[] = {1, 16, 64, kCubbyObbCount};
  uint32_t failed_scales = 0;

  const uint32_t architecture = collision_accel_arch_id();
  printf("\nPhase G-I: packed traversal through %s\n",
         ArchitectureName(architecture));
  printf("Architecture ID: %u\n", (unsigned)architecture);
  for (uint32_t scale_index = 0;
       scale_index < sizeof(kScales) / sizeof(kScales[0]); ++scale_index) {
    const uint32_t query_count = kScales[scale_index];
    collision_run_packed_ref(g_cubby_obbs, query_count, g_cubby_tree,
                             kCubbyNodeCount, g_reference_results);
    for (uint32_t query = 0; query < query_count; ++query) {
      g_collision_results[query] = 0xffffffffu;
    }

    const uint32_t reported = collision_run_accel(
        g_cubby_tree, kCubbyNodeCount, g_cubby_obbs, query_count,
        g_collision_results);
    uint32_t mismatches = 0;
    for (uint32_t query = 0; query < query_count; ++query) {
      mismatches +=
          g_reference_results[query] != g_collision_results[query] ? 1u : 0u;
    }
    const uint32_t expected = CountCollisions(g_reference_results, query_count);
    const uint32_t actual = CountCollisions(g_collision_results, query_count);
    const uint32_t status = collision_accel_status();
    const AcceleratorMetrics metrics = ReadAcceleratorMetrics();
    const bool pass = mismatches == 0 && expected == actual &&
                      actual == reported &&
                      (status & ACCEL_STATUS_DONE) != 0 &&
                      (status & ACCEL_STATUS_ERROR) == 0 &&
                      MetricsValid(architecture, query_count, metrics);
    failed_scales += pass ? 0u : 1u;
    printf("%3u queries: expected=%3u actual=%3u mismatches=%u "
           "cycles=%u %s\n",
           (unsigned)query_count, (unsigned)expected, (unsigned)actual,
           (unsigned)mismatches, (unsigned)metrics.total_cycles,
           pass ? "PASS" : "FAIL");
    printf("    nodes=%u memory=%u compute=%u AXI-reads=%u",
           (unsigned)metrics.node_tests,
           (unsigned)metrics.memory_wait_cycles,
           (unsigned)metrics.compute_cycles, (unsigned)metrics.axi_reads);
    if (architecture == ACCEL_ARCH_TTA_PLUS) {
      printf(" uops=%u transitions=%u scalar=%u\n",
             (unsigned)metrics.architecture_metric0,
             (unsigned)metrics.architecture_metric1,
             (unsigned)metrics.scalar_transfers);
    } else {
      printf(" early=%u box=%u edge=%u\n",
             (unsigned)metrics.architecture_metric0,
             (unsigned)metrics.architecture_metric1,
             (unsigned)metrics.architecture_metric2);
    }
  }

  const bool architecture_ok = architecture == ACCEL_ARCH_TTA_PLUS ||
                               architecture == ACCEL_ARCH_ROBOCORE;
  printf("\n%s\n", failed_scales == 0 && architecture_ok ? "PASS" : "FAIL");
}
