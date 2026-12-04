#include "collision_accel.h"

#include <stddef.h>

#include "cbo.h"
#include "cfu.h"

namespace {

#if defined(__riscv) && !defined(CFU_SOFTWARE_DEFINED)
const uintptr_t kCacheBlockBytes = 32;

void CleanRange(const void* data, size_t size) {
  const uintptr_t first =
      reinterpret_cast<uintptr_t>(data) & ~(kCacheBlockBytes - 1);
  const uintptr_t end = reinterpret_cast<uintptr_t>(data) + size;
  for (uintptr_t address = first; address < end;
       address += kCacheBlockBytes) {
    cbo_clean(reinterpret_cast<const void*>(address));
  }
}

void InvalidateRange(const void* data, size_t size) {
  const uintptr_t first =
      reinterpret_cast<uintptr_t>(data) & ~(kCacheBlockBytes - 1);
  const uintptr_t end = reinterpret_cast<uintptr_t>(data) + size;
  for (uintptr_t address = first; address < end;
       address += kCacheBlockBytes) {
    cbo_invalidate(reinterpret_cast<const void*>(address));
  }
}
#endif

}  // namespace

uint32_t collision_run_accel(const PackedNode* tree, uint32_t node_count,
                             const PackedObb* obbs, uint32_t num_obbs,
                             uint32_t* results) {
#if defined(__riscv) && !defined(CFU_SOFTWARE_DEFINED)
  CleanRange(tree, sizeof(PackedNode) * node_count);
  CleanRange(obbs, sizeof(PackedObb) * num_obbs);
  CleanRange(results, sizeof(uint32_t) * num_obbs);
#endif

  (void)cfu_op0(ACCEL_SET_TREE_BASE, tree, node_count);
  (void)cfu_op0(ACCEL_SET_OBB_BASE, obbs, kCollisionObbStride);
  (void)cfu_op0(ACCEL_SET_RESULT_BASE, results, kCollisionResultStride);
  (void)cfu_op0(ACCEL_SET_NUM_QUERIES, num_obbs, 0);
  const uint32_t collision_count = cfu_op0(ACCEL_START, 0, 0);

#if defined(__riscv) && !defined(CFU_SOFTWARE_DEFINED)
  InvalidateRange(results, sizeof(uint32_t) * num_obbs);
#endif
  return collision_count;
}

uint32_t collision_accel_status(void) {
  return cfu_op0(ACCEL_GET_STATUS, 0, 0);
}

uint32_t collision_accel_cycles(void) {
  return cfu_op0(ACCEL_GET_CYCLES, 0, 0);
}

uint32_t collision_accel_arch_id(void) {
  return cfu_op0(ACCEL_GET_ARCH_ID, 0, 0);
}

uint32_t collision_accel_memory_wait_cycles(void) {
  return cfu_op0(ACCEL_GET_MEMORY_WAIT, 0, 0);
}

uint32_t collision_accel_compute_cycles(void) {
  return cfu_op0(ACCEL_GET_COMPUTE_CYCLES, 0, 0);
}

uint32_t collision_accel_node_tests(void) {
  return cfu_op0(ACCEL_GET_NODE_TESTS, 0, 0);
}

uint32_t collision_accel_queries(void) {
  return cfu_op0(ACCEL_GET_QUERIES, 0, 0);
}

uint32_t collision_accel_axi_reads(void) {
  return cfu_op0(ACCEL_GET_AXI_READS, 0, 0);
}

uint32_t collision_accel_arch_metric0(void) {
  return cfu_op0(ACCEL_GET_ARCH_METRIC0, 0, 0);
}

uint32_t collision_accel_arch_metric1(void) {
  return cfu_op0(ACCEL_GET_ARCH_METRIC1, 0, 0);
}

uint32_t collision_accel_arch_metric2(void) {
  return cfu_op0(ACCEL_GET_ARCH_METRIC2, 0, 0);
}

uint32_t collision_accel_operation_dispatches(void) {
  return cfu_op0(ACCEL_GET_OPERATION_DISPATCHES, 0, 0);
}

uint32_t collision_accel_skipped_operations(void) {
  return cfu_op0(ACCEL_GET_SKIPPED_OPERATIONS, 0, 0);
}

uint32_t collision_accel_operation_stalls(void) {
  return cfu_op0(ACCEL_GET_OPERATION_STALLS, 0, 0);
}

uint32_t collision_accel_scalar_transfers(void) {
  return cfu_op0(ACCEL_GET_SCALAR_TRANSFERS, 0, 0);
}

uint32_t collision_accel_config_signature(void) {
  return cfu_op0(ACCEL_GET_CONFIG_SIGNATURE, 0, 0);
}

uint32_t collision_accel_implementation_config(void) {
  return cfu_op0(ACCEL_GET_IMPLEMENTATION_CONFIG, 0, 0);
}
