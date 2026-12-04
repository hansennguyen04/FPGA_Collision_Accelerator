#ifndef PLATFORM_SW_PROJECT_COLLISION_DETECTION_COLLISION_ACCEL_H_
#define PLATFORM_SW_PROJECT_COLLISION_DETECTION_COLLISION_ACCEL_H_

#include <stdint.h>

#include "collision_types.h"

// These remain macros because cfu_op0 stringifies funct7 into RISC-V assembly.
#define ACCEL_SET_TREE_BASE 0
#define ACCEL_SET_OBB_BASE 1
#define ACCEL_SET_RESULT_BASE 2
#define ACCEL_SET_NUM_QUERIES 3
#define ACCEL_START 4
#define ACCEL_GET_STATUS 5
#define ACCEL_GET_CYCLES 6
#define ACCEL_GET_ARCH_ID 7
#define ACCEL_GET_MEMORY_WAIT 8
#define ACCEL_GET_COMPUTE_CYCLES 9
#define ACCEL_GET_NODE_TESTS 10
#define ACCEL_GET_QUERIES 11
#define ACCEL_GET_AXI_READS 12
#define ACCEL_GET_ARCH_METRIC0 13
#define ACCEL_GET_ARCH_METRIC1 14
#define ACCEL_GET_ARCH_METRIC2 15
#define ACCEL_GET_OPERATION_DISPATCHES 16
#define ACCEL_GET_SKIPPED_OPERATIONS 17
#define ACCEL_GET_OPERATION_STALLS 18
#define ACCEL_GET_SCALAR_TRANSFERS 19
#define ACCEL_GET_CONFIG_SIGNATURE 20
#define ACCEL_GET_IMPLEMENTATION_CONFIG 21

enum CollisionAccelStatus {
  ACCEL_STATUS_READY = 1u << 0,
  ACCEL_STATUS_DONE = 1u << 1,
  ACCEL_STATUS_BUSY = 1u << 2,
  ACCEL_STATUS_ERROR = 1u << 3,
};

enum CollisionAccelArchitecture {
  ACCEL_ARCH_SOFTWARE = 0,
  ACCEL_ARCH_TTA_PLUS = 1,
  ACCEL_ARCH_ROBOCORE = 2,
};

static constexpr uint32_t kCollisionObbStride = 64;
static constexpr uint32_t kCollisionResultStride = 4;
static constexpr uint32_t kArtyImplementationMagic = 0x53u;
static constexpr uint32_t kArtyFunctionUnits = 1u;
static constexpr uint32_t kArtyActiveContexts = 1u;
static constexpr uint32_t kArtyAdmissionBandwidth = 1u;
static constexpr uint32_t kPublishedRoboGpuFunctionUnits = 4u;
static constexpr uint32_t kPublishedRoboGpuActiveContexts = 128u;
static constexpr uint32_t kPublishedRoboGpuFunctionBandwidth = 2u;

uint32_t collision_run_accel(const PackedNode* tree, uint32_t node_count,
                             const PackedObb* obbs, uint32_t num_obbs,
                             uint32_t* results);

uint32_t collision_accel_status(void);
uint32_t collision_accel_cycles(void);
uint32_t collision_accel_arch_id(void);
uint32_t collision_accel_memory_wait_cycles(void);
uint32_t collision_accel_compute_cycles(void);
uint32_t collision_accel_node_tests(void);
uint32_t collision_accel_queries(void);
uint32_t collision_accel_axi_reads(void);
uint32_t collision_accel_arch_metric0(void);
uint32_t collision_accel_arch_metric1(void);
uint32_t collision_accel_arch_metric2(void);
uint32_t collision_accel_operation_dispatches(void);
uint32_t collision_accel_skipped_operations(void);
uint32_t collision_accel_operation_stalls(void);
uint32_t collision_accel_scalar_transfers(void);
uint32_t collision_accel_config_signature(void);
uint32_t collision_accel_implementation_config(void);

#endif  // PLATFORM_SW_PROJECT_COLLISION_DETECTION_COLLISION_ACCEL_H_
