#include "software_cfu.h"

#include "collision_detection/collision_accel.h"
#include "collision_detection/collision_ref.h"
#include "perf.h"

namespace {

CfuWord sw_tree_base = 0;
uint32_t sw_tree_count = 0;
CfuWord sw_obb_base = 0;
uint32_t sw_obb_stride = 0;
CfuWord sw_result_base = 0;
uint32_t sw_result_stride = 0;
uint32_t sw_num_queries = 0;
uint32_t sw_accel_cycles = 0;
uint32_t sw_status = ACCEL_STATUS_READY;

uint32_t RunCollisionSoftwareCfu() {
  if (sw_tree_base == 0 || sw_tree_count == 0 || sw_obb_base == 0 ||
      sw_obb_stride < sizeof(PackedObb) || sw_result_base == 0 ||
      sw_result_stride < sizeof(uint32_t)) {
    sw_status = ACCEL_STATUS_READY | ACCEL_STATUS_ERROR;
    sw_accel_cycles = 0;
    return 0;
  }

  sw_status = ACCEL_STATUS_BUSY;
  const uint64_t start_cycles = perf_get_mcycle64();
  uint32_t collision_count = 0;
  const PackedNode* tree = reinterpret_cast<const PackedNode*>(sw_tree_base);
  for (uint32_t query = 0; query < sw_num_queries; ++query) {
    const CfuWord obb_address = sw_obb_base + query * sw_obb_stride;
    const CfuWord result_address = sw_result_base + query * sw_result_stride;
    const PackedObb* obb = reinterpret_cast<const PackedObb*>(obb_address);
    uint32_t* result = reinterpret_cast<uint32_t*>(result_address);
    *result = collision_query_packed_ref(*obb, tree, sw_tree_count) ? 1u : 0u;
    collision_count += *result;
  }
  sw_accel_cycles =
      static_cast<uint32_t>(perf_get_mcycle64() - start_cycles);
  sw_status = ACCEL_STATUS_READY | ACCEL_STATUS_DONE;
  return collision_count;
}

uint32_t CollisionSoftwareCfuCommand(uint32_t funct7, CfuWord rs1,
                                     CfuWord rs2) {
  switch (funct7) {
    case ACCEL_SET_TREE_BASE:
      sw_tree_base = rs1;
      sw_tree_count = static_cast<uint32_t>(rs2);
      sw_status = ACCEL_STATUS_READY;
      return 0;
    case ACCEL_SET_OBB_BASE:
      sw_obb_base = rs1;
      sw_obb_stride = static_cast<uint32_t>(rs2);
      sw_status = ACCEL_STATUS_READY;
      return 0;
    case ACCEL_SET_RESULT_BASE:
      sw_result_base = rs1;
      sw_result_stride = static_cast<uint32_t>(rs2);
      sw_status = ACCEL_STATUS_READY;
      return 0;
    case ACCEL_SET_NUM_QUERIES:
      sw_num_queries = static_cast<uint32_t>(rs1);
      sw_status = ACCEL_STATUS_READY;
      return 0;
    case ACCEL_START:
      return RunCollisionSoftwareCfu();
    case ACCEL_GET_STATUS:
      return sw_status;
    case ACCEL_GET_CYCLES:
      return sw_accel_cycles;
    case ACCEL_GET_ARCH_ID:
      return ACCEL_ARCH_SOFTWARE;
    case ACCEL_GET_MEMORY_WAIT:
    case ACCEL_GET_COMPUTE_CYCLES:
    case ACCEL_GET_NODE_TESTS:
    case ACCEL_GET_AXI_READS:
    case ACCEL_GET_ARCH_METRIC0:
    case ACCEL_GET_ARCH_METRIC1:
    case ACCEL_GET_ARCH_METRIC2:
    case ACCEL_GET_OPERATION_DISPATCHES:
    case ACCEL_GET_SKIPPED_OPERATIONS:
    case ACCEL_GET_OPERATION_STALLS:
    case ACCEL_GET_SCALAR_TRANSFERS:
    case ACCEL_GET_CONFIG_SIGNATURE:
    case ACCEL_GET_IMPLEMENTATION_CONFIG:
      return 0;
    case ACCEL_GET_QUERIES:
      return sw_num_queries;
    default:
      sw_status = ACCEL_STATUS_READY | ACCEL_STATUS_ERROR;
      return 0;
  }
}

}  // namespace

uint32_t software_cfu_raw(uint32_t funct3, uint32_t funct7, CfuWord rs1,
                          CfuWord rs2) {
  switch (funct3) {
    case CFU_FUNCT3_COMPUTE:
      return CollisionSoftwareCfuCommand(funct7, rs1, rs2);
    case CFU_FUNCT3_AXI_READ:
      if (funct7 != CFU_FUNCT7_AXI) {
        return 0;
      }
      return *reinterpret_cast<volatile uint32_t*>(rs1);
    case CFU_FUNCT3_AXI_WRITE:
      if (funct7 != CFU_FUNCT7_AXI) {
        return 0;
      }
      *reinterpret_cast<volatile uint32_t*>(rs1) = (uint32_t)rs2;
      return 0;
    default:
      return 0;
  }
}

uint32_t software_cfu(CfuWord rs1, CfuWord rs2, uint32_t func) {
  switch (func) {
    case kCfuScalarCompute:
      return software_cfu_raw(CFU_FUNCT3_COMPUTE, CFU_FUNCT7_SCALAR_COMPUTE,
                              rs1, rs2);
    case kCfuAxiRead:
      return software_cfu_raw(CFU_FUNCT3_AXI_READ, CFU_FUNCT7_AXI, rs1, rs2);
    case kCfuAxiWrite:
      return software_cfu_raw(CFU_FUNCT3_AXI_WRITE, CFU_FUNCT7_AXI, rs1, rs2);
    default:
      return 0;
  }
}
