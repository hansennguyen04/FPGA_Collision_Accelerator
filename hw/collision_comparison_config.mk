# Frozen RoboGPU comparison points. These are contracts, not build defaults.
TTA_FUNC_TYPE := 1
TTA_ALLOW_RETURN := 0
TTA_OPTIMIZE := 0
TTA_NODE_CONFIGURATION := 8

ROBOCORE_FUNC_TYPE := 0
ROBOCORE_ALLOW_RETURN := 1
ROBOCORE_RUN_PARALLEL := 0
ROBOCORE_OPTIMIZE := 0
ROBOCORE_NODE_CONFIGURATION := 8

# RoboGPU RT execution resources shared by both frozen comparison points.
RT_MAX_WARPS := 4
RT_FUNC_UNITS := 4
RT_FUNC_BW := 2
RT_INTERCONNECT_INITIATION := 1
RT_INTERCONNECT_LATENCY := 1
RT_OPERATION_LATENCIES := 1,3,4,5,2,2,1,1,12,12,11,13,37,14,1,16,16,16
RT_OPERATION_UNITS := 32,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1
RT_OPERATION_INITIATION := 1,1,3,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1

# Fit-safe Arty A7-100T result-producing implementation. This is intentionally
# smaller than the frozen RoboGPU comparison point above.
ARTY_FUNCTION_UNITS := 1
ARTY_ACTIVE_CONTEXTS := 1
ARTY_ADMISSION_BANDWIDTH := 1
