HOST_CXX ?= g++
HOST_BUILD_DIR ?= /tmp/tinyriscv_collision_phase_ab
ROBOGPU_ROOT ?= ../../../../collision_detection
PYTHON ?= python3

HOST_TEST := $(HOST_BUILD_DIR)/collision_phase_abcd_test
HOST_TEST_SRCS := collision_ref.cc collision_data.cc collision_accel.cc \
	collision_pair_vectors.cc \
	../../app/software_cfu.cc tests/collision_phase_ab_test.cpp
HOST_TEST_FLAGS := -std=c++11 -O2 -Wall -Wextra -Werror \
	-DCFU_SOFTWARE_DEFINED \
	-DROBOGPU_CUBBY_CSV=\"$(abspath $(ROBOGPU_ROOT)/obb_files/cubby_obbs.csv)\"
HOST_TEST_INCLUDES := -I. -I.. -I../../app -Itests/host_cuda_stub \
	-I$(ROBOGPU_ROOT)/include
EXPORTER := $(HOST_BUILD_DIR)/export_cubby
TREE_EXPORT := $(HOST_BUILD_DIR)/cubby_tree_export.txt
PHASE_F_EXPORTER := $(HOST_BUILD_DIR)/export_phase_f_vectors
PHASE_F_VECTORS := ../../../hw/sim/phase_f_vectors.svh

.PHONY: generate-data generate-phase-f-vectors host-test verify-architecture \
	verify-cycle-equivalence verify-spatial-equivalence

generate-data:
	mkdir -p $(HOST_BUILD_DIR)
	$(HOST_CXX) -std=c++11 -O2 -I$(ROBOGPU_ROOT)/include tools/export_cubby.cpp -o $(EXPORTER)
	$(EXPORTER) > $(TREE_EXPORT)
	$(PYTHON) tools/pack_collision_data.py --tree $(TREE_EXPORT) \
		--obbs $(ROBOGPU_ROOT)/obb_files/cubby_obbs.csv \
		--header collision_data.h --source collision_data.cc --limit 256

verify-architecture:
	$(PYTHON) ../../../hw/tools/verify_robogpu_source_contract.py
	$(PYTHON) ../../../hw/tools/generate_robogpu_source_traces.py --check
	$(PYTHON) ../../../hw/tools/verify_collision_config.py
	$(PYTHON) ../../../hw/tools/verify_sact_microcode.py
	$(PYTHON) ../../../hw/tools/verify_tta_program.py
	$(PYTHON) ../../../hw/tools/verify_robocore_schedule.py
	$(PYTHON) ../../../hw/tools/verify_operation_traces.py
	$(PYTHON) ../../../hw/tools/verify_randomized_collision.py

verify-cycle-equivalence: verify-architecture
	bash ../../../hw/sim/run_robogpu_cycle_equivalence.sh

verify-spatial-equivalence: verify-architecture
	bash ../../../hw/sim/run_robogpu_spatial_equivalence.sh

host-test: verify-architecture $(HOST_TEST)
	$(HOST_TEST)

generate-phase-f-vectors: $(PHASE_F_EXPORTER)
	mkdir -p $(dir $(PHASE_F_VECTORS))
	$(PHASE_F_EXPORTER) > $(PHASE_F_VECTORS)

$(PHASE_F_EXPORTER): tools/export_phase_f_vectors.cpp \
		collision_pair_vectors.cc collision_pair_test.h collision_ref.cc \
		collision_ref.h collision_data.cc collision_data.h collision_types.h
	mkdir -p $(HOST_BUILD_DIR)
	$(HOST_CXX) -std=c++11 -O2 -Wall -Wextra -Werror -I. \
		tools/export_phase_f_vectors.cpp collision_pair_vectors.cc \
		collision_ref.cc collision_data.cc -o $@

$(HOST_TEST): $(HOST_TEST_SRCS) collision_ref.h collision_types.h \
		collision_accel.h collision_data.h
	mkdir -p $(HOST_BUILD_DIR)
	$(HOST_CXX) $(HOST_TEST_FLAGS) $(HOST_TEST_INCLUDES) $(HOST_TEST_SRCS) -o $@
