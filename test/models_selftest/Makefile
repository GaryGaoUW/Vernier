# Self-test of the Python bus models (test/models/) against reference stubs in
# test/harness/. Independent of the Vernier RTL.
#   make            (from test/models_selftest, or `make models-selftest` in test/)
SIM ?= icarus
TOPLEVEL_LANG ?= verilog
FST ?= -fst
HERE := $(CURDIR)
TEST_DIR := $(abspath $(HERE)/..)

SIM_BUILD = sim_build
VERILOG_SOURCES = $(TEST_DIR)/uio_bus_model.v $(TEST_DIR)/harness/uart_stubs.v $(TEST_DIR)/harness/models_tb.v
COCOTB_TOPLEVEL = models_tb
COCOTB_TEST_MODULES ?= test_models
COCOTB_RESULTS_FILE = results.xml
export PYTHONPATH := $(TEST_DIR):$(PYTHONPATH)

# Keep simulator temp files (iverilog preprocessor etc.) inside the project.
export TMPDIR := $(abspath $(TEST_DIR)/..)/.cache/tmp
$(shell mkdir -p $(TMPDIR))

include $(shell cocotb-config --makefiles)/Makefile.sim
