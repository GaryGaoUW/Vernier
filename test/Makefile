# Makefile
# See https://docs.cocotb.org/en/stable/quickstart.html for more info
#
# Modes:
#   make                       RTL simulation (sources from info.yaml)
#   make GATES=yes             GL sim of ./gate_level_netlist.v with $(PDK_ROOT)/$(PDK)
#                              cell models (what TT's gl_test action runs in CI)
#   make GATES=local           GL sim of a local Yosys netlist (scripts/synth.sh,
#                              default ../runs/local/synth.v) with ../pdk/verilog models
#   make COCOTB_TEST_MODULES=test,test_foo     run a subset of test modules
#   make COCOTB_PLUSARGS="+vn_dnl +vn_seed=3"  simulator plusargs (PLUSARGS=
#                              also works but cocotb 2 warns it is deprecated)
#   make GATES=generic         Yosys generic netlist (scripts/xinit.sh, Verilator)
#   make models-selftest       self-test of the bus models (no DUT involved)

# defaults
SIM ?= icarus
FST ?= -fst # Use more efficient FST format
TOPLEVEL_LANG ?= verilog

TEST_DIR     := $(CURDIR)
PROJECT_ROOT := $(abspath $(TEST_DIR)/..)
SRC_DIR       = $(PROJECT_ROOT)/src

# The RTL source list comes from info.yaml (project.source_files) only.
COCOTB_PYTHON  := $(shell cocotb-config --python-bin)
PROJECT_SOURCES := $(shell $(COCOTB_PYTHON) $(PROJECT_ROOT)/scripts/info_sources.py --oneline)
ifeq ($(strip $(PROJECT_SOURCES)),)
  $(error Could not read project.source_files from $(PROJECT_ROOT)/info.yaml)
endif

GATES ?= no

ifeq ($(GATES),yes)

# Gate level simulation:
SIM_BUILD				= sim_build/gl
COMPILE_ARGS    += -DGL_TEST
COMPILE_ARGS    += -DFUNCTIONAL
COMPILE_ARGS    += -DSIM
# Cell models for the PDK in $(PDK) (ihp-sg13cmos5l or ihp-sg13g2), e.g. sg13cmos5l_stdcell.v
PDK ?= ihp-sg13cmos5l
PDK_CELL_PREFIX = $(patsubst ihp-%,%,$(PDK))
PDK_LIBS_REF = $(PDK_ROOT)/$(PDK)/libs.ref
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_io/verilog/$(PDK_CELL_PREFIX)_io.v
# Newer PDK versions ship the UDP (user-defined primitive) models in a separate file
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v

# this gets copied in by the GDS action workflow
VERILOG_SOURCES += $(TEST_DIR)/gate_level_netlist.v

else ifeq ($(GATES),local)

# Gate level simulation of a locally synthesized netlist (scripts/synth.sh):
GL_NETLIST       ?= $(PROJECT_ROOT)/runs/local/synth.v
LOCAL_PDK_VERILOG ?= $(PROJECT_ROOT)/pdk/verilog
SIM_BUILD        ?= sim_build/gl_local
COMPILE_ARGS    += -DGL_TEST
COMPILE_ARGS    += -DFUNCTIONAL
COMPILE_ARGS    += -DSIM
VERILOG_SOURCES += $(LOCAL_PDK_VERILOG)/sg13cmos5l_io.v
VERILOG_SOURCES += $(LOCAL_PDK_VERILOG)/sg13cmos5l_udp.v
VERILOG_SOURCES += $(LOCAL_PDK_VERILOG)/sg13cmos5l_stdcell.v
VERILOG_SOURCES += $(GL_NETLIST)
ifeq ($(wildcard $(GL_NETLIST)),)
  $(error GATES=local: netlist $(GL_NETLIST) not found, run scripts/synth.sh first)
endif

else ifeq ($(GATES),generic)

# Yosys generic (technology-independent) netlist, used by scripts/xinit.sh with
# Verilator. Hand-instantiated IHP cells get zero-delay models.
GL_NETLIST       ?= $(PROJECT_ROOT)/runs/local/xinit/generic.v
SIM_BUILD        ?= sim_build/generic
COMPILE_ARGS    += -DGL_TEST
VERILOG_SOURCES += $(PROJECT_ROOT)/scripts/xinit_cells.v
VERILOG_SOURCES += $(GL_NETLIST)
ifeq ($(wildcard $(GL_NETLIST)),)
  $(error GATES=generic: netlist $(GL_NETLIST) not found, run scripts/xinit.sh)
endif

else ifeq ($(GATES),no)

# RTL simulation:
SIM_BUILD				?= sim_build/rtl
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))
# Behavioural delay cells (src/vn_cells.v). Never defined in the GL modes,
# which use the PDK cell models instead.
COMPILE_ARGS    += -DVERNIER_BEHAV

else
  $(error Unknown GATES=$(GATES), expected no, yes, local or generic)
endif

# Allow sharing configuration between design and testbench via `include`:
COMPILE_ARGS 		+= -I$(SRC_DIR)
# Extra compiler flags without replacing the ones above (e.g. scripts/xinit.sh)
COMPILE_ARGS    += $(EXTRA_COMPILE_ARGS)

# Include the testbench sources:
VERILOG_SOURCES += $(TEST_DIR)/uio_bus_model.v
VERILOG_SOURCES += $(TEST_DIR)/tb.v
TOPLEVEL = tb

# Test modules to run (comma separated, no .py suffix). Default: test.py plus
# every test_*.py here, except test_models.py (it needs the models_selftest
# toplevel, see models_selftest/Makefile). Override on the command line or env.
comma := ,
empty :=
space := $(empty) $(empty)
ifeq ($(GATES),yes)
# CI gl_test (post-PnR netlist, ~100x slower than RTL): short smoke set only.
DEFAULT_TEST_MODULES := test_gl
else
DEFAULT_TEST_MODULES := $(basename $(filter-out test_models.py,$(sort $(wildcard test.py test_*.py))))
endif
COCOTB_TEST_MODULES ?= $(subst $(space),$(comma),$(strip $(DEFAULT_TEST_MODULES)))

# Make test/ importable (e.g. `from models.uart import UartSink`).
export PYTHONPATH := $(TEST_DIR):$(PYTHONPATH)

# include cocotb's make rules to take care of the simulator setup
# Keep simulator temp files (iverilog preprocessor etc.) inside the project.
export TMPDIR := $(PROJECT_ROOT)/.cache/tmp
$(shell mkdir -p $(TMPDIR))

include $(shell cocotb-config --makefiles)/Makefile.sim

.PHONY: models-selftest
models-selftest:
	$(MAKE) -C $(TEST_DIR)/models_selftest COCOTB_TEST_MODULES=test_models
