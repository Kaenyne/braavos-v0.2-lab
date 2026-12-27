# Tiny Tapeout ttihp27a Makefile for BRAAVOS v0.2 Hybrid
# Supports both RTL simulation (`make`) and Gate-Level simulation (`make GATES=yes`).
SIM ?= icarus
FST ?= -fst
WAVES ?= 1
GATES ?= no
USE_POWER_PINS ?= 0
POWERUP_SEED ?= 1
export GATES
export POWERUP_SEED
TOPLEVEL_LANG ?= verilog
TEST_DIR := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
SRC_DIR  := $(abspath $(TEST_DIR)/../src)

PROJECT_SOURCES = \
	braavos_v02_top.v \
	braavos_v02_barrel_core.v \
	braavos_v02_pin_fe.v \
	braavos_v02_la_fuzzer.v \
	braavos_v02_dpll.v \
	ext1_pin_glitch_filter.v \
	ext2_thread_xbar_dma.v \
	ext3_tcam_auto_fuzzer.v \
	braavos_pair.v \
	braavos_host_spi.v \
	braavos_byte_engine.v \
	braavos_crc.v \
	braavos_fifo.v \
	sram_bb.v

# Behavioral model of the IHP SRAM macro (used for both RTL and gate-level simulation).
# -DSIM skips the blackbox stub in src/sram_bb.v.
SRAM_MODEL = \
	$(TEST_DIR)/sram_model/RM_IHPSG13_1P_512x16_c2_bm_bist.v \
	$(TEST_DIR)/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v
VERILOG_SOURCES += $(SRAM_MODEL)
COMPILE_ARGS += -g2005 -DFUNCTIONAL -DSIM

ifeq ($(WAVES),1)
COMPILE_ARGS += -DDUMP_FST
endif

ifneq ($(GATES),yes)

# RTL simulation:
SIM_BUILD = $(TEST_DIR)/sim_build/rtl
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))

else

# Gate-level simulation (requires iverilog 13 with IHP sg13cmos5l_stdcell).
# Tiny Tapeout ttihp27a gl_test runs against the non-power-pinned .nl.v netlist,
# so USE_POWER_PINS defaults to 0 (pass USE_POWER_PINS=1 only for .pnl.v).
SIM_BUILD = $(TEST_DIR)/sim_build/gl
COMPILE_ARGS += -DGL_TEST
ifeq ($(USE_POWER_PINS),1)
COMPILE_ARGS += -DUSE_POWER_PINS
endif
COCOTB_PLUSARGS += +POWERUP_SEED=$(POWERUP_SEED)
PDK ?= ihp-sg13cmos5l
PDK_CELL_PREFIX = $(patsubst ihp-%,%,$(PDK))
PDK_LIBS_REF = $(PDK_ROOT)/$(PDK)/libs.ref
GL_NETLIST ?= $(TEST_DIR)/gate_level_netlist.v
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_io/verilog/$(PDK_CELL_PREFIX)_io.v
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v
VERILOG_SOURCES += $(GL_NETLIST)

endif

COMPILE_ARGS += -I$(SRC_DIR)
VERILOG_SOURCES += $(TEST_DIR)/tb.v
TOPLEVEL = tb
COCOTB_TEST_MODULES ?= test

include $(shell cocotb-config --makefiles)/Makefile.sim
