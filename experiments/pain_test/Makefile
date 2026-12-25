# Standalone Makefile for BRAAVOS v0.1 live pain-test suite
# Reuses ../../src/*.v, ../../test/tb.v, ../../test/sram_model/*.v, ../../test/braavos_host.py, ../../sw/braavos/

SIM ?= icarus
FST ?= -fst
TOPLEVEL_LANG ?= verilog

REPO_ROOT := $(abspath ../..)
SRC_DIR := $(REPO_ROOT)/src
TEST_DIR := $(REPO_ROOT)/test
SW_DIR := $(REPO_ROOT)/sw

PROJECT_SOURCES = project.v braavos_host_spi.v braavos_bit_engine.v braavos_fifo.v braavos_crc.v braavos_byte_engine.v braavos_store.v sram_bb.v
SRAM_MODEL = $(TEST_DIR)/sram_model/RM_IHPSG13_1P_512x16_c2_bm_bist.v $(TEST_DIR)/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v

VERILOG_SOURCES += $(SRAM_MODEL)
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))
VERILOG_SOURCES += $(TEST_DIR)/tb.v

COMPILE_ARGS += -DFUNCTIONAL -DSIM -I$(SRC_DIR)

SIM_BUILD = sim_build/rtl
TOPLEVEL = tb
COCOTB_TEST_MODULES ?= test_pain

export PYTHONPATH := $(TEST_DIR):$(SW_DIR):$(PWD):$(PYTHONPATH)

include $(shell cocotb-config --makefiles)/Makefile.sim

.PHONY: audit fixes
audit:
	PYTHONPATH=$(SW_DIR) python3 audit_isa.py

fixes:
	$(MAKE) COCOTB_TEST_MODULES=test_fixes
