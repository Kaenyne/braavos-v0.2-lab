# Makefile for BRAAVOS v0.2 Hybrid RTL cocotb simulation
SIM ?= icarus
TOPLEVEL_LANG ?= verilog

REPO_ROOT = $(abspath $(CURDIR)/../..)
V01_SRC   = $(REPO_ROOT)/src
V02_RTL   = $(REPO_ROOT)/v02/rtl
SRAM_DIR  = $(REPO_ROOT)/test/sram_model

SRAM_MODEL = \
	$(SRAM_DIR)/RM_IHPSG13_1P_512x16_c2_bm_bist.v \
	$(SRAM_DIR)/RM_IHPSG13_1P_core_behavioral_bm_bist.v

V01_REUSED = \
	$(V01_SRC)/braavos_host_spi.v \
	$(V01_SRC)/braavos_fifo.v \
	$(V01_SRC)/braavos_crc.v \
	$(V01_SRC)/braavos_byte_engine.v

V02_SOURCES = \
	$(V02_RTL)/braavos_v02_barrel_core.v \
	$(V02_RTL)/braavos_v02_pin_fe.v \
	$(V02_RTL)/braavos_v02_la_fuzzer.v \
	$(V02_RTL)/braavos_v02_top.v

VERILOG_SOURCES += $(SRAM_MODEL) $(V01_REUSED) $(V02_SOURCES) $(CURDIR)/tb_v02.v
COMPILE_ARGS    += -g2005 -DFUNCTIONAL -DSIM -I$(V02_RTL)

SIM_BUILD = sim_build
TOPLEVEL  = tb_v02
COCOTB_TEST_MODULES ?= test_v02

include $(shell cocotb-config --makefiles)/Makefile.sim

.PHONY: protocols novel
protocols:
	$(MAKE) COCOTB_TEST_MODULES=test_v02_protocols

novel:
	$(MAKE) COCOTB_TEST_MODULES=test_v02_novel
