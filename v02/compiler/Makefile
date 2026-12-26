# Makefile for BRAAVOS v0.2 VLIW Protocol Compiler — Live RTL cocotb Verification
# Compiles all 6 .bproto protocol specs and runs every compiled binary live against
# tt_um_lucasew0_braavos_v02 + real behavioral IHP SRAM macros in iverilog + cocotb.
SIM ?= icarus
WAVES ?= 0
TOPLEVEL_LANG ?= verilog

REPO_ROOT = $(abspath $(CURDIR)/../..)
V01_SRC   = $(REPO_ROOT)/src
V02_RTL   = $(REPO_ROOT)/v02/rtl
V02_TEST  = $(REPO_ROOT)/v02/test
SRAM_DIR  = $(REPO_ROOT)/test/sram_model

SRAM_MODEL = \
	$(SRAM_DIR)/RM_IHPSG13_1P_512x16_c2_bm_bist.v \
	$(SRAM_DIR)/RM_IHPSG13_1P_core_behavioral_bm_bist.v

V01_REUSED = \
	$(V01_SRC)/braavos_host_spi.v \
	$(V01_SRC)/braavos_fifo.v \
	$(V01_SRC)/braavos_crc.v \
	$(V01_SRC)/braavos_byte_engine.v \
	$(V01_SRC)/sram_bb.v

V02_SOURCES = \
	$(V02_RTL)/braavos_v02_barrel_core.v \
	$(V02_RTL)/braavos_v02_pin_fe.v \
	$(V02_RTL)/braavos_v02_la_fuzzer.v \
	$(V02_RTL)/braavos_v02_dpll.v \
	$(V02_RTL)/ext1_pin_glitch_filter.v \
	$(V02_RTL)/ext2_thread_xbar_dma.v \
	$(V02_RTL)/ext3_tcam_auto_fuzzer.v \
	$(V02_RTL)/braavos_pair.v \
	$(V02_RTL)/braavos_v02_top.v

VERILOG_SOURCES += $(SRAM_MODEL) $(V01_REUSED) $(V02_SOURCES) $(V02_TEST)/tb_v02.v
COMPILE_ARGS    += -g2005 -DFUNCTIONAL -DSIM -I$(V02_RTL)

ifeq ($(WAVES),1)
COMPILE_ARGS    += -DDUMP_FST
endif

SIM_BUILD           = sim_build/compiler_rtl
TOPLEVEL            = tb_v02
COCOTB_TEST_MODULES = test_compiler_rtl
export PYTHONPATH  := $(REPO_ROOT):$(CURDIR):$(PYTHONPATH)

include $(shell cocotb-config --makefiles)/Makefile.sim
