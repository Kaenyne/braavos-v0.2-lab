# Makefile for BRAAVOS v0.2 Wave 4C Next-Gen Silicon Extensions cocotb suite
SIM ?= icarus
TOPLEVEL_LANG ?= verilog

REPO_ROOT = $(abspath $(CURDIR)/../..)
V01_SRC   = $(REPO_ROOT)/src
V02_RTL   = $(REPO_ROOT)/v02/rtl
SRAM_DIR  = $(REPO_ROOT)/test/sram_model

SRAM_MODEL = \
	$(SRAM_DIR)/RM_IHPSG13_1P_512x16_c2_bm_bist.v \
	$(SRAM_DIR)/RM_IHPSG13_1P_core_behavioral_bm_bist.v

EXT_SOURCES = \
	$(V01_SRC)/braavos_fifo.v \
	$(V02_RTL)/braavos_v02_la_fuzzer.v \
	$(CURDIR)/ext1_pin_glitch_filter.v \
	$(CURDIR)/ext2_thread_xbar_dma.v \
	$(CURDIR)/ext3_tcam_auto_fuzzer.v \
	$(CURDIR)/ext4_stream_codec_lut.v \
	$(CURDIR)/tb_extensions.v

VERILOG_SOURCES += $(SRAM_MODEL) $(EXT_SOURCES)
COMPILE_ARGS    += -g2005 -DFUNCTIONAL -DSIM -I$(V02_RTL)

SIM_BUILD = sim_build
TOPLEVEL  = tb_extensions
COCOTB_TEST_MODULES ?= test_extensions

include $(shell cocotb-config --makefiles)/Makefile.sim
