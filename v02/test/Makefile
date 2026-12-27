# Makefile for BRAAVOS v0.2 Hybrid RTL and Gate-Level cocotb simulation
# Matches v0.1 test/Makefile (Tiny Tapeout ttihp27a / ihp-sg13cmos5l):
#   make                   # RTL simulation (test_v02)
#   make protocols         # Full 8-protocol + RP2350 loader suite
#   make novel             # Novel protocols & killer demos suite
#   make GATES=yes         # Gate-level simulation (POWERUP_SEED ?= 1)
#   make WAVES=0           # Disable FST waveform dump for fast runs
SIM ?= icarus
FST ?= -fst
WAVES ?= 1
POWERUP_SEED ?= 1
USE_POWER_PINS ?= 0
TOPLEVEL_LANG ?= verilog
export POWERUP_SEED
export GATES

REPO_ROOT = $(abspath $(CURDIR)/../..)
V01_SRC   = $(REPO_ROOT)/src
V02_RTL   = $(REPO_ROOT)/v02/rtl
SRAM_DIR  = $(REPO_ROOT)/test/sram_model

# Behavioural model of the IHP SRAM macro (RTL and gate-level simulation).
# -DSIM skips the macro's blackbox declaration in src/sram_bb.v.
SRAM_MODEL = \
	$(SRAM_DIR)/RM_IHPSG13_1P_512x16_c2_bm_bist.v \
	$(SRAM_DIR)/RM_IHPSG13_1P_core_behavioral_bm_bist.v
VERILOG_SOURCES += $(SRAM_MODEL)
COMPILE_ARGS    += -g2005 -DFUNCTIONAL -DSIM

ifeq ($(WAVES),1)
COMPILE_ARGS    += -DDUMP_FST
endif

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

ifneq ($(GATES),yes)

# RTL simulation:
SIM_BUILD        = sim_build/rtl
VERILOG_SOURCES += $(V01_REUSED) $(V02_SOURCES)

else

# Gate-level simulation (matches test/Makefile and tt-gds-action gl_test):
SIM_BUILD        = sim_build/gl
COMPILE_ARGS    += -DGL_TEST
ifeq ($(USE_POWER_PINS),1)
COMPILE_ARGS    += -DUSE_POWER_PINS
endif
COCOTB_PLUSARGS += +POWERUP_SEED=$(POWERUP_SEED)
PDK             ?= ihp-sg13cmos5l
PDK_CELL_PREFIX  = $(patsubst ihp-%,%,$(PDK))
PDK_LIBS_REF     = $(PDK_ROOT)/$(PDK)/libs.ref
GL_NETLIST      ?= $(CURDIR)/gate_level_netlist.v
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_io/verilog/$(PDK_CELL_PREFIX)_io.v
# Newer PDK versions ship the UDP (user-defined primitive) models in a separate file
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v
VERILOG_SOURCES += $(GL_NETLIST)

endif

COMPILE_ARGS    += -I$(V02_RTL)
VERILOG_SOURCES += $(CURDIR)/tb_v02.v
TOPLEVEL         = tb_v02
COCOTB_TEST_MODULES ?= test_v02

include $(shell cocotb-config --makefiles)/Makefile.sim

.PHONY: protocols novel dpll_ext chaos paired_dpll hft_real ouch_itch interop gl_randinit
protocols:
	$(MAKE) COCOTB_TEST_MODULES=test_v02_protocols

novel:
	$(MAKE) COCOTB_TEST_MODULES=test_v02_novel

dpll_ext:
	$(MAKE) COCOTB_TEST_MODULES=test_v02_dpll_ext

chaos:
	$(MAKE) COCOTB_TEST_MODULES=test_v02_chaos

paired_dpll:
	$(MAKE) COCOTB_TEST_MODULES=test_v02_paired_dpll

hft_real:
	$(MAKE) COCOTB_TEST_MODULES=test_v02_hft_real_protos

ouch_itch:
	PYTHONPATH="$(REPO_ROOT)/v02/compiler:$(REPO_ROOT)/v02:$(REPO_ROOT)/v02/sw:$(REPO_ROOT)/v02/spec:$$PYTHONPATH" \
		$(MAKE) COCOTB_TEST_MODULES=test_v02_ouch_itch_hft

interop:
	env -u SIM_BUILD -u COCOTB_RESULTS_FILE -u RESULTS_XML $(MAKE) -f Makefile.interop WAVES=$(WAVES)

gl_randinit:
	PYTHONPATH="$(REPO_ROOT)/v02/verif:$(REPO_ROOT)/v02/sw:$(REPO_ROOT)/v02/spec:$$PYTHONPATH" \
		$(MAKE) COCOTB_TEST_MODULES=test_v02_gl_randinit
