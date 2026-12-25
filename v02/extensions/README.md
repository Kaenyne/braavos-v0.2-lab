# BRAAVOS v0.2 standalone extensions (experimental)

This directory contains four standalone Verilog-2005 peripheral prototypes evaluated as
candidate additions on top of baseline BRAAVOS v0.2. None of these modules are wired into
`v02/rtl/braavos_v02_top.v`. They are kept separate until baseline v0.2 completes LibreLane
place-and-route and closes 60 MHz static timing across corners.

| Module | Function | Weighted GE | Est. 8x4 die delta | FFs | Depth (CMOS / NAND) |
|---|---|---:|---:|---:|---:|
| `ext1_pin_glitch_filter.v` | 13-pin Majority-3 + 2..7-cycle symmetric deglitcher with 0-cycle bypass | 2,391 | +2.05% | 185 | 17 / 33 |
| `ext2_thread_xbar_dma.v` | 4x4 1-cycle thread event crossbar and 512-word FIFO-to-SRAM burst DMA | 1,746 | +1.49% | 124 | 15 / 30 |
| `ext3_tcam_auto_fuzzer.v` | TCAM/Pin-CLC-triggered multi-pin fault injector and SCL-synced stretcher | 1,564 | +1.34% | 114 | 19 / 39 |
| `ext4_stream_codec_lut.v` | 0-cycle bit-reverser, 4B/5B-5B/4B codec, 16x6 LUT, and PRBS-7/15 | 3,386 | +2.90% | 163 | 14 / 30 |
| `braavos_v02_ext_bundle_top.v` | Combined synthesis wrapper (baseline v0.2 + all four modules) | +9,088 | +7.78% | +588 | 35 / 73 (+0) |

Notes:

- Area figures come from `yosys -s v02/extensions/synth_extensions.ys` (Yosys 0.33, generic
  NAND/NOT mapping, weighted `NAND=1.0`, `NOT=0.67`, `DFF=4.5`, calibrated against v0.1's
  48.5% standard-cell post-P&R utilization). All modules synthesize with 0 latches.
- `ext3_tcam_auto_fuzzer.v` replaces the baseline software-triggered fuzzer logic (~500 GE) if
  integrated in place, reducing its net area to roughly 1,050 GE (+0.90% die).
- Simulation: `make -C v02/extensions` runs 4 cocotb unit tests (`test_extensions.py`) against
  the behavioral IHP SRAM model, `src/braavos_fifo.v`, and `v02/rtl/braavos_v02_la_fuzzer.v`
  (4/4 passing).
