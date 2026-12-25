# Changelog — BRAAVOS v0.2 Architecture & Verification Lab

All notable engineering milestones, empirical test results, and branches for the **BRAAVOS** Tiny Tapeout `ttihp27a` / Jane Street Protocol Emulator ASIC Competition project.

---

## [v0.2.0-rc.1] — 2026-12-25 (Wave 4: Pre-Tapeout RTL Fixes, 12 Live RTL Protocols, 2 Autonomous Demos & 4 Silicon Extensions)
Unified release-candidate branch: **`v0.2-integrated`** (combines Wave 4A RC1 RTL fixes + Wave 4B 12 protocols/2 demos + Wave 4C 4 silicon extensions).

- **Track 4A (`wave4/v02-rc1-fixes`, `bcd4d81`) — COMPLETE:**
  - **All 3 Pre-Tapeout RTL Fixes Applied:** (1) P0 Code-SRAM `A_MEN` speculative read enable (**`28 CMOS / 53 NAND → 4 CMOS / 8 NAND`**, `-85.7%`); (2) P1 registered `uo_obs_r` loopback (**full-chip depth `35 CMOS / 71 NAND → 31 CMOS / 65 NAND`**, `-7 CMOS` shallower than proven 60 MHz `v0.1`!); (3) Pin-CLC 8-bit saturating sustain compare (fixes `ERRATA_V02_PIN_FE_CLC_SCNT_WRAP` permanently).
  - **Full Re-Verification Gate (Zero Regressions):** `7/7` core + `9/9` protocols + `24/24` pytest + `5/5` VCD (`0` violations) + **`12/12` Q.E.D. Formal SAT proofs** (`5.93M` vars / `15.97M` clauses, incl. new unbounded `proof_clc_no_wrap`) + **`120/120` Differential Fuzzer (`0` errata hits)** + **`100.00%` Mutation Score (`40/40` killed)** + `9/9` floorplans (`4sram` & `3sram`).
  - **1-Command Tapeout Staging CLI (`v02/physical/stage_tapeout.py`):** Stages a complete 25-file self-contained Tiny Tapeout `ttihp27a` submission directory (`--mode 4sram|3sram`) verified to compile cleanly.
- **Track 4B (`wave4/novel-protocols-and-bridge`, `29c116a`) — COMPLETE (`6/6` PASS, ZERO RTL changes, bringing live RTL protocols to `12` + `2` autonomous demos!):**
  - **Protocol #9 — WS2812B NeoPixel RGB LEDs (`800.000 kHz`):** 8 VLIW insns, **`0.0 ns` timing error (`0` clks)** across 48 bits (`0.400/0.850 µs` & `0.800/0.450 µs`) + `56.23 µs` reset.
  - **Protocol #10 — PS/2 Keyboard/Mouse (Bidirectional OD):** Device→Host `[0x1C, 0xF0, 0x1C]` @ 15 kHz w/ odd parity + Host→Device RTS (`111.0 µs` CLK inhibit + `0xED` + HW ACK + `0xFA`), `0` OD violations across 252,825 clocks.
  - **Protocol #11 — JTAG IEEE 1149.1 TAP Controller:** 1 thread driving all 4 wires @ 3.75 MHz across all 12 TAP states, reading `IDCODE=0x1BA00477`, shifting `IR` & `USER_DR`.
  - **Protocol #12 — NEC IR Remote (`38 kHz` PDM):** Simultaneous baseband envelope + `37.975 kHz` carrier (`0.07%` off 38 kHz, `0` leaks) decoding 32-bit `addr=0x59 / cmd=0x1C`.
  - **Killer Demo #1 — Zero-Host Autonomous `UART ↔ SPI` Hardware Bridge:** 3 threads + Byte-Engine bridging 6/6 bytes live (`UART→SPI = 0.33 µs`, end-to-end `3.42 µs`, `0` host SPI ops after launch).
  - **Killer Demo #2 — Hardware Auto-Baud & Unknown-Protocol RE Engine:** 1 unmodified binary measured two unknown baud rates (`115,200` to `-0.03%`, `921,600` to `+0.16%`) on-chip via Pin-CLC + 24-bit TCAP, reconfigured `T0_DIV` dynamically, decoded `b'BRV2'` & `b'JST!'`, and captured **`755.4×` RLE-compressed** traces.
- **Track 4C (`wave4/novel-silicon-extensions`, `526459b`) — COMPLETE (`4/4` cocotb PASS, `+0` timing depth, `62.79%` total 8×4 die with all 4 combined!):**
  - **Ext 2 (`ext2_thread_xbar_dma`) — PROMOTE (`+1.49%` die, `15` CMOS):** 1-cycle 4×4 cross-thread wakeup/start/trap + autonomous 512-word FIFO↔SRAM Burst DMA at `1.000 w/clk` peak.
  - **Ext 3 (`ext3_tcam_auto_fuzzer`) — PROMOTE (`~+0.90%` net die, `19` CMOS):** TCAM/Pin-CLC hardware-triggered autonomous compliance & security fuzzer (CAN CRC bit-N flip + simultaneous RLE LA capture, SCL-low-synced I2C stretch, auto-rearm pulse shorten).
  - **Ext 1 (`ext1_pin_glitch_filter`) — PROMOTE (`+2.05%` die, `17` CMOS):** 13-pin 60 MHz Majority-3 voter + 2..7-cycle symmetric deglitcher + 0-cycle bypass; 100% rejection of 26 injected EMI spikes.
  - **Ext 4 (`ext4_stream_codec_lut`) — OPTIONAL (`+2.90%` die, `14` CMOS):** Zero-cycle bit-reverser + exhaustive 256/256 IEEE 802.3 4B/5B↔5B/4B + 8 K-symbols + custom 16×6 LUT + PRBS-7/15 scrambler.

---

## [v0.2.0-beta.1] — 2026-12-25 (Wave 3: Full 8-Protocol v0.2 RTL, 100% Mutation Score, 11 Q.E.D. Formal Proofs & Multi-SRAM Physical Readiness)
Unified integration branch: **`v0.2-integrated`** (combines Wave 3A + 3B + 3C cleanly on top of `track2/v0.2-hybrid`).

- **Track 3A (`wave3/v02-full-protocols`, `635e994`) — COMPLETE:**
  - **All 8 Target Protocols + RP2350 Loader PASS live in `iverilog`/`cocotb` on real `v02/rtl/*.v` + behavioral IHP SRAM models (`9/9` + `6/6` core + `16/16` pytest, `0` RTL bugs exposed, `0` OD/contention/power-on glitches):**
    - UART Full-Duplex (115200 baud + 1.5 Mbps), SPI Modes 0–3 (3.75 MHz, 0 power-on glitches), Full I2C Ctrl+Tgt (375 kHz, 1-cyc TCAM ACK, 2 µs stretch, 1-cyc Pin-CLC STOP), CAN 2.0A (1.000 Mbps, 0 jitter, 5 stuff bits, live HW CRC-15 `0x6A9F`, RX syndrome `0x0000`, 1-cyc TCAM arb kill), USB 1.1 LS (1.500 Mbps NRZI + 6-ones stuffing + HW CRC-16 + 80-cyc SE0 + 0-contention dynamic `OE` turnaround + RX ACK + Pin-CLC SE0 trap), 10BASE-T Ethernet FD (10.000 Mbps on `[0,1,2]`, 384/384 valid diff-Manchester cycles + dual HW CRC-32), ARM SWD (ADIv5 `0x2BA01477`, 0 contention), and 1-Wire (real 60 MHz 480 µs Reset + 6/60 µs slots on 24-bit timer = 2,102.7 µs, zero wrap).
  - **RP2350 MicroPython Host Loader (`v02/sw/rp2350_loader.py`):** Verified bit-exact against `braavos_host_spi.v` in RTL, capturing live RLE LA traces (`47.3×` compression) with sigrok CSV export.
- **Track 3B (`wave3/v02-verif-and-formal`, `5439592`) — COMPLETE:**
  - **100.00% Parallel RTL Mutation Score (`40/40` KILLED, `0` SURVIVED, `+70.00 pp` lift from `30.00%` baseline):** `braavos_v02_barrel_core.v` (`16/16`), `braavos_v02_pin_fe.v` (`12/12`), `braavos_v02_la_fuzzer.v` (`12/12`) across `test_v02.py` + `test_v02_mutkill.py` + differential fuzzer + Yosys MiniSAT formal proofs.
  - **11 / 11 Formal Mathematical SAT Proofs PROVEN Q.E.D. (`Yosys 0.33 MiniSAT`, `5.80M` vars / `15.60M` clauses, `0` counterexamples):** Unbounded all-$2^N$-state Open-Drain electrical safety (core + pin_fe + TCAM), 10BASE-T Differential Manchester safety across all 65,536 symbolic 16-bit payloads (closing v0.1's `0x52` SAT counterexample!), 1-cycle TCAM/Pin-CLC latency across symbolic TDM wheels, RLE LA counter/SRAM-511 bounds, and 3-slot `[0,1,2]` zero-hazard determinism.
  - **Constrained-Random Differential Fuzzer (`120/120` multi-thread programs, `14,640` cycles, `322,080` signal checks, `91,744` OD checks):** Caught a genuine 7-bit sustain-counter wrap erratum (`ERRATA_V02_PIN_FE_CLC_SCNT_WRAP`, `braavos_v02_pin_fe.v:305`) on steady-high Pin-CLC inputs with documented 1-line 8-bit fix.
  - **Independent VCD Wire Verification (`5/5` PASS, `0` violations):** Full-chip `tt_um_lucasew0_braavos_v02` VCDs verified for 10BASE-T (SFD + CRC-32 + TP_IDL), SPI Mode 0 (**0 power-on glitches** across 6,733 cycles), I2C + TCAM ACK + OD `I6`, UART (0 jitter), and ARM SWD (0 contention) + 4 sigrok-compatible CSVs exported.
- **Track 3C (`wave3/v02-physical-sram`, `13dcfda`) — COMPLETE:**
  - **Multi-SRAM PDN Plugin Audit (`v02/physical/PDN_AUDIT.md`):** Found **5 critical/high multi-SRAM bugs** in upstream `odb_stripes.py` (including Pass-2 clobbering Pass-1 power stripes on stacked SRAMs and global `sram_cols` union masking misalignment shorts) + 5 findings in `irdrop_lef.py`/`librelane_plugin_sram_pdn.py`; delivered verified multi-SRAM drop-ins (`5/5` unit tests PASS).
  - **Validated 8×4 Floorplans (`config_4sram.json`, `config_3sram.json`, `info_v02.yaml` + SVG maps):** Exact `lcm(0.48, 44.96) = 134.88 µm` lattice alignment (`0.000 µm` PDN error, `9/9` validator checks PASS on both 4-SRAM & 3-SRAM, `1112 × 703 µm` central stdcell sea).
  - **Yosys `ltp` Timing-Depth Audit:** Flattened `v0.2` top is **shallower than proven 60 MHz `v0.1` (`35 CMOS / 71 NAND` vs `38 CMOS / 77 NAND`)**; caught 1-line P0 SRAM `A_MEN` setup fix (`28 → ~4` CMOS gates, +3.5–4.5 ns slow-corner margin) + built `≤25`-line LibreLane summary parser (`3/3` tests PASS).

### Next Pre-Tapeout Fixes Identified by Wave 3 (2 One-Line RTL Patches Before First 60 MHz Hardening)
1. `v02/rtl/braavos_v02_barrel_core.v:241–242` (P0 Timing, from Wave 3C): Remove `!if_killed_by_ex` from `sram_{lo,hi}_men` (keep on `id_valid`) to cut SRAM `A_MEN` setup depth from `28 → ~4` CMOS gates (+3.5–4.5 ns slow-corner margin).
2. `v02/rtl/braavos_v02_pin_fe.v:305` (Erratum, from Wave 3B fuzzer): Widen `clc_scnt[i] + 7'd1` comparison to 8-bit saturating so steady-high Pin-CLC inputs never wrap at 128 cycles.

---

## [v0.2.0-alpha.2] — 2026-12-25 (Wave 2: v0.2 Hybrid RTL, v0.1 Safety-Net Fixes & Verification Factory)
### Added & Verified
- **`track2/v0.2-hybrid` (`9900261`):**
  - Single-source-of-truth ISA/CSR spec (`v02/spec/isa_spec.py` → auto-generated `braavos_v02_defs.vh` & `v02_defs.py`) + 32-bit VLIW Python assembler (`v02_asm.py`).
  - Synthesizable Verilog-2005 RTL (`v02/rtl/`): Barrel-Threaded 32-bit VLIW Core (`512×32` dual-SRAM), 60 MHz Pin Front-End (`4× Pin-CLC` + `6-rule Wildcard TCAM Reflex` + `24-bit Timestamps`), and Dedicated-SRAM 60 MHz RLE Logic Analyzer & Deterministic Glitch Fuzzer.
  - **Live RTL Simulation (`v02/test/`):** **6/6 PASS** (full-duplex 10BASE-T @ 10.00 Mbps w/ 192/192 valid diff-Manchester cycles + CRC-32; 60 Mbps NRZ turbo; dynamic-`OE` SWD turnaround w/ 0 contention; 1-cycle Pin-CLC & TCAM reactions; 31.92× lossless RLE capture + 1-cycle glitch injection).
  - **Yosys Area Gate (`v02/synth_check.ys`):** **`-23.8%` weighted gate equivalents (`-28.4%` cells, 0 latches)** vs. v0.1 → **~55.0% calibrated 8×4 die utilization** including 4× IHP SRAM macros.
- **`track1/v0.1-bugfixes` (`dcc7343`):**
  - Patched all 3 fatal v0.1 RTL bugs in `src/braavos_bit_engine.v` with zero CSR/ISA breaking changes: diff-Manchester Phase-0 inversion, half-period DPLL/`resync` reload, and automatic inter-bit stuff-replay duration.
  - Verified **8/8 baseline + 6/6 new bugfix tests PASS** (`+3.33%` Yosys cells, 0 warnings, 0 unintended latches).
- **`track3/verification-factory` (`744389a`):**
  - Integrated upstream SPI/I2C wire checkers + 4 new checkers (`vcd_verify.py`, 219/219 unit tests); caught a real SPI power-on glitch (`R2`/`R7`/`R10`) missed by `test/test.py`.
  - Parallel 36-mutant RTL mutation-testing runner (`mutate_rtl.py`): measured v0.1 baseline **Mutation Score = `55.56%`** (`20/36` killed, 16 blind spots documented).
  - Constrained-random differential fuzzer (`fuzz_bit_engine.py`): verified **21,954 cycles / 9,052 instructions** (`0` discrepancies) and killed `5/5` raw-core surviving mutants (`→ 69.44%`).
  - Yosys MiniSAT formal proofs (`formal/run_formal.py`): proved Open-Drain safety (unbounded), FIFO ordering (BMC-12), and 1-tick NRZI bijection **Q.E.D.**, and automatically discovered formal SAT counterexamples (`0x52`, `0xC1`) for v0.1's Manchester & stuffing bugs.

---

## [v0.2.0-alpha.1] — 2026-12-25 (Wave 1: Live v0.1 Pain-Test, 6-Architecture Bake-Off & Team Brief PDF)
### Added & Verified
- Created public lab repo `Kaenyne/braavos-v0.2-lab` preserving unmodified `v0.1-baseline`.
- **`experiments/pain_test/`:** Empirically reproduced 3 fatal v0.1 RTL bugs (half-width TX stuff bits + silent RX corruption, missing diff-Manchester Phase-0, DPLL tick starvation) + 10BASE-T EOF/duty wall + 4/5 realistic protocols overflowing the 32-word store.
- **`experiments/arch_lab/batch1/` & `batch2/`:** Built and benchmarked 6 cycle-accurate 60 MHz architecture simulators across 8 closed-loop protocols (`C1 VLIW+CLC`, `C2 SRAM-FSM`, `C3 XMOS Timestamp + RLE LA/Fuzzer`, `C4 Barrel-Threaded VLIW — Winner`, `C5 16-Tile Micro-CGRA`, `C6 Match-Action TCAM`).
- **`docs/BRAAVOS_v0.2_Exploration_Brief.pdf`:** Published 6-page formatted team brief with block diagrams, 3-slot TDM wheel diagram, and parallel roadmap.

---

## [v0.1-baseline] — 2026-12-24 (Upstream Snapshot)
- Upstream `lucasew0/ttihp-js-asic@v0.1-baseline` (`a477263`): BRAAVOS dual-plane v0.1 RTL, 8/8 passing baseline cocotb tests, hardened at 60 MHz (~53% die util., 1× IHP SRAM).
