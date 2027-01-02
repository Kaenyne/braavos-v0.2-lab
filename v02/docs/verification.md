# BRAAVOS v0.2 / v0.3 / v0.4.1 Verification Report

> **Active Release (`v0.4.1`, `CSR_HW_REV = 0x0401`):** Frozen silicon `v0.4.1-silicon` → `734b7c4`
> (original Cloud CI GDS Run `53101752250` `53/53` PASS; historical release tag `v0.4.1` at
> `95842ac` never moved; GDS reverification Run `53217822005` on `6b52869`, `4/4` green). See
> **Section 13** below, [`docs/RELEASE_MANIFEST.md`](../../docs/RELEASE_MANIFEST.md),
> [`docs/EVIDENCE_LEDGER.md`](../../docs/EVIDENCE_LEDGER.md) Section 3.6,
> [`docs/KNOWN_LIMITATIONS.md`](../../docs/KNOWN_LIMITATIONS.md), and
> [`docs/HISTORY.md`](../../docs/HISTORY.md) for the authoritative, artifact-bound `v0.4.1`
> receipts (`53/53` strict sign-off, `93,446/93,446` `100%` 3-corner SDF, `4,433/4,433` routed
> PDK `RTL === GL`, `16/16` routed CDC, `41/41` + `9/9` formal SAT, `1,040/1,040` hostile + niche
> + deep fuzzing, `540/540` `.bproto` diff-fuzz, `1,200`-flip software Lockstep Twins, `fastTri`
> `84/160`, `5/5` headline suite parity, and FPGA peer-bench `--sim`). Sections 1–12 preserve the
> historical `v0.2`/`v0.3` verification baseline.

Historical `v0.2`/`v0.3` baseline status: RTL simulation (`69` CI cocotb tests covering core protocols, 10 non-list/HFT real
protocols, 4-thread concurrency, 5 third-party MIT Verilog IP interop tests, and 15 compiled
`.bproto` v2 programs), strict lint (`0` warnings), `37/37` formal SAT proofs across all 11
v0.2/v0.3 + reused v0.1 RTL blocks, formal RTL-to-Gate-Level equivalence (`13/13` targets,
`9,405/9,405` `$equiv` cells proven, `0` unproven), differential barrel fuzzing (`152/152`),
Full-SoC Byte-Engine/Mailbox/CRC/4-master-arbiter differential fuzzing (`125/125`, `2.85M`
cycles), compiler translation validation + v1/v2 targeted adversarial fuzzing (`145 + 140 + 120`
valid, `30 + 44 + 40` negative, `20` real compiler bugs fixed), `30/30` compiler mutation
testing, blinded 7D random-protocol benchmarking (`300/300` 5-seed + `504`-protocol 9-seed
adversarial sweep + `28/28` exact `+/-1`-cycle boundary probes), DPLL Shmoo characterization
(`255` runs), adversarial chaos contention stress (`4/4`), wire-level VCD checks (`5/5`),
full-chip `86/86` RTL mutation testing, post-synthesis gate-level randomized flop-init
simulation (`4,309` FFs across 6 power-up modes + `8/8` pin/CSR-only `test_v02.py`), and
**5/5 third-party MIT Verilog IP interop directly on the flattened gate-level netlist**
(`4,309/4,309` flops randomized), and **historical pre-v0.4 stock 4-SRAM LibreLane Run 4 (`9f7c47a`: 60 MHz closed
in all 3 corners, 0 SRAM slew, 10/10 Tiny Tapeout precheck, 0 KLayout DRC/IHP antenna/LVS,
8/8 post-layout PDK `GATES=yes` PASS)**. See Section 12 for physical status and Section 13 for `v0.4.1` receipts.

Toolchain: Icarus Verilog 12.0 (RTL and Yosys GL; Tiny Tapeout iverilog 13 for PDK `GATES=yes`),
Verilator 5.020, cocotb 2.1.0, Yosys 0.33 (MiniSAT `sat -verify`, `read_verilog -formal`, and
`equiv_make`/`equiv_induct`), and the behavioral IHP `RM_IHPSG13_1P_512x16_c2_bm_bist` SRAM
model (`test/sram_model/`).

## 1. Summary scorecard

| Check | Command | Result | Artifact |
|---|---|---|---|
| Strict RTL lint | `verilator --lint-only -Wall -Wno-DECLFILENAME ...` and `iverilog -g2005 -Wall ...` | 0 warnings, 0 errors | `.github/workflows/v02_verify.yaml` |
| Core RTL & post-layout PDK GL suite (pin/CSR-only, incl. `FLOW_RPT`) | `make -C v02/test WAVES=0` (and `GATES=yes`) | 8/8 RTL + **8/8 post-layout PDK GL** (seeds 1 & 42) | `v02/physical/results/2026-12-26_4sram_v03_run4/` |
| Core protocol suite (8 protocols + USB RX + RP2350 loader) | `make -C v02/test protocols WAVES=0` | 10/10 pass | `v02/test/test_v02_protocols.py` |
| Novel protocol & demo suite (4 protocols + 2 demos) | `make -C v02/test novel WAVES=0` | 6/6 pass | `v02/test/test_v02_novel.py` |
| DPLL & integrated Extensions 1-3 suite | `make -C v02/test dpll_ext WAVES=0` | 5/5 pass | `v02/test/test_v02_dpll_ext.py` |
| Adversarial chaos contention storm | `make -C v02/test chaos WAVES=0` | 4/4 pass | `v02/test/test_v02_chaos.py` |
| Paired two-device comparator + drifting DPLL suite | `make -C v02/test paired_dpll WAVES=0` | 5/5 pass | `v02/test/test_v02_paired_dpll.py` |
| HFT adversarial, non-list real protocols & 4-thread concurrency | `make -C v02/test hft_real WAVES=0` | 11/11 pass (0 probes) | `v02/test/test_v02_hft_real_protos.py` |
| Third-party MIT Verilog IP interop (UART/I2C/SPI/Ethernet) | `make -C v02/test interop WAVES=0` (and `GATES=yes`) | 5/5 RTL pass + **5/5 flat GL pass** (`4,309` FFs) | `v02/verif/interop_gl_results.json` |
| Compiled `.bproto` v2 live RTL suite | `make -C v02/compiler WAVES=0` | 15/15 pass | `v02/compiler/test_compiler_rtl.py` |
| Python SW, assembler, compiler, PDN & log-parser unit tests | `pytest -v v02/sw/ v02/compiler/test_compiler_unit.py v02/physical/test_pdn_v02.py v02/physical/test_parse_librelane_summary.py` | 137/137 pass (40 + 16 + 69 + 5 + 7) | `v02/sw/`, `v02/compiler/`, `v02/physical/` |
| Formal SAT proofs (all 11 v0.2/v0.3 + v0.1 RTL blocks) | `python3 v02/verif/formal/run_formal_v02.py` | 13/13 harnesses; **37/37 Q.E.D.** (`8.92M` vars, `24.04M` clauses) | `v02/verif/formal_v02_results.json` |
| Formal RTL === Gate-Level equivalence (`equiv_induct`) | `python3 v02/verif/formal/run_equiv_gl.py` | **13/13 proven** (12 submodules + top; **9,405/9,405** `$equiv` cells, 0 unproven) | `v02/verif/formal/equiv_gl_results.json` |
| Extended barrel differential fuzzer | `python3 v02/verif/fuzz_v02_barrel.py` | 152/152 pass, 445,056 checks, 0 mismatches | `v02/verif/fuzz_v02_results.json` |
| Full-SoC Byte-Engine, Mailbox, CRC & 4-Master Arbiter fuzzer | `python3 v02/verif/fuzz_v02_soc.py` | **125/125 pass**, `2.85M` cycles, `34,007` BE insns, 0 mismatches | `v02/verif/fuzz_v02_soc_results.json` |
| Blinded 7D random-protocol benchmark (5 seeds) | `python3 v02/verif/proto_space_bench.py --multi-seed` | 300/300 interior + 25/25 pairs pass; 10/10 probes rejected (100% frontier) | `v02/verif/proto_space_results.json` |
| Expanded adversarial protocol-space sweep (9 fresh seeds) | `python3 v02/verif/proto_space_adversarial.py --workers 3` | 504/504 compiled (499/504 RTL, 99.01%); 53/54 tuples (16/16 3-way, 8/8 4-way); 28/28 exact `+/-1`-cyc probes | `v02/verif/proto_space_adversarial_results.json` |
| Compiler translation validation + v1/v2 adversarial fuzzing | `test_fuzz_compiler_rtl`, `fuzz_compiler_adversarial.py`, `fuzz_compiler_v2.py` | 145/145 + 140/140 + **120/120** valid RTL pass; 30 + 44 + **40** neg rejected; **20 bugs fixed total** | `v02/verif/fuzz_compiler_v2_results.json` |
| Compiler mutation testing (all 5 passes + v2 features) | `python3 v02/verif/mutate_compiler.py` | **30/30 killed (100.0%)**, 0 survivors | `v02/verif/mutation_compiler_results.json` |
| DPLL Shmoo characterization | `python3 v02/verif/dpll_shmoo.py` | 255 live 32B runs; 248/255 (97.25%) analytical match | `v02/verif/dpll_shmoo_results.json` |
| Independent wire-level VCD checks | `python3 v02/verif/vcd_verify_v02.py` | 5/5 pass, 0 violations | `v02/verif/vcd_verify_v02_results.json` |
| Full-chip parallel RTL mutation testing (all 8 v0.2/v0.3 modules) | `python3 v02/verif/mutate_v02.py --workers 4` | 86/86 killed (100.0%), 0 survivors, 0 errors | `v02/verif/mutation_v02_results.json` |
| Post-synthesis GL sim w/ randomized flop init (`4,309` FFs) | `python3 v02/verif/synth_gl_randinit.py --workers 3` | 18/18 pass across 6 power-up modes (4 seeds + ALL1 + ALL-X), 0 X-leakage | `v02/verif/synth_gl_randinit_results.json` |

## 2. RTL simulation suites (`v02/test/` and `v02/compiler/`, 69 CI cocotb tests)

All 69 cocotb RTL tests run against `tt_um_lucasew0_braavos_v02` and four instances of the
behavioral IHP `512x16` SRAM model at 60 MHz. Testbenches enforce three wire-safety invariants
on every clock cycle: zero power-on pin glitches on idle-high signals, zero open-drain
`uio_oe & uio_out` violations, and zero half-duplex bus contention cycles (`uio_oe & uio_ext_oe`).

- **Core suite (`test_v02.py`, 8/8, 100% external pin and Host SPI CSR checks):** Host SPI + all
  4 SRAM macros and CSRs (`G_ID = 0xC402`), full-duplex 10BASE-T on `[0,1,2]` with hardware
  CRC-32, SWD half-duplex turnaround + Pin-CLC0 2-cycle sustain trap, 6-rule TCAM 1-cycle
  overrides (I2C ACK and CAN arbitration kill), RLE logic analyzer capture (31.9x compression) +
  1-cycle glitch injection, 60 MHz single-thread `RPT` mode + 4-thread concurrency, steady-high
  Pin-CLC saturation regression (>400 cycles, sustain 4 and 127, 0 spurious re-triggers), and
  `FLOW_RPT` commit-rollback across `FLOW_WAIT`, `dly > 0`, and 1-instruction bodies on all 4
  TDM wheels (`test_08_rpt_wait_delay_single_inst_all_wheels`). All 8 tests contain zero
  `dut.user_project.*` probes and also pass 8/8 on the flattened 35,379-cell gate-level netlist.
- **Core protocols (`test_v02_protocols.py`, 10/10):** Full-duplex UART (115.2 kbaud including
  +/-1.5% sender clock drift stress and 1.5 Mbps), SPI modes 0-3 (3.75 MHz, 0 power-on glitches),
  full I2C controller + re-entrant target with on-chip 7-bit address matching (single loaded
  image ACKs `0x50` + multi-byte data + 2.0 us clock stretch and NACKs `0x51`, with 1-cycle
  Pin-CLC STOP), CAN 2.0A (1.0 Mbps, uniform 60-cycle bit width across 5 stuff bits, byte-engine
  hardware CRC-15 `0x6A9F`, RX syndrome `0x0000`, 1-cycle TCAM arbitration kill), USB 1.1
  Low-Speed TX + turnaround ACK (1.5 Mbps NRZI + 6-ones stuffing + CRC-16 `0x9F3F` + 80-cycle
  SE0) plus standalone USB 1.1 LS RX (`test_05b`: on-chip NRZI decode + 6-ones destuffing +
  live hardware CRC-16 `0xB001` check and bad-CRC rejection across variable-length stuffed
  packets), full-duplex 10BASE-T across all 3 initial arrival phases (`phase_offset = 0, 1, 2`,
  10.0 Mbps, 384/384 active cycles with `l1 == ~l0`, dual hardware CRC-32), ARM SWD ADIv5 DPIDR
  read (`0x2BA01477`), 1-Wire at real 60 MHz timings (480 us reset, 6/60 us slots, 24-bit timer
  past 2.1 ms without wrap), and bit-exact RP2350 host loader verification against
  `braavos_host_spi.v`. All byte-engine programs assemble via `sw/braavos/byteasm.py`.
- **Additional protocols and demos (`test_v02_novel.py`, 6/6, zero RTL changes):** WS2812B
  800 kHz LED protocol (0.0 ns timing error on `[0,1,2]`), bidirectional open-drain PS/2
  (15 kHz, 0 OD violations across 252,825 cycles), 4-wire IEEE 1149.1 JTAG TAP controller
  (3.75 MHz, 12 TAP states, `IDCODE = 0x1BA00477`), 38 kHz NEC IR remote (`37.975 kHz` carrier,
  0 leaks), autonomous zero-host UART-to-SPI bridge (3 threads + byte-engine, 6/6 bytes
  streamed), and on-chip auto-baud measurement across 115.2 kbaud and 921.6 kbaud using Pin-CLC
  + 24-bit `TCAP` + RLE capture.
- **DPLL and integrated extensions (`test_v02_dpll_ext.py`, 5/5):** 64-byte (512-bit) drifting
  10BASE-T Ethernet (+/-1.5% and +500 ppm with arbitrary initial phase, HW CRC-32 `0x68E54A06`,
  0 bit slips), 32-byte stuffed USB 1.1 LS NRZI (+/-1.5% drift = 4.58 bit periods accumulated,
  17 stuff bits stripped, HW CRC-16 `0xB001`), Ext1 Majority-3 glitch rejection & 0-cycle bypass,
  Ext2 1-cycle 4x4 `FLOW_EVT` crossbar & dual-channel FIFO/SRAM burst DMA, and Ext3 TCAM-triggered
  delayed fault injection with simultaneous RLE LA capture.
- **Adversarial chaos contention storm (`test_v02_chaos.py`, 4/4):** Simultaneous 4-master
  single-port SRAM #3 storm (Host SPI bursts + Ext2 DMA CH0 + Ext2 DMA CH1 + live Byte-Engine
  executing checksums + concurrent T0/T1 wire stream, 0 lost bytes, 0 corrupted words), +/-1.5%
  drifting + +/-1-cycle jitter 32B USB frames under 308 1-to-2-cycle EMI spikes filtered by Ext1
  alongside concurrent DMA traffic, mid-packet TCAM->Ext3 fault injection with synced RLE capture
  and clean next-frame recovery, and 4-thread `FLOW_EVT` wake ring + Pin-CLC/TCAM + continuous
  Host SPI polling across 3 dirty-state hard resets (0 bus contention cycles).
- **Paired two-device comparator + drifting DPLL (`test_v02_paired_dpll.py`, 5/5):** Lockstep
  comparison via `braavos_pair.v` (CSRs `0x150..0x154`) across oppositely drifting 64-byte
  10BASE-T Ethernet (`+1.0%` vs `-1.0%`), 32-byte stuffed USB 1.1 LS (`+1.5%` vs `-1.5%` + 61
  EMI spikes rejected by Ext1), exact single-bit fault localization (`Fault 1` data mismatch,
  `Fault 2` overrun, `Fault 3` skew timeout) in a 12-byte SPI verdict burst, and sticky fault
  freeze verification.
- **HFT adversarial, non-list real protocols & 4-thread concurrency (`test_v02_hft_real_protos.py`,
  11/11, zero internal probes):**
  1. *MIL-STD-1553:* 1.000 Mbps differential Manchester II with exact 90-cycle illegal `1.5T`
     Command (`+1.5T/-1.5T`) and Data (`-1.5T/+1.5T`) sync pulses discriminated on-chip by
     Pin-CLC0/1 + 4-rule TCAM FSM, 16-bit payload + odd parity (parity computed by host).
  2. *DMX512 (ANSI E1.11):* 250.0 kbaud 8N2 with real `92.0 us` TX / `88.0 us` RX BREAK,
     `12.0 us` / `8.0 us` MAB, Start Code `0x00`, and 24 continuous dimmer slots via Dual-Ch DMA.
  3. *Philips I2S digital audio:* 1.500 MHz BCLK (`40/40` clks, 0-cycle jitter, 50.0% duty),
     exact 1-BCLK Philips LRCLK delay, 16-bit stereo L/R TX + RX DMA.
  4. *QSPI 4-bit parallel nibble mode:* Seamless 1-bit SPI opcode/address (`0x32` Write, `0x6B`
     Read) switching mid-transaction via 1-cycle Ext2 crossbar start into 4-bit parallel nibble
     TX/RX (`7.50 Mbps` Quad across `IO0..IO3`, 0 contention cycles; host bit-slices 4 lanes).
  5. *LIN 2.2A:* 100 kbps fast-mode (5x faster than standard 19.2 kbps for sim speed) open-drain
     14-bit dominant BREAK + `0x55` Sync + PID + Enhanced Checksum (host-computed) + hardware
     DPLL0 lock on a `+1.69%` drifted master (`trim = +1`).
  6. *IEEE 1588v2 Layer-2 Ethernet PTP:* Full 14-byte Layer-2 Ethernet MAC header (`8B` Pre+SFD +
     `6B` PTP multicast DstMAC `01:1B:19:00:00:00` + `6B` SrcMAC + `2B` EtherType `0x88F7`) +
     PTPv2 header on MII. Pin-CLC2 locks on SFD (`0xD`), Thread 0 counts all 24 MAC nibbles, and
     a 6-rule TCAM FSM validates all 16 bits of `0x88F7` before timestamping only `messageType ==
     0x0` (`Sync`, `src = 0xA4`) at `16.67 ns` resolution with **0-cycle (`0.00 ns`) delta jitter**
     across 4 prime-spaced frames; explicitly rejects IPv4 (`0x0800`), 1-bit-off EtherType
     (`0x88E7`), and PTP `Follow_Up` (`0x8`) decoys (`hit_mask` bit 4 = 0, state reset to 0).
  7. *NASDAQ ITCH/OUCH two-tier hybrid risk engine:* Tier-1 deterministic **3-cycle (`50.00 ns`)**
     hardware TCAM `KILL_SWITCH` (`uio[7]=1`) + Thread 0 hardware trap on catastrophic fat-fingers
     (`Shares >= 32,768`), paired with Tier-2 all-4-thread `DATA[3:0]` capture + on-chip 16-bit
     Byte-Engine exact numeric comparison (`Shares > 25,000`). Verified live across 4 orders:
     `1,000` (pass), `24,576` (pass), `25,088` (caught on-chip by Byte-Engine: `0xDEAD` Mailbox +
     `HOST_IRQ` `uo_out[6]=1`), and `36,864` (killed in `50.00 ns` by Tier-1 TCAM).
  8. *IEEE 802.3 Clause 22 MDIO:* Exact 2.500 MHz MDC, 32-bit preamble, bidirectional `TA` Hi-Z
     turnaround, Write + Readback + BMSR Read against live PHY BFM with 0 bus contention cycles.
  9. *IRIG-B ternary 2:5:8 PWM:* Exact `20%/50%/80%` duty ratios (600x time-scaled to `1,000`
     clks/symbol for simulation) with an 11-symbol unaligned mid-frame prefix containing an
     isolated decoy `'P'` before `P0 -> Pr`; Thread 1 hunts on-chip (in RTL simulation) for the double-marker
     `P0 -> Pr` frame boundary, rejects the isolated decoy `'P'`, and decodes BCD `14:37:52`.
  10. *8b/10b running-disparity line coding + dual-polarity K28.5 comma:* 5.00 Mbps 10-bit
      framing; Pin-CLC0 (`5 ones`) and Pin-CLC1 (`5 zeros`) lock on **both** `K28.5(RD-)` (3-bit
      misaligned) and `K28.5(RD+)` (7-bit misaligned); on-chip Byte-Engine with compact `64w`
      6b->5b + `16w` 4b->3b LUTs in SRAM #3 decodes bytes and enforces strict running disparity
      at wire speed (`~106 clks/symbol < 120 clks/symbol`), catching an injected wrong-polarity
      RD violation (`0xEE03` in SRAM #3 + `HOST_IRQ=1`).
  11. *True 4-thread simultaneous concurrency:* All 4 threads launched on the exact same cycle
      (`G_CTRL = 0x0F`): T0 UART 1.50 Mbps DMA TX + T1 full-duplex SPI 1.875 MHz + T2 Clause-22
      MDIO Read 2.50 MHz (0 contention) + T3 OUCH risk-filter with `50.00 ns` Kill-Switch firing
      mid-flight (`1,103`-cycle 4-way overlap, `15.250 Mbps` aggregate, 0 crosstalk).
- **Third-party MIT Verilog IP interoperability (`test_v02_interop.py`, 5/5):** Eliminates
  self-grading bias by wiring BRAAVOS pins directly in `iverilog` (`tb_v02_interop.v`) to 9
  unmodified MIT-licensed upstream Verilog files vendored with exact commit SHAs and SHA-256
  hashes under `v02/test/third_party/`:
  - `alexforencich/verilog-uart` (`1b867e5`): bidirectional full-duplex at 115.2k, 500k, and
    1.5M baud (0 frame/overrun errors).
  - `alexforencich/verilog-i2c` (`a65be40`): true wired-AND open-drain bus in both roles
    (BRAAVOS controller <-> Forencich `i2c_slave` with 160-cycle SCL clock stretching +
    Repeated-START; Forencich `i2c_master` 375 kHz <-> BRAAVOS target with 1-cycle TCAM ACK and
    NACK; 0 `!(oe & out)` violations).
  - `nandland/spi-master` (`1ab5819`): full-duplex across all 4 CPOL/CPHA modes (0..3), 0
    contention cycles.
  - `alexforencich/verilog-ethernet` (`77320a9`, `axis_gmii_rx` + `lfsr`): independently verified
    BRAAVOS's 76-byte 10BASE-T Ethernet frame + live hardware CRC-32 FCS and rejected 1-bit
    faults in both payload and FCS.
  - 3-core simultaneous interop: UART + I2C + SPI running concurrently across `861` overlapping
    clocks with 0 errors.
- **Compiled `.bproto` v2 live RTL suite (`v02/compiler/test_compiler_rtl.py`, 15/15):**
  End-to-end live RTL verification of `uart_fd` (115.2k and 1.5 Mbps), `spi_mode0`,
  `eth_10baset_fd`, `ws2812b`, `arm_swd`, `i2c_tcam_clc`, plus 8 Compiler v2 tests covering
  `dpll`/`wait_dpll` auto-fusion, `glitch_filter`, `event` crossbar + `dma`, `pair_compare`,
  `auto_fuzzer`, arbitrary `L <= 8` asymmetric TDM wheels, and user counters (`counter`/`dec_nz`).

## 3. Formal SAT proofs (`v02/verif/formal/run_formal_v02.py`, 37/37 Q.E.D.)

Thirteen formal harnesses covering **all 11 RTL modules** (all 8 v0.2/v0.3 modules plus all 3
reused v0.1 blocks: `braavos_fifo`, `braavos_byte_engine`, and `braavos_crc`) pass
`yosys -p "read_verilog -formal ...; prep"` (13/13) and all **37 MiniSAT proofs (`sat -verify`)**
finish Q.E.D. (**8,919,402 total SAT variables, 24,044,730 total clauses, 0 counterexamples**):

| Proof key | Scope | Method | Verdict |
|---|---|---|---|
| `proof1a_od_core_unbounded` | `od_mask==4'hF` implies `!(lane_oe_flat & lane_out_flat)` | Unbounded (all states), `barrel_core` | Q.E.D. |
| `proof1b_od_pinfe_tcam_unbounded` | OD-safe lanes and TCAM overrides imply `!(fe_uio_oe & fe_uio_out)` | Unbounded (all states), `pin_fe` | Q.E.D. |
| `proof1c_od_combined_bmc8` | Combined core + crossbar + TCAM OD safety under symbolic ops | BMC-8 | Q.E.D. |
| `proof2_diff_manchester_v02_bmc36` | 10BASE-T TX `oe==2'b11` and `l1==~l0` on both phases (all 65,536 payloads) | BMC-36 | Q.E.D. |
| `proof3_tcam_clc_1cycle_latency` | TCAM override/trap and Pin-CLC trap assert in 1 clock across symbolic wheels | BMC-18 | Q.E.D. |
| `proof4a_la_blackbox_bmc14` | `la_wptr <= 512` and clean halt under symbolic CSRs and pin streams | BMC-14 | Q.E.D. |
| `proof4b_la_rle_flush_8ch_unbounded` | 8-ch RLE flushes at `cur_cnt == 0x0FF` without wrap | Unbounded (all states) | Q.E.D. |
| `proof4c_la_rle_flush_4ch_unbounded` | 4-ch RLE flushes at `cur_cnt == 0xFFF` without wrap | Unbounded (all states) | Q.E.D. |
| `proof4d_la_sram511_stop_unbounded` | Writing address 511 in non-wrap mode asserts `la_full` and stops | Unbounded (all states) | Q.E.D. |
| `proof4e_la_no_write_after_full` | Once `la_full == 1`, `la_wr_en == 0` under all inputs and `stop_cmd` | Unbounded (all states) | Q.E.D. |
| `proof5_tdm_3slot_zero_hazard` | On `[0,1,2]`, `if_killed_by_ex == 0` for all unconstrained 32-bit VLIW ops | BMC-14 | Q.E.D. |
| `proof_clc_no_wrap` | Saturated `clc_scnt[0] == 7'h7F` stays `7'h7F` and never re-fires `clc_fire_r[0]` | Unbounded (all states, sustain 0..127) | Q.E.D. |
| `proof6_rpt_stall_preserves_arch_cnt` | `FLOW_RPT` commit-rollback preserves architectural repeat count across stall/flush | Unbounded (all states), `barrel_core` | Q.E.D. |
| `proof8a_dpll_trim_sat_pos_unbounded` | DPLL integral `freq_trim` saturates cleanly at `+511` without wrap | Unbounded (all states), `braavos_v02_dpll` | Q.E.D. |
| `proof8b_dpll_trim_sat_neg_unbounded` | DPLL integral `freq_trim` saturates cleanly at `-512` without wrap | Unbounded (all states), `braavos_v02_dpll` | Q.E.D. |
| `proof8c_dpll_disable_reset_q_bmc12` | `cfg_en==0` emits zero ticks/samples/edges, `q_cnt <= 4`, `trim` in `[-512,+511]` | BMC-12 | Q.E.D. |
| `proof9a_ext2_dma_bounds_cons_bmc8` | Non-wrap DMA addr stays in `[base, base+len)`, lossless conservation, 1-cyc xbar | BMC-8 | Q.E.D. |
| `proof9b_ext2_dma_addr_clamp_unbounded` | Non-wrap `dma_cur_addr` at `9'h1FF` clamps without wrapping to 0 | Unbounded (all states), `ext2_dma_ch` | Q.E.D. |
| `proof9c_ext2_dma_rem_finish_unbounded` | Final RX->SRAM beat decrements cleanly to 0, asserts `dma_done`, drops `sram_req` | Unbounded (all states), `ext2_dma_ch` | Q.E.D. |
| `proof9d_ext2_arb_mutex_tx_nocollide` | Dual-channel SRAM arbiter mutual exclusion and zero shared `tx_fifo_wdata` collision | Unbounded (all states), `ext2_thread_xbar_dma` | Q.E.D. |
| `proof10a_ext3_od_safety_unbounded` | Active `CLK_STRETCH` keeps `top_uio_out==0`; `FORCE_Z` keeps `top_uio_oe==0` | Unbounded (all states), `ext3_tcam_auto_fuzzer` | Q.E.D. |
| `proof10b_ext3_idle_gating_unbounded` | Disarmed `ST_IDLE` never fires `fuzz_active_o` or spurious `la_trig_o` | Unbounded (all states), `ext3_tcam_auto_fuzzer` | Q.E.D. |
| `proof10c_ext3_stretch_sync_unbounded` | `CLK_STRETCH` with `stretch_sync==1` never enters `ST_ACTIVE` while SCL is high | Unbounded (all states), `ext3_tcam_auto_fuzzer` | Q.E.D. |
| `proof10d_ext3_safety_bmc14` | All Ext3 OD-safe modes, unmasked-pin isolation, disarm, and `stretch_sync` hold | BMC-14 | Q.E.D. |
| `proof11a_pair_count_sat_unbounded` | `braavos_pair` matched count is monotonic, step `<= 1`, saturates at `16'hFFFF` | Unbounded (all states), `braavos_pair` | Q.E.D. |
| `proof11b_pair_first_fault_freeze_unbounded` | Fault 1/2 capture freezes `fault/count/first/second` until `rst \|\| configure` | Unbounded (all states), `braavos_pair` | Q.E.D. |
| `proof11c_pair_contract_bmc16` | Full `braavos_pair` contract incl. Fault 1/2/3 classification and `age <= window` | BMC-16 | Q.E.D. |
| `proof12a_fifo_bounds_flags_unbounded` | `level <= 4`, `empty==(level==0)`, `full==(level==4)`, no overflow/underflow | Unbounded (all states), `braavos_fifo` | Q.E.D. |
| `proof12b_fifo_simul_pushpop_unbounded` | Simultaneous `push && pop` level preservation (`0<lvl<4`) & boundary behavior | Unbounded (all states), `braavos_fifo` | Q.E.D. |
| `proof12c_fifo_ordering_bmc12` | FWFT strict ordering & zero drop/dup/reorder against shadow queue | BMC-12, `braavos_fifo` | Q.E.D. |
| `proof13a_be_r0_rw_safety_unbounded` | `r0` reads as 0 and writes to `rd==0`/`ld_rd==0` never corrupt `r[1..7]` | Unbounded (all states), `braavos_byte_engine` | Q.E.D. |
| `proof13b_be_halt_run_rst_unbounded` | `HALT` and `!run` quiescence (`bus_req==0`, frozen `pc`) and clean reset | Unbounded (all states), `braavos_byte_engine` | Q.E.D. |
| `proof13c_be_bus_addr_windows_unbounded` | `IN`/`OUT` in `0x8000..0x80FF`, `LD`/`ST` exact `vs+s6`, `FETCH` in `0x0000..0x01FF` | Unbounded (all states), `braavos_byte_engine` | Q.E.D. |
| `proof13d_be_symbolic_stream_bmc12` | Symbolic instruction/bus/event stream contract (`halted` 1-cyc pulse, `bus_req` handshake) | BMC-12, `braavos_byte_engine` | Q.E.D. |
| `proof14a_crc_reset_mask_tap_unbounded` | Reset cleanliness, `tap_en==0` gating, `tap_v` priority, width-mask zeroing (`1..32b`) | Unbounded (all states), `braavos_crc` | Q.E.D. |
| `proof14b_crc_step_induct_unbounded` | Unbounded induction across all 32 widths and `2^32` polys/seeds vs reference CRC model | Unbounded induction, `braavos_crc` | Q.E.D. |
| `proof14c_crc_byte_feed_std_bmc16` | 8-clock `FEED` equivalence for IEEE CRC-32, CRC-16-CCITT, and CRC-8 (`2^32` seeds x 256B) | BMC-16, `braavos_crc` | Q.E.D. |

## 4. Constrained-random differential fuzzers (`fuzz_v02_barrel.py` & `fuzz_v02_soc.py`)

Two independent cycle-accurate Python golden-model fuzzers verify the full RTL surface against
`iverilog` + `cocotb` + behavioral IHP SRAM models:

- **Barrel core + Pin front-end fuzzer (`v02/verif/fuzz_v02_barrel.py`, `seed = 202602`):**
  - **152/152 programs passed** across 6 TDM wheels (`[0,1,2,3]`, `[0,1,2]`, `[0,1,0,2]`,
    `[0,0,0,0]`, `[0,1,2,3,0,1]`, `[0,2,None,1,3]`) plus `FLOW_RPT` stall/wait and DPLL/event
    stress cases.
  - **18,544 active cycles**, **445,056 signal-cycle checks**, **3,743** committed VLIW
    instructions (`150` `FLOW_RPT`, `57` `FLOW_WAIT_DPLL`, `52` `FLOW_EVT` emits, `52` `FLOW_EVT`
    waits, `1,119` crossbar traps, `1,131` crossbar starts, `7,619` CLC fires, `6,236` TCAM fires,
    `3,145` CSR audits), and **115,412** open-drain lane-cycle checks (0 violations, 0 mismatches).
  - Earlier during development, this fuzzer found a 7-bit wrap in `braavos_v02_pin_fe.v`
    (`clc_scnt[i] + 7'd1` wrapping at 127 on steady-high inputs); widened to 8 bits and closed
    with `test_07_pin_clc_steady_high_no_wrap` and `proof_clc_no_wrap`.
- **Full-SoC Byte-Engine, Mailbox, CRC & 4-Master SRAM #3 Arbiter fuzzer (`v02/verif/fuzz_v02_soc.py`, `seed = 202609`):**
  - **125/125 randomized SoC programs passed (0 mismatches)** across 4 stress families:
    Family A (40 Byte-Engine ISA/flag/branch/`jal`-`jr`/signed-offset `ld`-`st` torture),
    Family B (30 Mailbox `h2b`/`b2h` + `waitev` + `HOST_IRQ` + 4-entry full/empty boundary +
    600-cycle direct simultaneous `push && pop` FIFO torture), Family C (25 Hardware `CRC0`/`CRC1`
    differential tests across widths `1..32`, normal/reflected, dual-master feeds), and Family D
    (30 live 4-master SRAM #3 contention storms combining Byte-Engine compute + Host SPI bursts +
    Ext2 DMA CH0/CH1 + active barrel threads).
  - Verified **2,849,501 simulated cycles**, **34,007 Byte-Engine instructions**, **8,163 SRAM
    words** bit-for-bit (`6,392` SRAM #3 + `235` SRAM #4 + `1,536` live Host storm), **86**
    32-bit CRC results, **802** DMA payload words, **209** direct + **6** live simultaneous
    `braavos_fifo` `push && pop` cycles, and passive hardware contention counters proving **471**
    Host-vs-BE preemptions, **182** Host/BE-vs-DMA stalls, **112** CH0-vs-CH1 collisions, and
    **24** simultaneous 3+ master storms with 0 mismatches.

## 5. Blinded 7D protocol-space benchmarks & Dual-Bound Schedulability Frontier

To verify reprogrammability on protocols the chip was never hand-tuned for,
`v02/verif/proto_space_bench.py` and `v02/verif/proto_space_adversarial.py` sample unseen
protocols across a 7-dimensional parametric space `P` (line coding across NRZ async/sync, NRZI,
IEEE and Thomas Manchester, PWM, and differential; word widths 5..16 bits; MSB/LSB bit order;
none, parity, CRC-5/8/16, and random-polynomial 5..16b CRCs; push-pull, open-drain, and
half-duplex bus modes; 0..8 bit preambles and bit-stuffing run limits; bitrates from 122.2 kbps
to 7.50 Mbps).

Each sampled protocol is evaluated against the **Dual-Bound Rate-Concurrency Schedulability
Theorem** enforced by `v02/compiler/timing_verifier.py` and `v02/compiler/scheduler.py`:
- **Average Throughput Bound:** `f_bit <= (f_clk * w_i / L) / B_bit`
- **Hard Edge-Deadline / Circular Wheel-Gap Bound:** `d_max(i) <= D_edge`, with deterministic
  wheel jitter `J_wheel = (d_max(i) - d_min(i)) / f_clk`, hazard-free slot spacing `d_min >= 3`,
  `<= 128` words/thread, and Tiny Tapeout's I/O pad ceiling.

Results:
- **Multi-seed blinded interior benchmark (`proto_space_bench.py --multi-seed`, 5 seeds:
  `20260601, 777, 101, 202, 303`):** **300/300** auto-emitted `.bproto` specs compiled with
  zero human edits and passed **300/300 (100.0%)** live on `iverilog` RTL against drifting
  wire-level peers (0 open-drain violations, 0 contention); **25/25** random concurrent pairs
  passed simultaneously; **10/10** out-of-frontier probes cleanly rejected with exact diagnostic
  classes (`TimingError`, `ResourceError`, `PinSafetyError`, **100.0%** frontier accuracy;
  plotted in `v02/verif/proto_space_frontier.svg`).
- **Expanded adversarial sweep (`proto_space_adversarial.py`, 9 fresh unseen seeds):**
  - **504/504** unseen synthetic protocols compiled; **499/504 (99.01%)** passed live on RTL
    (the 5 misses are open-loop non-DPLL sample quantization edges at `>= 1.875 Mbps`, 0 RTL
    bugs).
  - **53/54** random multi-protocol tuples passed simultaneously (`16/16` 3-way, `8/8` 4-way).
  - **28/28 (100.0%)** exact `+/-1`-cycle `d_max` and `R_i` mathematical boundary probes matched
    the analytical theorem prediction.

## 6. Compiler translation validation, adversarial v1/v2 fuzzing & 30/30 compiler mutation

An independent sequential `.bproto` AST reference interpreter (`v02/compiler/ref_interp.py`,
with zero VLIW packing, DAG reordering, or TDM wheel compilation) differentially verifies the
5-pass VLIW compiler against live `iverilog` RTL across three fuzzing suites plus a 30-mutant
compiler mutation suite:

- **Core differential fuzzing (`v02/compiler/fuzz_compiler.py`, `test_fuzz_compiler_rtl`):**
  **145/145 valid programs** pass live on RTL (100.0%), shrinking from `1,325` to **`1,241`
  VLIW words (`1.53x` packing, `-6.3%`)** under Compiler v2's 4-stage peephole optimizer;
  **30/30 negative programs** rejected with structured `CompilerError` subclasses. Surfaced and
  root-cause fixed 6 initial VLIW bugs (`W6B-01`..`W6B-06`).
- **Targeted v1 adversarial compiler fuzzing (`v02/verif/fuzz_compiler_adversarial.py`):**
  Targets nested `repeat`/`while`/`if-else`/`break`, Hi-Z turnaround sequences, `d_max` spans,
  and multi-thread interference. Surfaced and root-cause fixed 6 real compiler bugs
  (`BUG-8E-01`..`BUG-8E-06`, including two silent RTL miscompiles on nested `repeat`/`break` and
  Hi-Z `enable_oe -> drive`). Cross-verified live: **140/140 valid** + **44/44 negative** pass.
- **Compiler v2 feature differential fuzzing (`v02/verif/fuzz_compiler_v2.py`):**
  Targets Compiler v2's brand-new features across 5 families (`V2-A` user counters `counter`/
  `dec_nz`/`dec_jz`/dynamic `repeat <counter>` + peephole, `V2-B` `dpll`/`wait_dpll` auto-fusion,
  `V2-C` `event` crossbar + dual-channel `dma`, `V2-D` `glitch_filter`/`pair_compare`/
  `auto_fuzzer`, `V2-E` branch-and-bound `L=5..8` asymmetric TDM wheels against an independent
  brute-force circular wheel oracle). Surfaced and root-cause fixed **5 genuine Compiler v2 bugs
  (`BUG-9A-01`..`BUG-9A-05`)**: Pareto asymmetric wheel synthesis missing `max_d_max`, static
  `repeat` wrapping dynamic `repeat <counter>` crashing dry-run, long `div==0` delay silently
  clobbering live user counter `X`, `RX_PUSH`/`TX_PULL` packed into stalling `wait_event`
  bundles (deadlocking because RTL suppresses `ex_commit` during `ex_stall`), and Stage-3 DCE
  leaking orphaned dead `FLOW_RPT` bodies. All 5 fixed in `v02/compiler/scheduler.py` (**20 total
  real compiler bugs found and fixed** across Waves 6-9), verified **120/120 valid** + **40/40
  negative** live on RTL (`69/69` compiler unit tests).
- **Compiler mutation testing (`v02/verif/mutate_compiler.py`):** 30 non-equivalent mutants
  injected across all 5 compiler passes + all 5 Compiler v2 feature areas (`frontend_lut_synth`
  3/3, `ir_lowering` 4/4, `scheduler_packer` 5/5, `timing_verifier` 4/4, `backend` 4/4,
  `v2_counters` 2/2, `v2_dpll` 2/2, `v2_xbar_dma` 2/2, `v2_tdm_synth` 2/2, `v2_peephole` 2/2) ->
  **30/30 killed (100.0%)**, 0 survivors (`27` Stage-1 + `3` Stage-2 live RTL kills).

## 7. Cycle-accurate RTL DPLL Shmoo characterization (`v02/verif/dpll_shmoo.py`)

255 live 32-byte frame simulations directly on `braavos_v02_dpll.v` mapped empirical bit-error-free
lock envelopes against the closed-form 2nd-order PI tracking/jitter model (`dpll_shmoo_results.json`):

- **Grid 1 (1.5 Mbps NRZ, `R_max = 6b`, Drift `-5%..+5%` x Jitter `0..+/-4` clocks):** 72/85 pass;
  symmetric error-free envelope `+/-4.0%` at `0` and `+/-1` clk jitter and `+/-3.0%` at `+/-4`
  clocks (`+/-66.7 ns`); 81/85 (95.29%) analytical match.
- **Grid 2 (1.5 Mbps NRZ, `0` jitter, Drift `-5%..+5%` x `R_max in {2,4,6,8,12,16,24}`):** 96/119
  pass; symmetric drift envelope `+/-5.0%` (`R_max=2,4`), `+/-4.0%` (`6`), `+/-3.0%` (`8`),
  `+/-2.0%` (`12,16,24`); 116/119 (97.48%) analytical match.
- **Grid 3 (10 Mbps 10BASE-T Manchester, 6 clks/bit, Drift x Jitter `0..+/-2` clocks):** 17/51
  pass (`+/-5.0%` at `0` jitter, fails at `>= +/-1` clk because `+/-16.7 ns` exceeds the
  `+/-0.25 UI` mid-bit window); 51/51 (100.0%) analytical match.
- **Combined analytical-to-RTL agreement:** 248/255 (97.25%).

## 8. Independent wire-level VCD verification (`v02/verif/vcd_verify_v02.py`)

Full-chip `tt_um_lucasew0_braavos_v02` simulations dump IEEE 1364 `.vcd` traces checked solely
from external pins using the protocol checkers in `experiments/verif_factory/checkers/`. All
5/5 scenarios pass with 0 violations and export sigrok-compatible CSVs under
`v02/verif/sigrok_traces/`:

| Scenario | Checker | Post-reset cycles | Decoded result | Violations |
|---|---|---:|---|---:|
| 10BASE-T (10.0 Mbps on `[0,1,2]`) | `Eth10BaseTChecker` (`tol=0`, SFD + FCS) | 5,420 (498 active) | 1 frame (`[0x5A, 0xA5]`, FCS OK, clean Hi-Z EOF) | 0 |
| SPI mode 0 (full power-on) | `SpiChecker` (`mode=0`, 8-bit) | 6,733 | 3 transactions (`0x9F, 0x00, 0xA5`), 0 power-on glitches | 0 |
| I2C target + TCAM ACK + OD `I6` | `I2cChecker` + pad `!(oe & out)` | 4,406 | 1 write (`0x50 W`, `0x3C`, ACKed, STOP) | 0 |
| UART 8N1 TX | `UartChecker` (`max_edge_jitter=0`) | 10,162 | 4 bytes (`0x55, 0xA3, 0x00, 0xFF`) | 0 |
| ARM SWD turnaround | Half-duplex contention checker | 10,162 | `req=0xA5`, `resp=0x5A3C`, 0 contention cycles | 0 |

## 9. Full-chip parallel RTL mutation testing (`v02/verif/mutate_v02.py`, 86/86 killed)

86 targeted, non-equivalent Verilog mutants are injected in isolated temporary directories
across all eight v0.2/v0.3 RTL modules (`--workers 4`, `WAVES=0`, 0 errors):

| RTL module | Mutants | Baseline (`test_v02.py`) | Combined stack |
|---|---:|---:|---:|
| `braavos_v02_barrel_core.v` | 18 | 8 / 18 (44.4%) | 18 / 18 (100.0%) |
| `braavos_v02_pin_fe.v` | 12 | 5 / 12 (41.7%) | 12 / 12 (100.0%) |
| `braavos_v02_la_fuzzer.v` | 12 | 3 / 12 (25.0%) | 12 / 12 (100.0%) |
| `braavos_v02_dpll.v` | 10 | 0 / 10 (0.0%) | 10 / 10 (100.0%) |
| `ext1_pin_glitch_filter.v` | 8 | 1 / 8 (12.5%) | 8 / 8 (100.0%) |
| `ext2_thread_xbar_dma.v` | 10 | 1 / 10 (10.0%) | 10 / 10 (100.0%) |
| `ext3_tcam_auto_fuzzer.v` | 8 | 0 / 8 (0.0%) | 8 / 8 (100.0%) |
| `braavos_pair.v` | 8 | 0 / 8 (0.0%) | 8 / 8 (100.0%) |
| **Total (full chip)** | **86** | **18 / 86 (20.9%)** | **86 / 86 (100.0%)** |

Per-mutant kill attribution across baseline `test_v02.py`, `test_v02_mutkill.py` (`66` survivor
kills), `fuzz_v02_barrel.py` (`12` survivor kills), and formal SAT (`14` survivor kills) is
stored in `v02/verif/mutation_v02_results.json`.

## 10. Post-synthesis gate-level simulation (4,309-FF randomized power-up + MIT IP interop)

Because ASIC flip-flops power up in arbitrary unknown states (unlike FPGA bitstreams),
`v02/verif/synth_gl_randinit.py` synthesizes the entire `tt_um_lucasew0_braavos_v02` top-level
in Yosys (`28,559` post-ABC flat cells: `24,246` combinational gates, **`4,309` flip-flops**,
`4` SRAM macros) and forces every flip-flop across 6 power-up modes before asserting `rst_n`:

- `POWERUP_SEED = 1, 42, 1337, 2026` (pseudo-random 0/1 across all 4,309 FFs)
- `POWERUP_ALL1` (all 4,309 FFs forced to `1`)
- `POWERUP_X` (all 4,309 FFs forced to `X`)

Results:
- **Randomized power-up suite (`v02/verif/synth_gl_randinit_results.json`):** **18/18 live tests
  pass (6/6 modes)** with **0 `X`/`Z` output leakage** after reset.
- **Pin/CSR-only core suite (`v02/test/test_v02.py`):** **8/8 pass** on the flattened gate-level
  netlist (`+POWERUP_SEED=42`), zero internal RTL probes.
- **Third-Party MIT Verilog IP Interop on Gate-Level (`v02/verif/interop_gl_results.json`):**
  All 4 `t_running` internal probes were removed from `v02/test/test_v02_interop.py`, and
  `v02/test/Makefile.interop` gained full `GATES=yes` + `POWERUP_SEED` support (both Yosys GL
  and routed IHP PDK netlists). All **5/5 unmodified MIT Verilog IP cores** (`alexforencich`
  UART, I2C with 160-cycle SCL stretching, Ethernet MAC/FCS + fault injection, `nandland` SPI
  modes 0-3, and 3-core simultaneous overlap) pass directly against the flattened gate-level
  BRAAVOS netlist (`4,309/4,309` flops randomized with `POWERUP_SEED=42`), matching the RTL
  861-clock 3-way wire overlap cycle-for-cycle.

## 11. Formal RTL-to-Gate-Level equivalence (`v02/verif/formal/run_equiv_gl.py`, 13/13 proven)

Using Yosys 0.33 `equiv_make` + `equiv_simple` + `equiv_induct` + `equiv_status -assert`
(treating the 4 `RM_IHPSG13_1P_512x16_c2_bm_bist` SRAM macros as identical blackboxes in gold
and gate), `run_equiv_gl.py` mathematically proves bit-for-bit functional equivalence between
RTL and synthesized gate-level netlists across all 12 submodules plus the full flattened chip
(`v02/verif/formal/equiv_gl_results.json`, **9,405/9,405 `$equiv` cells proven, 0 unproven**):

| Target module | `$equiv` cells proven | Unproven | Verdict |
|---|---:|---:|---|
| `braavos_fifo` | 90 / 90 | 0 | PROVEN |
| `braavos_pair` | 73 / 73 | 0 | PROVEN |
| `braavos_host_spi` | 116 / 116 | 0 | PROVEN |
| `braavos_crc` | 138 / 138 | 0 | PROVEN |
| `ext3_tcam_auto_fuzzer` | 158 / 158 | 0 | PROVEN |
| `ext1_pin_glitch_filter` | 216 / 216 | 0 | PROVEN |
| `braavos_v02_la_fuzzer` (1 SRAM blackbox) | 284 / 284 | 0 | PROVEN |
| `ext2_thread_xbar_dma` | 280 / 280 | 0 | PROVEN |
| `braavos_v02_dpll` | 301 / 301 | 0 | PROVEN |
| `braavos_byte_engine` | 199 / 199 | 0 | PROVEN |
| `braavos_v02_pin_fe` | 766 / 766 | 0 | PROVEN |
| `braavos_v02_barrel_core` (2 SRAM blackboxes) | 2,126 / 2,126 | 0 | PROVEN |
| `tt_um_lucasew0_braavos_v02` (full flattened top, 4 SRAMs) | 4,658 / 4,658 | 0 | PROVEN |
| **Total (13/13 targets)** | **9,405 / 9,405** | **0** | **100.0% PROVEN** |

`run_equiv_gl.py` also accepts `--gl-netlist <path> [--cell-lib <pdk.v>]` so the same formal
equivalence proof can be executed directly on LibreLane Run 4's routed PDK netlist.

## 12. Physical sign-off status & remaining hardware boundaries

1. **Historical pre-v0.4 4-SRAM physical bring-up (Run 4, `9f7c47a`) vs `v0.4.1` (`734b7c4`, CI `53101752250`):**
   - Historical Run 4 (`v02/physical/results/2026-12-26_4sram_v03_run4/`, commit `9f7c47a`) established
     the initial 4-SRAM floorplan (`60 MHz` 3-corner closure, `+0.893 ns` slow setup, `+0.035 ns`
     fast hold, `0` KLayout SG13CMOS5L DRC, `0` IHP antenna, `0` router DRC/LVS, `0.28 mV` VPWR /
     `0.24 mV` VGND IR drop, `10/10` Tiny Tapeout precheck, `8/8` post-layout PDK `GATES=yes` PASS).
   - **Active `v0.4.1` (`v0.4.1-silicon` `734b7c4`, original GDS CI `53101752250` & reverification CI `53217822005` on `6b52869`, `53/53` PASS) physical recipe:**
     `src/config.json` + surgical `buf_2` post-resizer SRAM-input slew repair plugin
     (`Project.RepairSramSlewPostGRT`, `odb_buffer_sram_inputs.py`, `repair_sram_slew_postgrt.tcl`,
     audited by `v02/spec/source_manifest.json`). Authoritative `v0.4.1` physical sign-off, 3-corner
     STA, and board-level timing receipts live in
     [`docs/RELEASE_MANIFEST.md`](../../docs/RELEASE_MANIFEST.md),
     [`v02/docs/physical.md`](physical.md),
     [`docs/PHYSICAL_TIMING_AND_PMODS.md`](../../docs/PHYSICAL_TIMING_AND_PMODS.md), and
     [`docs/KNOWN_LIMITATIONS.md`](../../docs/KNOWN_LIMITATIONS.md).
2. **FPGA bench kit & no fabricated silicon measurement yet:** `v02/fpga/run_fpga_peer_bench.py --sim`
   verifies the FPGA bench wrapper (`v02/fpga/top_fpga_bench.v` + `v02/fpga/fpga_sram_512x16.v`)
   in simulation (`ENVIRONMENT = FPGA_BENCH`, explicitly distinct from `ROUTED_ASIC_SDF` and
   `MEASURED_SILICON`). No physical FPGA bitstream bring-up or fabricated `ttihp27a` ASIC silicon
   measurement has been run yet.

## 13. `v0.4.1` (`734b7c4`, CI `53101752250`) Artifact-Bound Verification, Formal, Performance, & Isolation Receipts

All receipts below are generated directly against `v0.4.1` RTL (`CSR_HW_REV = 0x0401`,
`tt_um_lucasew0_braavos_v02` at `60 MHz`):

| Area (`v0.4.1` / `734b7c4`) | Exact Result | Artifact | Reproducible Command |
|---|---|---|---|
| Strict Release Sign-Off & Post-Layout Proofs (`CI 53101752250`) | **`53/53` PASS** (`+1.167 ns` slow setup / `64.52 MHz`, `+0.109 ns` fast hold, `0/0/0` SRAM `.lib` slew, `0/0/0` max-fanout, `0.272 mV` IR drop, `10/10` precheck, `8/8` GL); **`93,446/93,446` (`100%`) 3-corner SDF** + `125 MHz` neg-control; **`4,433/4,433` routed PDK `RTL === GL`**; **`16/16` routed CDC** | `docs/RELEASE_MANIFEST.md`, `v02/verif/results/v041_release_signoff_audit.json`, `v02/verif/results/gl_sdf_full_interconnect_v041.json`, `v02/verif/formal/equiv_gl_routed_v041.json`, `v02/verif/results/cdc_audit_gl_v041.json` | `python3 v02/verif/test_gl_sdf_full_interconnect.py` |
| Source & LibreLane plugin manifest | **`verdict: PASS`**, `0` errors (`14` tapeout Verilog + `1` header, `11/11` `v02/rtl/` ↔ `src/` pairs, `7` plugin/helper SHA-256 digests, `3` excluded legacy `v0.1` files) | `v02/spec/source_manifest.json`, `v02/verif/check_source_manifest.py` | `python3 v02/verif/check_source_manifest.py` |
| Formal SAT proofs (incl. post-mux OD clamp `CSR_PIN_OD_MASK = 0x80F9`) | **`41/41` Q.E.D.** (`13/13` harnesses, `11,247,303` SAT vars, `30,418,053` clauses, `all_qed: true`), adding unbounded zero-assumption **`proof1f_od_postmux_top_unbounded`** (`245,638` vars) & unconstrained raw-CSR BMC-8 **`proof1g_od_postmux_unconstrained_bmc8`** (`863,497` vars) | `v02/verif/formal/formal_v041_results.json` | `python3 v02/verif/formal/run_formal_v02.py --out v02/verif/formal/formal_v041_results.json` |
| Thread, crossbar, TCAM/Ext3, & `braavos_pair` isolation proofs | **`9/9` Q.E.D.** (`11,695,932` SAT vars, `31,274,691` clauses, `0` counterexamples, `165.51 s`; **`50/50`** combined formal SAT checks) | `v02/verif/formal/formal_v03_isolation_results.json` | `python3 v02/verif/formal/run_formal_v03_isolation.py` |
| Formal non-vacuity & illegal opcode sweep | **`10/10` baselines PASS, `10/10` planted bugs (`M01`–`M10`) CAUGHT** (`31.15 s`) + **`1,059` reserved/illegal opcodes** (`658` VLIW + `401` BE, `0` X-prop/OD/hang) | `v02/verif/results/formal_nonvacuity.json` | `python3 v02/verif/test_formal_nonvacuity.py --out v02/verif/results/formal_nonvacuity.json` |
| AETHER-16 blind stateful bidirectional ablation | **`overall_pass: true`** (`0` steady-state host SPI, concurrent SPI+UART peers): **TCAM reflex `50.0 ns` (`0 ns` jitter)** vs `816.67 ns` mean / **`1,666.67 ns` (`1,667 ns`)** max = **`16.33×` mean / `33.33×` (`33.3×`) worst-case**; **HW CRC-16 + DMA `6.204 µs` vs `28.638 µs` = `4.62×` faster** BE turnaround (`1.26×` E2E) | `v02/verif/results/blind_stateful_ablation_v041.json` | `python3 v02/verif/test_blind_stateful_ablation_v041.py` |
| Structural ceiling, `N=1..4` admission, BE prefetch, & Host-SPI/IMEM curves | **`overall_pass: true`**: TDM level-polled floor `16.67/33.33/50.0/66.67 ns` (`N=1..4`); framed pulse-width 100% floor `66.67/66.67/50.0/66.67 ns`; drift ceiling `±2.0/±2.0/±1.0/±2.0%`; **BE prefetch `2.253×` (`2.25×`)** (`2.0578` vs `4.6357` CPI); Host SPI `0%..100%` ALU `2.0578→2.0917` CPI; live IMEM stall exact **`1.000` clk/16-bit write** on `[0]` (`1.0` mean / `4`-clk hit on `[0,1,2,3]`) | `v02/verif/results/concurrency_admission_curves_v041.json` | `python3 v02/verif/test_concurrency_admission_curves_v041.py` |
| Solo-vs-4-way concurrent isolation (`sha256_le32_mod997_deterministic` seeds) | **`16/16` solo + `40/40` groups (`160/160` lanes) PASS**: `40/40` groups simultaneous overlap (`>= 400` clks); **exact `solo == concurrent` equality across all `40/40` groups & `160/160` lanes** (`104/104` pure-VLIW `0`-clk delta, `0` DMA delta, `0` OD/contention/host-SPI) | `v02/verif/results/solo_vs_4way_isolation_v0312.json` | `python3 v02/verif/test_solo_vs_4way_isolation_v0312.py` |
| Whole-chip hostile + niche + deep boundary fuzzers (`Cat1–Cat16`) | **`1,040/1,040` PASS (`19,704,818` cycles, `0` X/Z, `0` OD violations)**: `Cat1–Cat6` **`380/380`**, `Cat7–Cat10` **`160/160`**, **`Cat11–Cat16` `500/500`** (`7.25M` clks: SRAM#3 storms, `190,765` live OD clamp interceptions, LA wrap chaos, `190` in-flight BE reset drains, 24b timer wrap + hot-replace, `0x1000` SPI burst & precedence matrix) | `v02/verif/results/v04_wholechip_hostile_results.json`, `v02/verif/results/v04_niche_edge_fuzzer.json`, `v02/verif/results/v041_deep_hostile_fuzzer.json` | `python3 v02/verif/test_v041_deep_hostile_fuzzer.py` |
| End-to-end `.bproto` → live-RTL diff fuzzer | **`540/540` PASS (`0` failed, `705` sims incl. `165` `--superopt`, `3/3` neg-controls caught)** vs independent interpreter | `v02/verif/results/bproto_rtl_diff_fuzzer_v041.json` | `python3 v02/verif/test_bproto_rtl_diff_fuzzer.py` |
| Software-configured hardware Lockstep Twins (`1,200` flips) | `0` false trips across `9,400` cycles; **`228/228` (`100.0%`)** twin-domain wire faults caught & Hi-Z released in `4–6` clks (`0` silent corruptions) + **`15/15`** shared-pipeline SEUs caught | `v02/verif/results/lockstep_twins_v041.json` | `pytest -v v02/verif/test_lockstep_twins_v041.py` |
| `fastTri` 4-way parallel software upgrade | **`49/160 → 84/160` (`52.5%`, `+71.4%`)**, `100.0%` admission precision (`0` false admits), **`2/40` all-4 groups**, `12/40` `>= 3/4` | `v02/verif/results/fasttri_v041_upgrade.json` | `pytest -v v02/verif/test_fasttri_v041_upgrade.py` |
| `v0.4.1` 5-suite headline end-to-end parity | **`5/5` headline suites PASS (`all_pass: true`, `0` contention/OD/steady-state host SPI)**: (1) Creative demos `4/4` (`16/16` scenarios) incl. **CRC-Checked Autonomous Driver Boot (Constant-Time Corruption Rejection)** (`831` clks, `1.478×` vs `v0.3`, `0`-clk constant-time delta; *integrity check, NOT cryptographic authenticity*) & 8b/10b SerDes (`1.67×`); (2) `sigrok-cli`/`tshark` `59/59` pos + `59/59` `--spoil` + `249/249` single-bit flips (`56` decoders); (3) Invented unseen protocols `12/12` pos + `12/12` neg; (4) HFT risk bridge `10/10` (`50.0 ns` kill, `1.503×` W2W); (5) Autonomous 10BASE-T responder `5/5` (`1.42×` ARP, `1.445×` ICMP) | `v02/verif/results/v041_a073155_suite_parity.json` | `python3 v02/verif/test_creative_demos_v0314.py` (and suites 2–5 in receipt) |
| FPGA physical-peer bench kit (`--sim`) | **`overall_pass: true`** (`ENVIRONMENT = FPGA_BENCH`, distinct from `ROUTED_ASIC_SDF` & `MEASURED_SILICON`): Stage 0 Boot (`G_ID=0xC402`, `CSR_HW_REV=0x0401`, `v0.4_DMA_probe=True`, `BRAM_smoke=True`), Stage 1 SPI Mode 0 (`bad_CRC_rejected=True`, `216` LA words), Stage 2 Hot-Reload (`rst_n=1`) Hung-I2C 9-SCL Recovery (`status=0xCAFE`, `HOST_IRQ=True` in `184.6 µs`, `134` LA words), `0` contention | `v02/fpga/run_fpga_peer_bench.py`, `v02/fpga/top_fpga_bench.v` | `python3 v02/fpga/run_fpga_peer_bench.py --sim` |

