# Guide to Verification & Diagnostic JSON Artifacts (`v02/verif/`)

Every verification campaign in `v02/verif/` commits its raw JSON results directly into the
repository—including **boundary-finding sweeps** and **adversarial cliff tests** intentionally
pushed past the chip's physical limits until they fail. We retain those results intentionally so
reviewers can see *where* the 60 MHz hardware envelope ends rather than hiding non-100% runs.

---

## 1. Deep-Dive on Non-100% Boundary & Adversarial Stress JSONs

### 1.1 `edge_case_chaos_results.json` — `37/59` (Deliberate Manchester DPLL Cliff Sweep)
- **What it is:** Wave 11C full-chip black-box corner-case chaos campaign (`fuzz_v03_edge_cases.py`,
  originally run against `v0.3.1` `6a3d276`).
- **Breakdown by test class:**
  - `class1_gctrl_tdm_storm`: **`6/6` PASS** (dynamic `G_CTRL`/TDM stop/restart survival)
  - `class2_tcam_rpt_ext3_la`: **`6/6` PASS** (TCAM + `FLOW_RPT` + Ext3 fuzzer + RLE LA stress)
  - `class3_braavos_pair_corners`: **`6/6` PASS** (dual-stream lockstep comparator corner cases)
  - `class4_ext1_sram3_storm`: **`6/6` PASS** (Ext1 EMI filter + SRAM #3 arbiter storm)
  - `class5b_manchester_0drift_10_30m`: **`6/10` PASS** — deliberate zero-drift rate sweep from
    `10.0` to `30.0 Mbps` on a `60 MHz` clock. Passes cleanly across **`10.0, 12.0, 15.0, 17.5,
    20.0 Mbps`** (`≥ 3.0` clks/bit, `≥ 1.5` clks/half-bit) and **breaks above `20 Mbps`**
    (`22.5, 24.0, 25.0, 27.5 Mbps`), with only exact integer-aligned `30.0 Mbps` (`2.0` clks/bit)
    passing at zero drift.
  - `class5_manchester_10_30m_sweep`: **`7/25` PASS** — deliberate drifting (`±2%`) + random
    sub-clock phase sweep from `10.0` to `30.0 Mbps`. Passes cleanly in the `10.0–14.2 Mbps`
    regime (well above IEEE 802.3 10BASE-T's `10.0 Mbps` ±100 ppm) and breaks above `~15–20 Mbps`
    where a Manchester half-bit shrinks below `2` system clocks at `60 MHz`.
- **Takeaway:** The `22` failures in `edge_case_chaos_results.json` are **not hidden RTL bugs**:
  they empirically map the Nyquist/oversampling cliff of a 60 MHz single-edge digital DPLL
  (honestly disclosed as a physical limit above `~15–20 Mbps` Manchester). This campaign also
  drove the `v0.3.2` hot-restart pipeline squash and Manchester window fixes (`da1cd70`), later
  re-verified in `deep_chaos_results.json` (`40/40` hot-restart + `30/30` 4-master + `20/20`
  dynamic `tdiv`).

### 1.2 `input_doubt_v03_results.json` — `46/55` (`83.6%`, Adversarial `±1`-Clock Edge Uncertainty)
- **What it is:** Live RTL stress test (`test_v03_input_doubt.py`, `tb_v02_input_doubt.v`) injecting
  random per-edge `0` or `1`-clock (`16.67 ns`) discrete input timing uncertainty across 11
  protocol scenarios × 5 random seeds (`55` total runs).
- **9 of 11 scenarios pass `5/5` (`100.0%`):**
  - `uart_115k_1p5m` (`5/5`), `spi_modes_0_3` (`5/5`), `i2c_full_tcam` (`5/5`),
    `can20a_1mbps_corr` (`5/5`), `can20a_1mbps_ind` (`5/5` with `CLC0 sustain=4`),
    `usb11_dpll0_corr` (`5/5` correlated diff-pair at `±1.5%` drift), `eth10b_ieee_corr` (`5/5`
    10BASE-T at IEEE `+100 ppm` even with `33.3%` half-bit edge doubt!), `ouch_7p5m_ind` (`5/5`
    independent 6-pin skew), and `l2_ptp_ind` (`5/5` independent 6-pin skew).
- **The 2 cliff scenarios that fail (9 of 55 runs):**
  - `usb11_dpll0_ind` (**`1/5`**): Independent `16.67 ns` skew between `D+` and `D-` synthesizes
    false 1-clock `SE0` (End-of-Packet) states on a differential pair. *Engineering guidance:*
    length-match `D+`/`D-` traces on adjacent `uio` pins (`docs/PHYSICAL_TIMING_AND_PMODS.md`).
  - `eth10b_drift_corr` (**`0/5`**): Stacks **`16.67 ns` (`33.3%` of a `50 ns` half-bit)**
    discrete edge uncertainty *on top of* extreme `±1.5%` (`15,000 ppm`, `150×` IEEE spec) clock
    drift, pushing the DPLL past its tracking cliff (whereas realistic IEEE `±100 ppm` passes
    `5/5`).

### 1.3 Other Partially-Passing Boundary / Sweep JSONs
- **`dpll_shmoo_results.json` (`255` live RTL points):** Deliberate 2D/3D Drift × Jitter ×
  Run-Length Shmoo grid mapping both the passing interior and the expected out-of-envelope
  failure region (`97.25%` match against the analytical DPLL lock formula).
- **`proto_space_results.json` (`299/300` interior, `9/10` boundary, `25/25` pairs) &
  `proto_space_adversarial_results.json` (`503/504` unseen, `53/54` tuples, `28/28` exact
  `±1`-cycle probes):** Combined blinded 7D protocol-space sweep (`803/804` compiled, **`802/804`
  = `99.75%`** live RTL PASS); the 2 remaining misses are explicitly logged in the JSON failure
  arrays rather than filtered out.
- **`ood_protocol_space_results.json` (`758/768` = `98.7%` + `68/68` concurrent):** Wave 11B
  out-of-distribution sweep (`0` RTL bugs; `6` open-loop non-DPLL quantization misses at high
  baud/PWM rates + `4` compiler cases fixed in subsequent commits).
- **`adv_math_01_rtc_sram_dma_200_results.json` (`236` live runs):** Intentionally spans both
  sides of the Real-Time Calculus (RTC) admission cliff: `111/111` RTC-admitted cases pass
  (`100.0%` soundness, `0` false admits), while `95/125` RTC-rejected overload cases genuinely
  overflow/drop in live RTL as predicted.

---

## 2. Complete Inventory of `v02/verif/` JSON Artifacts

| Artifact Path | Campaign / Purpose | Summary Result |
|---|---|---|
| `results/autonomous_demos_v037.json` | `v0.3.7` Zero-RTL autonomous hardware showcase demos (`test_autonomous_demos_v037.py`, `/usr/bin/sigrok-cli` `0.7.2`, `0` host SPI) | **`2/2` PASS (`4.80s`)**: Hung-I2C 9-SCL UM10204 auto-recovery (`34.80 µs`, `0` OD viols, transparent retry `0x50 [0xA5, 0x3C]`) + Hardware Pin-Crossbar Cable Auto-Discovery across 3 scrambled 4-wire cables (`~122 µs`, unmodified SPI VLIW binary, `0` contention) |
| `results/fuzz_compiler_adversarial_v036.json` | `v0.3.6`/`v0.3.7` 2-axis adversarial CFG/OE/Hi-Z & non-uniform wheel/`div`/two-step timing fuzzer (`fuzz_compiler_adversarial_v036.py`, `1,840` cases + `96` live frozen-RTL checks) | **`0` real bugs** post-fix (uncovered & fixed `BUG-P2A-01..10` + `v0.3.7` `FLOW_RPT` inside-repeat & multi-step padding): Axis 1 `580` gen / `468/468` PASS (`19` intentional reset-Hi-Z packs, `0` OD viols, `48/48` live RTL exact); Axis 2 `1,260` gen / `784/784` PASS (`0` upper/lower/strict-tol/lost-edge violations, `48/48` live RTL `±0` clk exact) |
| `results/fuzz_rtc_smt_adversarial_v036.json` | `v0.3.6` 3-axis adversarial RTC/DMA, Z3 SMT VLIW packing/peephole, & hostile-input fuzzer (`fuzz_rtc_smt_adversarial_v036.py`, `1,575` cases + `36` live frozen-RTL cliffs) | **`0` real bugs** post-fix (uncovered & fixed `BUG-P2B-RTC-01..03`, `COMP-01..02`, `SAFETY-01`, `CRASH-01..03`, `SMT-01`): Axis 3 `0/640` sim & `0/36` live RTL false admits (`36/36` sim==RTL); Axis 4 **`469/469` Pass-3 peephole UNSAT** (`0` SAT, `0` UNKNOWN); Axis 5 `0/455` crashes/miscompiles (`452` clean rejects + `3` intentional valid HW features) |
| `results/eth10_onchip_responder_v035.json` | `v0.3.5`/`v0.3.6` 100% autonomous on-chip Byte-Engine 10BASE-T ARP + ICMP Ping responder (`/usr/bin/tshark` `4.2.2`) | **`5/5` PASS** (`244` BE words + `5` TX / `14` RX VLIW, **`0/46,587` host SPI**, `5` NLPs ignored, on-chip `CRC0` RX `0xDEBB20E3` + TX FCS-32 + RFC 1071 IPv4/ICMP checksums, `65.08 µs` 64B ARP + `89.25 µs` 74B ICMP `"BRAAVOS-ONCHIP-PING-OK! v035"`, wrong-IP ARP & 1-bit bad-FCS ARP dropped) |
| `real_protocol_catalog/results.json` | `v0.3.5` 16-protocol named real-world bidirectional `.bproto` showcase pack (frozen `v0.3.3` RTL) | **`16/16` PASS (`18/18` pytest)**: **`10/16` true bidirectional TX+RX** + `6` TX (NEC IR `1×` compile + `75×` integer prescaler sim; `15/16` unscaled real-time), `0` OD violations, `0` contention |
| `results/cdc_audit_gl_v035.json` | `v0.3.5` Structural 2-FF CDC proof on actual `91,027`-instance routed CI GL netlist (`bcb8f26e...`) | `PASS` (`16/16` data pins pure 2-FF, `687` clk-tree nets, `rst_n` `PASS_WITH_ADVISORY`, `ena` `PASS_UNUSED`, `0` failures) |
| `results/signoff_audit_v034.json` | Cryptographic physical sign-off audit (CI `52182769925` vs frozen `5c15dbb`) | `PASS` (`49/49` strict checks, SHA-256 + Magic/slew forensics, `vpwr_all_shapes_connected: true` & `vgnd_all_shapes_connected: true` across `project-irdropreport.log` & `irdrop.rpt`) |
| `results/cdc_audit_v034.json` | Structural 2-FF CDC audit (frozen RTL + negative self-tests) | `PASS` (`16/16` data pure 2-FF, `rst_n` advisory, `ena` unused, `3/3` neg self-tests caught) |
| `results/external_decoders_v034.json` | Unmodified `sigrok-cli 0.7.2` + `tshark 4.2.2` VCD decode | **`12/12` PASS** (`7/7` positive + `5/5` fault controls) |
| `results/fullstack_peers_v034.json` | Full-stack multi-packet peer sessions (`sigrok-cli 0.7.2` + `tshark 4.2.2`) | **`3/3` PASS** (USB 1.1 LS 18-pkt HID enum; 10BASE-T ARP/ICMP Ping host-assisted precursor superseded by `eth10_onchip_responder_v035.json`; CAN 2.0A `DLC=4/8` arb-loss/retry) |
| `results/gl_sdf_3corner_v034.json` | Post-layout 3-corner SDF GL sim + `104/104` Magic overlap coordinate audit | **`6/6` PASS @ 60 MHz** (`slow`/`typ`/`fast`, `41,231/41,231` SDF timing cells + `703/89,679` top clk/IO `INTERCONNECT`s, `0` X/Z leaks, overclock neg-ctrls failed, `104/104` Magic inside 4 SRAM bboxes) |
| `results/formal_nonvacuity.json` | `v0.3.4` Formal non-vacuity mutation audit + exhaustive illegal opcode sweep | **`10/10` (`100.0%`) formal mutants CAUGHT**; **`1,059` illegal opcodes** (`658` VLIW + `401` BE, `0` X/OD/hang) |
| `results/v034_edge_cases.json` | `v0.3.4` Adversarial edge-case bug-hunt & `BUG-TV-01..03` live RTL timing audit | `16/16` 8-phase CSR, `16/16` slow-host, `8/8` SPI `CS_N` abort, `6/6` $S_4$ symmetry, `44/44` live RTL timing; discloses same-cycle W1C race |
| `drand_blind_pack/results.json` | Public-beacon `drand` round `6766518` blind unseen-protocol draw (`draw_receipt.json`) | **`5/5` PASS** (`4/5` TX-only + `1/5` bidirectional TX+RX `unio_microchip` live slave `SAK` -> SRAM #3 via DMA1) + **`4/4` negative checks** |
| `formal_v02_results.json` | Yosys MiniSAT core safety proofs (11 RTL modules, `13/13` harnesses) | **`38` Q.E.D. + `1` intentional CEX witness (`39/39` PASS)** |
| `formal/formal_v03_isolation_results.json` | Yosys MiniSAT thread/peripheral non-interference | **`9/9` Q.E.D.** (`0` CEX) |
| `formal/equiv_gl_results.json` | Formal `RTL === Gate-Level` equivalence (`equiv_induct`) | **`13/13` proven** (`9,405/9,405` `$equiv` cells) |
| `mutation_v02_results.json` | Full-chip parallel RTL mutation testing | **`86/86` (`100.0%`) killed** |
| `mutation_compiler_results.json` | 5-pass Compiler v2 mutation testing | **`30/30` (`100.0%`) killed** |
| `interop_gl_results.json` | Third-party MIT Verilog IP interop (RTL + flattened GL) | **`5/5` RTL & `5/5` GL PASS** (`4,309` FFs randomized) |
| `synth_gl_randinit_results.json` | Randomized flop power-up immunity (6 modes incl. ALL1/ALL-X) | **`18/18` PASS** (`0` X-leakage) |
| `fuzz_v03_gl_golden_results.json` | Gate-level golden-model lockstep fuzzer (`4,309` FFs rand) | **`208/208` PASS** (`0` mismatches, `0` X-leaks) |
| `fuzz_v02_results.json` | Constrained-random barrel-core differential fuzzer | **`152/152` PASS** (`445,056` checks, `0` mismatches) |
| `fuzz_v02_soc_results.json` | Full-SoC Byte-Engine/Mailbox/CRC/SRAM #3 arbiter fuzzer | **`125/125` PASS** (`2.85M` cycles, `0` mismatches) |
| `fuzz_adversarial_results.json` | Targeted adversarial compiler v1 differential fuzzer | **`140/140` PASS** (`+44` neg rejections) |
| `fuzz_compiler_v2_results.json` | Compiler v2 feature differential fuzzer (live RTL) | **`120/120` PASS** (`+40` neg rejections) |
| `fuzz_compiler_ood_results.json` | Out-of-distribution compiler fuzzer (live RTL) | **`150/150` PASS** |
| `guided_compiler_fuzz_results.json` | Wave 13 guided compiler fuzz + Z3 timed TV + live RTL | `145/145` Z3 UNSAT + `30/30` live RTL PASS |
| `smt_timed_tv_results.json` | Wave 12 Alive2-style Z3 QF_BV timed translation validation | **`382/382` UNSAT** (`6/6` neg controls caught SAT) |
| `redteam_software_audit_results.json` | Baud rounding cliffs, RTC fail-closed, compiler round-trip | `PASS` (`174` baud, `107/107` RTC, `17/17` comp, `8/8` deep Z3) |
| `rtc_admission_results.json` | Wave 12 RTC admission cliff verification | `16/16` live RTL cliff checks PASS |
| `ouch_itch_hft_results.json` | Custom framed binary ITCH/OUCH latency & kill-switch suite | **`6/6` PASS** (`50.0 ns` reflex, `0` jitter) |
| `vcd_verify_v02_results.json` | Independent VCD wire-level timing checker | **`5/5` PASS** (`0` violations) |
| `learn_fsm_v03_results.json` | Active L* Mealy automata learning (I2C target + JTAG TAP) | `10.90M` cycles, `0` I2C bugs, JTAG IEEE 1149.1 conformant |
| `deep_chaos_results.json` | Wave 13 multi-subsystem chaos (post-`da1cd70`) | `40/40` hot-restart, `30/30` 4-master, `20/20` dynamic `tdiv` |
| `adv_math_01..05_*_results.json` | Wave 14 5-track adversarial math campaign (`1,026` live RTL) | `111/111` RTC sound; `1,352/1,352` Z3; `248` wire; `224` OD/glitch; `208/208` iso + `4/4` k-ind |
| `proto_space_results.json` | Wave 7B 5-seed blinded 7D protocol space | `299/300` interior, `25/25` pairs, `9/10` boundary |
| `proto_space_adversarial_results.json` | Wave 8E 9-seed adversarial 7D protocol space | `503/504` unseen, `53/54` tuples, `28/28` exact boundary |
| `ood_protocol_space_results.json` | Wave 11B OOD 7D protocol space | `758/768` (`0` RTL bugs; `6` open-loop quant limits) + `68/68` conc |
| `dpll_shmoo_results.json` | 255-point DPLL Drift × Jitter × Run-Length Shmoo envelope | `97.25%` analytical lock-boundary agreement (cliff mapper) |
| `edge_case_chaos_results.json` | Wave 11C corner-case & 10–30 Mbps Manchester cliff sweep | `37/59` (`24/24` Classes 1–4 PASS; `13/35` >20M cliff sweep — see §1.1) |
| `input_doubt_v03_results.json` | Adversarial `±1`-clk (`16.67 ns`) edge-uncertainty stress | `46/55` (`9/11` scenarios `5/5`; 2 cliff probes — see §1.2) |
