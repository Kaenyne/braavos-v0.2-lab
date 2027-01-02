# Jane Street Protocol Emulator ASIC Competition — Judging Rubric & BRAAVOS Evidence Map

> **Active Release (`v0.4.1`):** Authoritative `v0.4.1` frozen silicon (`v0.4.1-silicon` → `734b7c4`, original Cloud CI GDS Run `53101752250` **`53/53` strict sign-off PASS**; historical release tag `v0.4.1` at `95842ac` never moved; GDS reverification Run `53217822005` on `6b52869`, `4/4` green; `100%` 3-corner SDF, `4,433/4,433` routed PDK `RTL === GL`, `16/16` routed CDC, `18/18` blind programmer trial, `1,040/1,040` hostile fuzz, `540/540` `.bproto` diff-fuzz, `1,200`-flip software Lockstep Twins, `fastTri` `84/160`) is summarized in [`README.md`](../README.md), [`docs/RELEASE_MANIFEST.md`](RELEASE_MANIFEST.md), [`docs/KNOWN_LIMITATIONS.md`](KNOWN_LIMITATIONS.md), and [`docs/HISTORY.md`](HISTORY.md). The detailed criterion mapping below preserves the historical `v0.3.3`–`v0.3.6` (`5c15dbb`) baseline analysis for continuity; all silicon metrics remain pre-silicon EDA/simulation (`UNMEASURED` on physical dies).

This document maps the official judging criteria from the
[Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/)
announcement and FAQ (Sep 10, 2026; Tiny Tapeout `ttihp27a`, IHP `sg13cmos5l`, 8×4 tiles,
~4 winning designs, Jan 18, 2027 11:59pm AoE deadline) directly onto **BRAAVOS** — documenting
verified evidence, exact reproduction commands, and honest open limitations.

---

## 1. Official Competition Criteria

Jane Street notes *"There's no fixed weighting"*, while clearly highlighting seven core evaluation
dimensions across the announcement and FAQ:

| # | Dimension | Suggested Weight | Verbatim Competition Priority |
|---|---|---:|---|
| **1** | **Flexibility & Unseen-Protocol Reprogrammability** *(Primary)* | 25% | *"Flexibility is the main thing: can the chip be reprogrammed to support protocols it wasn't designed for?"* |
| **2** | **Unique Architecture & 8×4 Area Utilization** | 15% | *"We're particularly interested in projects with unique functionality... anything unique your architecture makes possible... each winner takes up a full 8x4 slot, so we'll favor designs that make the most of the area."* |
| **3** | **Protocols Demonstrated, Concurrency & On-Chip Work** | 15% | *"Start with UART, SPI, and I2C. Stretch goals include low-speed USB and 10Mbit Ethernet. Other interesting protocols: JTAG, SWD, PS/2, CAN... Running protocols concurrently, or supporting both controller and target roles, is a plus... For USB and Ethernet, the more of the protocol work (line coding, CRC, clock recovery) your chip does itself, the better."* |
| **4** | **Software Toolchain & Reprogrammability** | 10% | *"Whatever you build, include the software side: an assembler or toolchain (or bitstream flow) and example programs for the protocols you support."* |
| **5** | **Design & Verification Methodology (AI-Era Rigor)** | 15% | *"novel approaches to design and verification methodologies... formal methods, random constrained tests, AI-assisted verification... As AI-assisted chip design becomes more common, we believe verification will be an extremely important aspect of the ASIC design flow going forwards... strongly recommend gate-level simulation."* |
| **6** | **Physical Silicon Sign-Off & Hardware Realism** | 10% | Clean Tiny Tapeout `ttihp27a` GDS + precheck + LVS + IR-drop + gate-level simulation + realistic RP2350 60 MHz / ±92 ppm crystal / pad-mux jitter / `rst_n` reset / documented external Pmods. |
| **7** | **Write-Up Clarity, Reproducibility & Demo** | 10% | *"We'll also weigh your write-up heavily, how easy it is to read, and how clearly it explains any new techniques or flows you introduce"* + open-source reproducibility + transparent AI usage disclosure + optional demo/FPGA. |

---

## 2. Criterion-by-Criterion Mapping to BRAAVOS `v0.3.3`–`v0.3.6`

### 2.1 Flexibility & Unseen-Protocol Reprogrammability (Primary Criterion)

* **BRAAVOS Architecture & Evidence:**
  * **Programmable 1..8-slot asymmetric TDM VLIW barrel core** (`v02/rtl/braavos_v02_barrel_core.v`):
    4 hardware threads sharing a `512×32` dual-SRAM code store (`128` 32-bit VLIW bundles per thread)
    with a programmable schedule wheel (`[0,1,2,3]` balanced 4-way at 15 MHz/thread, `[0,1,2]` for
    full-duplex 10BASE-T, `[0,0,0,0]` at full 60 MHz single-thread) and zero-overhead `FLOW_RPT`
    hardware loops.
  * **Per-instruction orthogonal VLIW I/O & OE control:** 32-bit bundles combine TX shift/drive,
    RX sample/arbitration-check, dynamic per-cycle push-pull/open-drain OE control, side-set,
    hardware CRC step, control flow, and 3-bit cycle delay in one word.
  * **General-purpose 60 MHz programmable pin front-end & co-processors:** 4× LUT4 Pin-CLCs with
    saturating sustain counters, 6-rule wildcard TCAM reflex engine (`16.7 ns` response), 2× 60 MHz
    fractional PI-DPLLs, parallel 16-bit Byte-Engine (`512×16` SRAM #3), dual-channel burst DMA,
    and 60 MHz RLE logic analyzer/glitch fuzzer (`512×16` SRAM #4).
  * **Large-scale unseen-protocol validation:** `802/804` (`99.75%`) live RTL pass across a
    multi-seed blinded 7-dimensional protocol-space benchmark (`299/300` random + `503/504`
    adversarial protocols, `25/25` concurrent pairs, `53/54` multi-protocol tuples, `28/28` exact
    ±1-cycle boundary probes) compiled automatically from `.bproto` specs. *(Honest note: `798/804`
    passed on the original PWM test harness; the `+4` passes reflect fixing PWM test-harness
    framing/tolerance checks with zero RTL changes.)*
  * **Cryptographic public-beacon (`drand`) blind real-world protocol draw (`5/5` PASS + `4/4`
    negative checks):** From a pre-committed 24-protocol catalog (`catalog_sha256` `dbec1f01...`),
    League of Entropy **`drand` round `6766518`** (`curl -sS https://api.drand.sh/public/6766518`)
    drew 5 unseen real-world protocols (`iso7816_t0`, `dali_iec62386`, `unio_microchip`, `lin_2_1`,
    `wiegand_26`). All **`5/5` compiled via unmodified `.bproto`, passed Dual-Bound timing & RTC
    admission, and passed live RTL simulation** (`0` open-drain violations, `0` contention,
    `≤0.456%` max edge error) alongside **`4/4` negative checks** (`PinSafetyError`, `TimingError`,
    corrupted ISO 7816 even parity, corrupted LIN 2.1 enhanced checksum) — zero RTL changes
    (`v02/verif/drand_blind_pack/results.json`, `draw_receipt.json`). *(Scope note: `4/5` drawn
    protocols are TX-only — `iso7816_t0` with precomputed parity, `dali_iec62386`, `lin_2_1` with
    precomputed checksum, and `wiegand_26` — while `1/5`, `unio_microchip`, is bidirectional TX+RX
    with live slave `SAK` captured to SRAM #3 via DMA1.)*
  * **`v0.3.5` 16-Protocol Named Real-World Bidirectional `.bproto` Showcase Pack (`16/16` PASS /
    `18/18` pytest):** Demonstrates breadth across embedded, debug, audio, industrial, lighting,
    automotive, and avionics protocols compiled from `.bproto` and run live on frozen `v0.3.3` RTL
    (`v02/verif/real_protocol_catalog/results.json`): **`10/16` true bidirectional TX+RX** (SMBus
    2.0 PEC, 1-Wire DS18B20 `480 µs` real-time, PS/2 Keyboard, JTAG TAP IDCODE, ARM SWD DPIDR,
    QSPI 4-thread Quad read, Philips I2S `1.5 MHz`, Modbus RTU CRC-16, MIDI `31.25k`, DHT22
    `850 µs` real-time 40-bit RX) + **6 TX protocols** (MIL-STD-1553B, DMX512-A, WS2812B, ARINC
    429, SAE J2716 SENT, NEC IR [*honest note: `1×` compile (`div=11249`) + `75×` integer prescaler
    RTL sim (`div=149`); `15/16` run unscaled real-time*]), with `0` open-drain violations and `0`
    contention.
* **Honest Limitations & Open Gaps:**
  * **16.67 ns (1-clock) edge resolution:** All pin transitions align to the 60 MHz rising clock
    edge (no sub-clock delay lines or DDR half-clock output stage), which caps USB at 1.5 Mbps
    Low-Speed (no 12 Mbps Full-Speed USB) and limits drifting links above ~20 Mbps.
  * **1-bundle/clock aggregate barrel issue width:** Under heavy 4-way simultaneous fast-protocol
    workloads (`20–150 ns` bit periods), sharing one 60 MHz VLIW issue pipeline limits concurrent
    throughput compared to 4 independent full-rate cores.

### 2.2 Unique Architecture & 8×4 Area Utilization

* **BRAAVOS Evidence:**
  * **Full 8×4 utilization (`70.65%` total / `65.47%` stdcells, `45,854` stdcells + 4× IHP
    `RM_IHPSG13_1P_512x16_c2_bm_bist` SRAM macros = 4 KB total)** on `1724.16 × 710.64 um`
    (`1.225 mm²`), with exact `0.000 um` simultaneous site-grid and Metal4 PDN corridor alignment.
  * **Unique on-chip capabilities enabled by the architecture:**
    1. *Asymmetric `L <= 8` TDM wheel + 32-bit VLIW barrel* (allocates unequal cycle budgets across
       fast and slow concurrent protocols).
    2. *60 MHz Pin-CLC + 6-rule TCAM reflex unit* enabling deterministic 1-cycle (`16.7 ns`) pin
       overrides, `0.00 ns`-jitter 24-bit hardware timestamps, and a **50.0 ns (3-cycle) all-engine
       hardware risk kill-switch**.
    3. *Dedicated `512×16` 60 MHz RLE logic analyzer & TCAM-triggered multi-shot glitch fuzzer*
       (`braavos_v02_la_fuzzer.v`, `ext3_tcam_auto_fuzzer.v`) for self-contained silicon debug and
       protocol fault injection.
    4. *Two-device lockstep comparator (`braavos_pair.v`)* driven by dual independent 60 MHz
       fractional PI-DPLLs (`braavos_v02_dpll.v`) + per-pin Majority-3/deglitch EMI filter
       (`ext1_pin_glitch_filter.v`), comparing oppositely drifting live streams on-chip and
       returning a 12-byte SPI verdict burst.
    5. *4×4 1-cycle thread crossbar + dual-channel autonomous burst DMA* (`ext2_thread_xbar_dma.v`)
       with ready-channel `TX+BANK+TURN` arbitration bridging thread FIFOs and SRAM #3/#4 without
       host intervention.
    6. *100% latch-free synchronous flip-flop RTL* — avoids uncharacterized CMOS5L analog/delay-cell
       PVT spread.
* **Honest Limitations & Open Gaps:**
  * Documented frozen-RTL edge behaviors with explicit software mitigations (`docs/EVIDENCE_LEDGER.md`
    `C8`, `C12`, `C13`): static `CH0 > CH1` TX-push priority during simultaneous dual-TX skid stalls
    (modeled in RTC), 1-cycle `dma_done_irq_o` pulse on exact final-word + CSR abort/start collision,
    1-cycle IMEM write steal if the host patches live IMEM while threads run, same-cycle
    cross-channel W1C/status-clear race (`ext1_pin_glitch_filter`, `pin_fe`, `barrel_core`, `ext2`),
    and the raw TCAM override CSR OD contract (statically enforced by the `.bproto` compiler).

### 2.3 Protocols Demonstrated, Concurrency & On-Chip Protocol Work

* **BRAAVOS Evidence (`v02/test/`, `v02/verif/results/`, `v02/docs/verification.md`):**
  * **Base Protocols:** UART (9.6k–1.5 Mbaud full-duplex + auto-baud), SPI (controller & target,
    modes 0–3), I2C (controller & target with clock stretching & open-drain arbitration).
  * **Stretch Goals (High On-Chip Protocol Work & Full-Stack Multi-Packet Peer Sessions):**
    * **USB 1.1 Low-Speed (1.5 Mbps TX+RX):** On-chip NRZI/bit-stuffing, hardware CRC-5/CRC-16,
      fractional PI-DPLL clock recovery (`+1.5%` vs `-1.5%` opposite drift + 61 EMI spikes rejected
      by Ext1), plus **`v0.3.4` full-stack 18-packet HID enumeration** (`SETUP`/`DATA0`/`ACK`,
      `IN`/`DATA1`/`ACK`, `OUT`/`DATA1`/`ACK`, `SET_ADDRESS 5`, EP1 HID report `[01 FF 7E 01]`,
      `6/6` CRC-5 OK, `6/6` CRC-16 OK, `0` contention) verified by unmodified **`sigrok-cli 0.7.2`**
      (`v02/verif/results/fullstack_peers_v034.json`).
    * **10BASE-T Ethernet (10 Mbps full-duplex TX+RX):** On-chip Manchester encoding/decoding, dual
      hardware IEEE 802.3 CRC-32 (`CRC0`/`CRC1`), fractional PI-DPLL clock recovery verified across
      `[-4.0%, +4.25%]` frequency drift (400× IEEE 802.3 ±100 ppm spec), dual-stream lockstep
      comparison on 64-byte frames, and **`v0.3.5`/`v0.3.6` 100% Autonomous On-Chip Byte-Engine 10BASE-T
      ARP + ICMP Echo ("Ping") Responder** (`v02/verif/results/eth10_onchip_responder_v035.json`,
      `v02/verif/test_eth10_onchip_responder.py`): `244` Byte-Engine words + `10` station config
      words in SRAM #3 + `5` TX / `14` RX VLIW insns running with **0 host SPI transactions across
      all `46,587` session cycles**, `5` IEEE 802.3 NLPs ignored, on-chip HW `CRC0` RX verification
      (`0xDEBB20E3`) + outgoing TX FCS-32, and on-chip RFC 1071 IPv4 + ICMP checksum recomputation,
      emitting a **`65.08 µs` (`3,905` clks) 64B ARP Reply** (`FCS 0xf2d33814`) and **`89.25 µs`
      (`5,355` clks) 74B ICMP Echo Reply** (`FCS 0xb7da7acf`, `"BRAAVOS-ONCHIP-PING-OK! v035"`)
      while dropping wrong-IP ARPs and 1-bit-corrupted bad-FCS ARPs cleanly (**`5/5` PASS** via
      unmodified `/usr/bin/tshark` `4.2.2`: `eth.fcs.status == 1`, `ip.checksum.status == 1`,
      `icmp.checksum.status == 1`; supersedes the `v0.3.4` host-assisted precursor in
      `fullstack_peers_v034.json`).
  * **Additional, Blind-Drawn & Domain-Showcase Protocols:** CAN 2.0A (1 Mbps + DPLL bit resync +
    **`v0.3.4` `DLC=4/8` arbitration-loss & auto-retry** decoded by `sigrok-cli 0.7.2` with `21`
    stuff bits & `0` OD violations), **`v0.3.5` 16-Protocol Named Real-World Bidirectional `.bproto`
    Showcase Pack** (**`16/16` PASS / `18/18` pytest** on frozen `v0.3.3` RTL: **`10/16` true
    bidirectional TX+RX** — SMBus 2.0 PEC, 1-Wire DS18B20 `480 µs` real-time, PS/2 Keyboard, JTAG
    TAP IDCODE, ARM SWD DPIDR, QSPI 4-thread Quad read, Philips I2S `1.5 MHz`, Modbus RTU CRC-16,
    MIDI `31.25k`, DHT22 `850 µs` real-time 40-bit RX; plus **6 TX** — MIL-STD-1553B, DMX512-A,
    WS2812B, ARINC 429, SAE J2716 SENT, NEC IR [`1×` compile + `75×` integer prescaler sim]; `0` OD
    violations, `0` contention; `v02/verif/real_protocol_catalog/results.json`), `5/5` `drand` round
    `6766518` unseen real-world protocols (`iso7816_t0`, `dali_iec62386`, `unio_microchip`,
    `lin_2_1`, `wiegand_26`), LIN 2.2A + DPLL, IEEE 802.3 Clause 22 MDIO, IRIG-B unaligned ternary
    PWM, **wire-speed 5 Mbps 8b/10b** (dual-polarity `K28.5` Pin-CLC lock + on-chip Byte-Engine LUT
    decoder & running-disparity checker), **Layer-2 Ethernet IEEE 1588v2 PTP** (`0.00 ns` timestamp
    jitter with decoy rejection), and **two-tier NASDAQ ITCH/OUCH risk filter** (`50.0 ns` TCAM
    kill-switch + on-chip Byte-Engine exact `Shares > 25,000` check).
  * **Concurrency & Independent Interop:** `15.25 Mbps` 4-thread simultaneous overlap (`UART + SPI +
    MDIO + OUCH`), UART→SPI live bridge, **`12/12` unmodified `sigrok-cli 0.7.2` & `tshark 4.2.2`
    external decoder checks** (`7/7` positive + `5/5` fault controls,
    `v02/verif/results/external_decoders_v034.json`), and **5/5 third-party MIT Verilog IP
    interoperability tests** (`alexforencich/verilog-uart`, `verilog-i2c`, `verilog-ethernet`,
    `nandland/spi-master`, plus 3-core simultaneous overlap) passing on **both RTL and flattened
    gate-level netlist**.
* **Honest Limitations & Open Gaps:**
  * No USB 1.1 Full-Speed (12 Mbps) due to the 16.67 ns clock grid.
  * NASDAQ ITCH/OUCH showcase uses pre-staged custom synchronous SOF/LEN/CRC framing in RTL
    simulation rather than a full TCP/UDP exchange network stack.
  * No physical FPGA-to-external-IC hardware interoperability captures yet.

### 2.4 Software, Toolchain & Reprogrammability

* **BRAAVOS Evidence (`v02/compiler/`, `v02/sw/`):**
  * **5-Pass VLIW Protocol Compiler v2 (`.bproto` DSL):** High-level declarative syntax with
    first-class support for all on-chip peripherals (`dpll`/`wait_dpll`, `glitch_filter`, `event`,
    `dma`, `pair_compare`, `auto_fuzzer`, user counters), automatic pin-to-lane allocation, Pin-CLC
    LUT4 synthesis, dependency-preserving DAG VLIW packing (`1.53×` density), exact cached
    branch-and-bound `L <= 8` asymmetric TDM wheel synthesis, 4-stage cross-bundle peephole
    optimization, and static open-drain & OE pin-safety checks (`PinSafetyError` guards).
  * **Compile-Time Static Guarantees (Hardened in `v0.3.4`–`v0.3.6`):**
    * *Dual-Bound `d_max` Timing Verifier (`v02/compiler/timing_verifier.py` + `scheduler.py`):*
      Statically verifies worst-case circular wheel edge deadlines (`d_max`) and average
      bitrate/oversampling budgets using **exact `w × w` wheel-phase composition** (with
      `BUG-TV-01..03` and `v0.3.6` `BUG-P2A-01..10` fixed; `1,196`-representative non-uniform wheel
      sweep rejects all `5/5` false-admit `gaps=[1,5]` 270-clk wheels and matches `6/6`
      `gaps=[2,4]`/`[4,2]` exact `[288, 292]` RTL bounds; **`0/1,140`** timing bound/tolerance
      violations across `v0.3.6` Axis 2 + `48/48` live RTL `±0` clk exact).
    * *`v0.3.5`/`v0.3.6` CFG Reachable-OE Dataflow & Staged-Hi-Z Side-Set Safety Pass (`v02/compiler/ir.py` +
      `scheduler.py`):* Resolves `BUG-W14D-02`, `BUG-W14D-01`, and `BUG-P2A-01..10` by deferring
      safe Lane-1 staged-Hi-Z drives onto `enable_oe` (verified live on frozen RTL in
      `test_16_regression_lane1_staged_hiz_two_pins_no_early_oe` with exact `ZZ -> 1Z [20 clks] ->
      11` trace), failing closed with `PinSafetyError` on `MAYBE_HIZ` or Lane-3 Hi-Z, and achieving
      **`0` real compiler bugs across `580` adversarial CFG/OE/Hi-Z programs + `48/48` live RTL**.
    * *Whole-Chip Real-Time Calculus (RTC) Admission Engine (`v02/compiler/rtc_admission.py`):*
      Computes exact discrete-time arrival/residual-service curves across the 4-master SRAM #3
      hierarchy (`Host SPI > Byte-Engine > DMA0 / DMA1`), hardware `CRC0`/`CRC1` mutex, exclusive
      FIFO ownership, `braavos_fifo.v`'s exact `B_max <= 3` cliff, and **hard-deadline non-blocking
      TX pre-edge visible-supply verification** (`360/360` isolated boundary cases exact: `307`
      admits / `53` rejects / `0` false admits / `0` false rejects; `v0.3.6` `BUG-P2B-RTC-01..03`
      fixed -> **`0/640` sim & `0/36` live RTL false admits**; `40/40` RTC unit tests).
  * **Verified Software Suite & Host Loader:** **`94/94` compiler unit tests + `40/40` RTC unit
    tests = `134/134` total compiler/RTC pytest**, **`16/16` RP2350 loader tests @ `5 MHz` default
    SCK (`150/150` combined)**, **`17/17` live RTL compiler cocotb (`82/82` total CI cocotb)**,
    **`30/30` (`100%`) compiler mutants killed**, RP2350 SPI loader (`v02/sw/rp2350_loader.py`),
    JSON image export, and 35+ end-to-end `.bproto` example, `drand` blind-pack, and 16-protocol
    catalog programs verified live on RTL.
* **Reproduction Commands:**
  ```bash
  pytest -v v02/compiler/ v02/sw/test_rp2350_loader.py
  python3 v02/verif/mutate_compiler.py
  make -C v02/compiler WAVES=0
  pytest -v v02/verif/real_protocol_catalog/test_real_protocol_catalog.py
  pytest -v v02/verif/fuzz_compiler_adversarial_v036.py v02/verif/fuzz_rtc_smt_adversarial_v036.py
  ```

### 2.5 Design & Verification Methodology (AI-Era ASIC Rigor)

* **BRAAVOS Evidence (`v02/verif/`, `v02/verif/results/`, `v02/docs/verification.md`):**
  * **Formal Verification (RTL & Netlist):**
    * **47 Yosys MiniSAT formal SAT proofs Q.E.D. + 1 intentional CEX witness:** `38` core Q.E.D.
      proofs across all 11 RTL blocks (incl. **unmasked** `formal_v02_od_safety.v`
      `proof1c_od_combined_bmc8` & `proof1e_od_fullchain_fuzzers_bmc6` Q.E.D.) +
      `proof1d_od_override_cex_witness` exact Cycle-6 CEX witness (paired with `3/3` compiler
      `PinSafetyError` guards) + `9` thread-isolation Q.E.D. proofs.
    * **10/10 (100.0%) Formal Non-Vacuity Mutation Audit (`v02/verif/results/formal_nonvacuity.json`):**
      Planted RTL/compiler/RTC invariants (`M01`–`M10`) in an isolated sandbox all caught across
      Yosys MiniSAT, Thread Isolation BMC, `yosys-smtbmc`/Z3 k-induction, Z3 QF_BV timed TV, and
      RTC/CRC-mutex verifier (`0` repo RTL edits).
    * **Structural 2-FF CDC Netlist Proof (`cdc_audit_v034.json` & committed `cdc_audit_gl_v035.json`):**
      `16/16` external data pins verified pure 2-FF and committed on **both** frozen RTL
      (`v02/verif/results/cdc_audit_v034.json`) **and** the actual `91,027`-instance routed GL
      netlist (`v02/verif/results/cdc_audit_gl_v035.json`, SHA-256 `bcb8f26e...`, `687` clk-tree
      nets; `rst_n` audited `PASS_WITH_ADVISORY`, `ena` `PASS_UNUSED`, `3/3` negative CDC
      self-tests caught).
    * **13/13 Formal `RTL === Gate-Level` Equivalence (`equiv_induct`):** 12 submodules + full
      flattened `tt_um_lucasew0_braavos_v02` top-level (`9,405/9,405` `$equiv` cells proven, `0`
      unproven).
    * **Unbounded Z3 k-Induction:** 4 core Ext2 DMA arbiter theorems proved unboundedly Q.E.D.
    * **Alive2-Style Z3 SMT Timed Translation Validation:** `1,352` Wave 14B deep proofs (`K = 48..64`,
      `0` SAT, `0` UNKNOWN) + **`469/469` `v0.3.6` adversarial Pass-3 peephole UNSAT** (`0` SAT, `0`
      UNKNOWN) proving peephole/scheduled VLIW equivalence.
  * **Mutation Testing (Verification-of-Verification):**
    * **86/86 (100.0%) full-chip parallel RTL mutation kill score** (`v02/verif/mutate_v02.py`).
    * **30/30 (100.0%) compiler mutation kill score** across all 5 passes + v2 features
      (`v02/verif/mutate_compiler.py`).
  * **Independent External Oracles, Constrained-Random Fuzzing & Edge-Case Campaigns:**
    * **`v0.3.6` 5-Axis Adversarial Compiler/Timing/RTC/SMT/Hostile Fuzzing Campaign (`3,295` cases
      + `132` live frozen-RTL checks, `100%` oracle fidelity):** **Uncovered and fixed `20` real
      software/compiler/RTC bugs** (`BUG-P2A-01..10`, `BUG-P2B-RTC-01..03`, `BUG-P2B-COMP-01..02`,
      `BUG-P2B-SAFETY-01`, `BUG-P2B-CRASH-01..03`, `BUG-P2B-SMT-01`), then re-verified to **`0`
      real bugs across all `3,295` cases** (`0/1,140` timing violations, `0/640` RTC false admits,
      `469/469` Z3 peephole UNSAT, `0/455` crashes/miscompiles; `fuzz_compiler_adversarial_v036.json`,
      `fuzz_rtc_smt_adversarial_v036.json`).
    * **`5/5` autonomous on-chip 10BASE-T ARP/ICMP responder checks** via unmodified `/usr/bin/tshark`
      `4.2.2` (`0/46,587` host SPI cycles, incl. 1-bit bad-FCS drop, `v02/verif/results/eth10_onchip_responder_v035.json`) +
      **`12/12` unmodified `sigrok-cli 0.7.2` + `tshark 4.2.2` external decoder checks** (`7/7`
      positive + `5/5` fault-injection negative controls, `v02/verif/results/external_decoders_v034.json`)
      + **`3/3` full-stack peer sessions** (`v02/verif/results/fullstack_peers_v034.json`).
    * **`v0.3.4` Adversarial Edge-Case & Illegal Opcode Suite (`v02/verif/results/v034_edge_cases.json`,
      `formal_nonvacuity.json`):** `16/16` 8-phase TDM CSR start-phase races, `16/16` slow-host
      backpressure matrix (`0` silent corruptions), `8/8` mid-byte SPI `CS_N` target aborts (+
      `8/8` host SPI aborts + `16/16` idle/push phases), `6/6` $S_4$ thread/pin permutation
      symmetries, and `1,059` reserved/illegal opcodes (`658` VLIW + `401` BE, `0` X/OD/hang).
    * `152/152` barrel-core + `125/125` Full-SoC differential fuzzers (`3.3M+` cycles, `0`
      mismatches), `145 + 140 + 120` compiler RTL fuzz programs, and `1,026` Wave 14 adversarial
      live RTL runs.
  * **Post-Layout 3-Corner SDF & Randomized Gate-Level Verification:**
    * **`v0.3.4` Post-Layout 3-Corner SDF GL Sim (`v02/verif/results/gl_sdf_3corner_v034.json`):**
      **`41,231/41,231` SDF timing cells** (out of `45,693` active non-fill cells; `131,288`
      IOPATHs) + **`703 / 89,679` top-level clock/I/O `INTERCONNECT`s** + 4 SRAM macros annotated
      (`(TIMINGCHECK ...)` setup/hold checks come from 3-corner OpenSTA while Icarus simulates full
      cell IOPATH + top-level clock/I/O wire propagation), **`0` SDF errors/warnings**, **`6/6`
      PASS at 60 MHz** across `slow`/`typ`/`fast` (`61,200` cycles/corner, **`0` X/Z leaks**),
      strictly monotonic delays (SRAM `2.318/3.799/6.361 ns`, `uio` `1.860/2.861/4.638 ns`, `MISO`
      `1.105/1.634/2.553 ns`), plus overclock negative controls proving active SDF timing
      (`slow@100M` `2/6` FAIL, `slow@125M` `0/6` FAIL / `288` X-leaks vs `fast@100M` `6/6` PASS).
    * **8/8 official post-layout PDK `GATES=yes` CI tests** on the routed netlist, **18/18
      post-synthesis randomized flop-init GL tests** (`4,309` FFs, `0` X-leakage), and **5/5
      third-party MIT Verilog IP interop tests** on both RTL and flattened GL.
* **Honest Remaining Limitations (Frozen `5c15dbb` RTL):**
  * **Synchronous `rst_n` advisory (`C6`):** `v02/rtl/braavos_v02_top.v:45` computes `rst_a <= ~rst_n`
    (single-input unate inverter before stage-1 FF, physically glitch-free and audited
    `PASS_WITH_ADVISORY` on RTL & routed GL; requires `≥ 2` rising `clk` edges with `rst_n == 0`).
  * **Same-cycle cross-channel W1C / clear race (`C12`):** Disclosed honestly from `v034_edge_cases.json`
    (`ext1_pin_glitch_filter`, `pin_fe`, `barrel_core`, `ext2`) with clean software mitigation.
  * **Raw override CSR OD contract (`C13`):** Unconstrained host TCAM override CSRs can drive high
    on an OD pin (`proof1d` Cycle-6 CEX witness); statically prevented by `.bproto` (`3/3`
    `PinSafetyError` guards).

### 2.6 Physical Silicon Sign-Off & Hardware Realism

* **BRAAVOS Evidence (`v02/verif/results/signoff_audit_v034.json`, `cdc_audit_gl_v035.json`, `gl_sdf_3corner_v034.json`, `v02/physical/results/2026-12-27_v033_ci_52161333861/`):**
  * **Official Tiny Tapeout `ttihp27a` Cloud CI Sign-Off (frozen RTL `5c15dbb`, CI Runs `52161333861` & `52182769925`):**
    * `gds`: **PASS** (stock LibreLane 3.1.0 flow with 4× `512×16` IHP SRAM macros).
    * `precheck`: **PASS (10/10)** — `0` KLayout SG13CMOS5L DRC, `0` pin/boundary/layer/cell/analog/Verilog issues.
    * `gl_test`: **PASS (8/8)** on final routed post-layout netlist; **`49/49` strict cryptographic
      sign-off checks PASS** (`signoff_audit_v034.json`, with `vpwr_all_shapes_connected: true` &
      `vgnd_all_shapes_connected: true` verified across `check_db.log`, `project-irdropreport.log`,
      & `irdrop.rpt`).
  * **3-Corner 60 MHz Timing Closure (`16.667 ns`, `0.000 ns` setup/hold TNS):**
    * Setup slack: **`+1.239 ns`** slow (`1.08V, 125°C`, `64.82 MHz`), **`+6.887 ns`** typ (`1.20V, 25°C`, `102.25 MHz`),
      **`+9.676 ns`** fast (`1.32V, -40°C`, `152.67 MHz`).
    * Hold slack: **`+0.116 ns`** fast, **`+0.334 ns`** typ, **`+0.727 ns`** slow.
  * **Electrical, Reliability & Magic Overlap Localization:**
    * `0` max-fanout violations, `0` max-cap violations, `0` routing DRC, `0` LVS errors, `0`
      antenna violations (`75` diodes inserted).
    * **`104/104` (`100%`) Magic illegal overlaps coordinate-audited strictly inside the 4 IHP SRAM
      macro bounding boxes** (`28` `u_code_sram_lo` + `28` `u_code_sram_hi` + `24` `u_be_sram` + `24`
      `u_la_sram`; **`0` outside**, all `obsm4`/`metal4` crossings, `0` KLayout DRC, `0` LVS;
      consistent with the competition FAQ: *"It's fine to make Magic DRC non-fatal as long as the
      markers are all inside the macro"*).
    * Stock LibreLane IR-drop: **`0.345 mV` VPWR / `0.444 mV` VGND** (`vpwr_all_shapes_connected:
      true`, `vgnd_all_shapes_connected: true`); total power **`22.44 mW`** (`nom_typ_1p20V_25C`).
  * **Hardware Realism:** Designed for the RP2350 60 MHz clock (with explicit ±92 ppm crystal and
    external-oscillator note for IEEE 802.3 10BASE-T ±100 ppm tolerance; hardware DPLLs tolerate
    `[-4.0%, +4.25%]`), documented external Pmod/pull-up/transceiver BOMs
    ([`docs/PHYSICAL_TIMING_AND_PMODS.md`](PHYSICAL_TIMING_AND_PMODS.md)), and clean `rst_n` Hi-Z
    reset initialization verified across `ALL-0`, `ALL-1`, `ALL-X`, and 3-corner SDF simulation.
* **Honest Open Gaps:**
  * **`48 / 9 / 1` slow/typ/fast max-slew violations** in CI Run `52182769925` (at `0.75 ns`
    constraint), forensically broken down in `docs/PHYSICAL_TIMING_AND_PMODS.md` and `docs/EVIDENCE_LEDGER.md`
    (`C4`): includes **5 slow SRAM input pins** (`u_be_sram/A_DIN[10]` worst at `0.936 ns` vs
    `0.595 ns`) and **1 stdcell net** (`_40275_/A2` at `1.582 ns` slow).
  * No physical FPGA bring-up against real external ICs yet.

### 2.7 Write-Up Clarity, Reproducibility & Demo

* **BRAAVOS Evidence:**
  * Synchronized submission documentation anchored on `v0.4.1` (`734b7c4`, CI `53101752250` + reverification `53217822005`) and historical `5c15dbb` continuity:
    [`README.md`](../README.md), [`docs/RELEASE_MANIFEST.md`](RELEASE_MANIFEST.md),
    [`docs/KNOWN_LIMITATIONS.md`](KNOWN_LIMITATIONS.md), [`docs/HISTORY.md`](HISTORY.md),
    claim-by-claim [`docs/EVIDENCE_LEDGER.md`](EVIDENCE_LEDGER.md),
    transparent [`docs/AI_USAGE.md`](AI_USAGE.md), hardware bring-up guide
    [`docs/PHYSICAL_TIMING_AND_PMODS.md`](PHYSICAL_TIMING_AND_PMODS.md), diagnostic guide
    [`v02/verif/ARCHIVED_DIAGNOSTIC_RESULTS.md`](../v02/verif/ARCHIVED_DIAGNOSTIC_RESULTS.md),
    plus detailed specs ([`docs/architecture.md`](architecture.md),
    [`v02/docs/verification.md`](../v02/docs/verification.md),
    [`v02/docs/physical.md`](../v02/docs/physical.md)).
  * Fully open-source, reproducible CI (`.github/workflows/v02_verify.yaml`) and single-command
    local verification workflows.
* **Remaining Optional Pre-Deadline Polish:**
  * **GitHub Pages `viewer` Job:** Enable GitHub Pages on the submission repository so the optional
    `viewer` workflow job passes alongside `gds`, `precheck`, and `gl_test`.
  * **Optional Demo:** Record a concise walkthrough video or FPGA bring-up demonstration if
    hardware is available before Jan 18, 2027.

---

## 3. Pre-Submission Zero-RTL-Change Checklist

- [x] **`v0.3.6` 5-Axis adversarial compiler/timing/RTC/SMT/hostile fuzzing campaign:** **`3,295` adversarial cases + `132` live frozen-RTL checks (`100%` oracle fidelity)** uncovered & fixed **`20` real software/compiler/RTC bugs** (`BUG-P2A-01..10`, `BUG-P2B-RTC-01..03`, `BUG-P2B-COMP-01..02`, `BUG-P2B-SAFETY-01`, `BUG-P2B-CRASH-01..03`, `BUG-P2B-SMT-01`) -> re-verified **`0` real bugs** (`0/1,140` timing violations, `0/640` RTC false admits, `469/469` Z3 peephole UNSAT, `0/455` crashes/miscompiles; `v02/verif/results/fuzz_compiler_adversarial_v036.json`, `v02/verif/results/fuzz_rtc_smt_adversarial_v036.json`)
- [x] **100% Autonomous on-chip Byte-Engine 10BASE-T ARP + ICMP Ping responder (`v0.3.5`/`v0.3.6`):** `244` Byte-Engine words + `5` TX / `14` RX VLIW insns, **`0` host SPI transactions (`0/46,587` session cycles)**, `5` NLPs ignored, on-chip HW `CRC0` RX (`0xDEBB20E3`) + TX FCS-32 + RFC 1071 IPv4/ICMP checksums, `65.08 µs` (`3,905` clks) 64B ARP Reply + `89.25 µs` (`5,355` clks) 74B ICMP Echo Reply (`"BRAAVOS-ONCHIP-PING-OK! v035"`), wrong-IP ARP & 1-bit bad-FCS ARP dropped, **`5/5` PASS** via `/usr/bin/tshark` `4.2.2` (`v02/verif/results/eth10_onchip_responder_v035.json`)
- [x] **16-Protocol named real-world bidirectional `.bproto` showcase pack (`v0.3.5`):** **`16/16` PASS (`18/18` pytest)** on frozen `v0.3.3` RTL (**`10/16` true bidirectional TX+RX** + `6` TX [NEC IR `1×` compile + `75×` integer prescaler sim]), `0` OD violations, `0` contention (`v02/verif/real_protocol_catalog/results.json`)
- [x] **Compiler mutation testing:** `30/30 (100.0%)` killed (`python3 v02/verif/mutate_compiler.py`)
- [x] **RTC admission, timing & CFG/OE/Hi-Z compiler hardening (`v0.3.4`–`v0.3.6`):** Hard-deadline TX pre-edge supply (`360/360` exact + `0/640` `v0.3.6` adversarial false admits; `40/40` RTC tests) + exact `w × w` wheel-phase composition & `BUG-TV-01..03` (`1,196`-rep sweep + `0/1,140` `v0.3.6` timing violations) + `v0.3.5`/`v0.3.6` CFG reachable-OE dataflow & 20-bug hardening (`94/94` compiler unit, **`134/134` compiler/RTC pytest**, **`16/16` RP2350 loader @ `5 MHz`**, **`17/17` live RTL compiler cocotb**, **`82/82` total CI cocotb**)
- [x] **Forensic sign-off & routed GL 2-FF CDC artifacts (`v0.3.5`):** `signoff_audit_v034.json` (`49/49` PASS, `vpwr_all_shapes_connected: true` & `vgnd_all_shapes_connected: true` across `project-irdropreport.log` & `irdrop.rpt`) + committed **`v02/verif/results/cdc_audit_gl_v035.json`** (`16/16` pure 2-FF on actual `91,027`-instance routed GL netlist `bcb8f26e...`)
- [x] **Magic overlap localization:** **`104/104` (`100%`)** strictly inside 4 IHP SRAM macro bounding boxes (`28+28+24+24`, **`0` outside**; `v02/verif/results/gl_sdf_3corner_v034.json`)
- [x] **External decoder & full-stack peer verification:** **`12/12` PASS** via unmodified `sigrok-cli 0.7.2` + `tshark 4.2.2` (`external_decoders_v034.json`) + **`3/3` full-stack peer sessions PASS** (USB 1.1 LS 18-pkt HID enum, 10BASE-T ARP/ICMP Ping host-assisted precursor, CAN 2.0A `DLC=4/8` arb-loss/retry; `fullstack_peers_v034.json`)
- [x] **Post-layout 3-corner SDF simulation:** **`41,231/41,231` SDF timing cells** (out of `45,693` active non-fill cells; `131,288` IOPATHs) + **`703 / 89,679` top-level clock/I/O `INTERCONNECT`s** annotated (`(TIMINGCHECK ...)` setup/hold checks from 3-corner OpenSTA; Icarus simulates full cell IOPATH + top-level clock/I/O wire propagation), `0` SDF err/warn, **`6/6` PASS at 60 MHz** across `slow`/`typ`/`fast` (`0` X/Z leaks, strictly monotonic SRAM `2.318/3.799/6.361 ns`), overclock neg-ctrl (`slow@100M` `2/6` FAIL & `slow@125M` `0/6` FAIL vs `fast@100M` `6/6` PASS; `gl_sdf_3corner_v034.json`)
- [x] **Formal non-vacuity & unmasked OD safety audit:** **`10/10` (`100%`)** formal non-vacuity mutants CAUGHT (`formal_nonvacuity.json`), unmasked `formal_v02_od_safety.v` `proof1c`/`proof1e` Q.E.D. + `proof1d` exact Cycle-6 CEX witness (`3/3` compiler `PinSafetyError`), + edge-case suite (`16/16` 8-phase CSR, `16/16` slow-host, `8/8` SPI `CS_N` abort, `6/6` $S_4$ symmetry, `1,059` illegal opcodes; `v034_edge_cases.json`)
- [x] **Public-beacon (`drand`) blind protocol pack:** `drand` round `6766518`, **`5/5` unseen real-world `.bproto` protocols PASS** (`4/5` TX-only: `iso7816_t0` w/ precomputed parity, `dali_iec62386`, `lin_2_1` w/ precomputed checksum, `wiegand_26`; `1/5` bidirectional TX+RX: `unio_microchip` live slave `SAK` -> SRAM #3 via DMA1) + **`4/4` negative checks** (`v02/verif/drand_blind_pack/results.json`, `draw_receipt.json`)
- [x] **Submission write-up sync:** Unified `5c15dbb` metrics and `v0.3.6` evidence across `README.md`, `docs/EVIDENCE_LEDGER.md`, `docs/JANE_STREET_RUBRIC.md`, `docs/AI_USAGE.md`, and `docs/PHYSICAL_TIMING_AND_PMODS.md` with transparent AI-usage & caveat disclosures
