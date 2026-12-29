# BRAAVOS — Reprogrammable 60 MHz Protocol Emulator ASIC

**BRAAVOS (`tt_um_lucasew0_braavos_v02`, `G_ID = 0xC402`)** is a reprogrammable, latch-free
protocol emulator ASIC targeting Tiny Tapeout `ttihp27a` (IHP `sg13cmos5l`, 8×4 tiles, `60 MHz`)
for the [Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/).

> **Frozen Silicon Identity (`v0.3.3`–`v0.3.11`):** All RTL under `src/` and `v02/rtl/` is frozen
> at commit `5c15dbb` (`git diff 5c15dbb -- src/ v02/rtl/` is empty; all 10 `v02/rtl/*` files match
> their promoted copies in `src/` byte-for-byte). Every `v0.3.4`–`v0.3.11` addition is pure
> software, compiler, verification, independent auditing, and documentation hardening with **zero
> RTL changes**.

---

## Key Documentation (Start Here)

| Document | Purpose |
|---|---|
| [`docs/EVIDENCE_LEDGER.md`](docs/EVIDENCE_LEDGER.md) | Claim-by-claim provenance ledger (grades, SHA-256 digests, CI run IDs, commands, caveats) |
| [`docs/AI_USAGE.md`](docs/AI_USAGE.md) | Transparent AI-usage disclosure & defenses against AI-shared blind spots |
| [`docs/PHYSICAL_TIMING_AND_PMODS.md`](docs/PHYSICAL_TIMING_AND_PMODS.md) | CMOS5L pad/mux timing budgets, RP2350 clock ppm, `rst_n` behavior, Pmod BOM, sign-off forensics |
| [`docs/JANE_STREET_RUBRIC.md`](docs/JANE_STREET_RUBRIC.md) | Point-by-point mapping against the official competition criteria & FAQ |
| [`v02/docs/architecture.md`](v02/docs/architecture.md) | Complete microarchitecture, 32-bit VLIW ISA, TDM wheel, extensions & CSR map |
| [`v02/verif/ARCHIVED_DIAGNOSTIC_RESULTS.md`](v02/verif/ARCHIVED_DIAGNOSTIC_RESULTS.md) | Transparent guide to all diagnostic/boundary-sweep JSONs (incl. `37/59` chaos & `46/55` doubt) |

---

## Official Silicon Sign-Off (Frozen `v0.3.3`, Commit `5c15dbb`)

Verified on archived official Tiny Tapeout Cloud CI Runs **`52161333861`**, **`52182769925`**, and
100% green Run **`52387186455`** (`gds` + `precheck` + `gl_test` + `viewer` all green on identical
frozen `5c15dbb` RTL; LibreLane 3.1.0, IHP-Open-PDK `sg13cmos5l`, 8×4 die `1724.16 × 710.64 µm` =
`1.225 mm²`):

| Metric | Official Cloud CI Result (`5c15dbb`) |
|---|---|
| **60 MHz STA — Slow (`1.08V, 125°C`)** | **`+1.239 ns` setup (`64.82 MHz` fmax)**, `+0.727 ns` hold, `0.000 ns` TNS |
| **60 MHz STA — Typ (`1.20V, 25°C`)** | **`+6.887 ns` setup (`102.25 MHz` fmax)**, `+0.334 ns` hold, `0.000 ns` TNS |
| **60 MHz STA — Fast (`1.32V, -40°C`)** | **`+9.676 ns` setup (`152.67 MHz` fmax)**, **`+0.116 ns` hold**, `0.000 ns` TNS |
| **Area & Utilization** | **`70.65%` total** (`65.47%` stdcell), **`45,854` stdcells** (`4,210` FFs, `0` latches), **`4× 512×16` IHP SRAM (`4 KiB`)** |
| **Physical Sign-Off** | **`0` Route DRC**, **`0` KLayout SG13CMOS5L DRC**, **`0` LVS**, **`0` Antenna**, **`0` max-cap**, **`0` max-fanout** |
| **Tiny Tapeout Precheck & GL Sim** | **`10/10` TT Precheck PASS**, **`8/8` Post-Layout Routed GL Sim PASS** (`tt_um_lucasew0_braavos_v02.v`) |
| **IR Drop & Power (Typ)** | **`0.345 mV` VPWR (`0.03%`) / `0.444 mV` VGND (`0.04%`)**, **`22.44 mW`** total power |

### Explicit Sign-Off Advisories (Disclosed Up Front)

1. **Max-slew (`48` slow / `9` typ / `1` fast at `0.75 ns` constraint):** Not all flags are benign
   stdcell margin. Forensic inspection of CI Run `52182769925` (`v02/verif/results/signoff_audit_v034.json`)
   confirms **5 slow SRAM input pins** exceed the SRAM `.lib` `0.595 ns` limit (worst:
   `u_be_sram/A_DIN[10]` at `0.936 ns` slow, `0.613 ns` typ, `0.405 ns` fast) and **1 stdcell net**
   (`_40275_/A2`) reaches `1.582 ns` slow (`1.057 ns` typ). All three timing corners still close
   with `0` setup/hold/cap/fanout violations and `8/8` GL tests pass.
2. **Step-21 `12,351` PDN metric:** Reported at Step 21 (`GeneratePDN`) *before* Step 22
   (`Project.ExtendPowerStripes`) bridges SRAM corridor Metal4 stripes; Step 60 (`Project.IRDropReport`)
   confirms **100% VPWR/VGND connectivity** (`0.345 mV` / `0.444 mV` worst drop).
3. **`104` Magic illegal overlaps:** `104/104` (`100%`) are coordinate-audited strictly inside
   the 4 IHP SRAM macro bounding boxes (`28` `u_code_sram_lo` + `28` `u_code_sram_hi` + `24`
   `u_be_sram` + `24` `u_la_sram`; **`0` outside**, `v02/verif/results/gl_sdf_3corner_v034.json`)
   where `Project.ExtendPowerStripes` crosses LEF `obsm4`/`Metal4` (`0` KLayout SG13CMOS5L DRC on
   merged GDS, `0` Netgen LVS).
4. **CI `viewer` job:** Fails with HTTP 404 only when GitHub Pages is disabled on a fork; `gds`,
   `precheck`, and `gl_test` all pass cleanly.
5. **Unused legacy files in `src/`:** Three legacy v0.1 files (`src/project.v`,
   `src/braavos_bit_engine.v`, `src/braavos_store.v`) remain in `src/` but are **unused by
   `info.yaml`** (kept untouched solely to preserve frozen `5c15dbb` directory identity).

---

## Architecture Overview

BRAAVOS uses the full 8×4 area for a programmable, deterministic protocol datapath loaded at run
time over RP2350 SPI (Mode 0 on `ui[7:5]`/`uo[7]`):

- **4-Stage Barrel-Threaded 32-bit VLIW Core (`braavos_v02_barrel_core.v`):** 4 hardware threads
  sharing a **`512×32` dual-SRAM code store** (SRAM #1/#2, 128 VLIW bundles/thread) on a
  programmable **`L ≤ 8` asymmetric TDM wheel** (`[0,1,2,3]` balanced 15 MHz/thread, `[0,1,2]`
  for full-duplex 10BASE-T, `[0,0,0,0]` for 60 MHz single-thread). Single 32-bit bundles combine
  TX/RX shifting, per-cycle push-pull/open-drain OE, side-set, hardware CRC step, zero-overhead
  `FLOW_RPT` loops, and cycle delay.
- **60 MHz Pin Front-End (`braavos_v02_pin_fe.v`):** Full pin crossbar (`uio[7:0]`, `uo[5:0]`,
  `ui[4:0]`), **4× LUT4 Pin-CLCs** with saturating sustain filters, **6-rule wildcard TCAM reflex**
  (1-cycle / `16.7 ns` pin overrides & thread traps), and a 24-bit hardware timestamp unit.
- **Clock Recovery, Filtering, Crossbar/DMA, Lockstep & Debug:**
  - **2× 60 MHz Fractional PI-DPLLs (`braavos_v02_dpll.v`):** Continuous phase-nudge recovery
    verified across `[-4.0%, +4.25%]` frequency drift on 10BASE-T (400× IEEE 802.3 ±100 ppm).
  - **Ext1 (`ext1_pin_glitch_filter.v`):** Per-pin Majority-3 voter / symmetric EMI deglitcher.
  - **Ext2 (`ext2_thread_xbar_dma.v`):** 1-cycle 4×4 thread event crossbar + dual-channel burst DMA
    with ready-channel `TX+BANK+TURN` arbitration bridging thread FIFOs and SRAM #3/#4.
  - **Ext3 (`ext3_tcam_auto_fuzzer.v`) + RLE Logic Analyzer (`braavos_v02_la_fuzzer.v`):**
    Dedicated **`512×16` SRAM #4** lossless 60 MHz RLE trace buffer + TCAM-triggered glitch injector.
  - **Paired Comparator (`braavos_pair.v`, CSRs `0x150..0x154`):** On-chip dual-stream lockstep
    comparator across oppositely drifting links returning a 12-byte SPI verdict burst.
- **16-bit Byte-Engine Mid-Plane (`braavos_byte_engine.v`, `braavos_crc.v`, `braavos_fifo.v`):**
  Dedicated **`512×16` SRAM #3**, 2× programmable CRC-1..32 engines, 10× `4×16` FWFT FIFOs, and
  host mailbox.

---

## Protocols, Unseen-Protocol Space & Compiler v2

- **Demonstrated Protocols (`82/82` CI cocotb RTL tests + `5/5` third-party MIT IP on RTL & GL):**
  - *Competition baseline & stretch:* UART (`9.6k–1.5 Mbps` + auto-baud), SPI (Modes 0–3,
    controller & target), I2C (controller & target, open-drain + clock stretch), CAN 2.0A
    (`1 Mbps`, stuffing + CRC-15 + arbitration), **USB 1.1 Low-Speed (`1.5 Mbps` TX+RX, NRZI +
    bit-stuffing + CRC-5/16 + DPLL)**, and **10BASE-T Ethernet (`10 Mbps` full-duplex TX+RX,
    Manchester + dual IEEE 802.3 CRC-32 + DPLL)**.
  - **`v0.3.5`/`v0.3.6` 100% Autonomous On-Chip Byte-Engine 10BASE-T ARP + ICMP Ping Responder
    (`v02/verif/test_eth10_onchip_responder.py`, `results/eth10_onchip_responder_v035.json`):**
    Runs entirely on-chip on frozen `v0.3.3` RTL (`244` Byte-Engine words + `10` station config
    words in SRAM #3 + `5` TX / `14` RX VLIW insns) with **0 host SPI transactions across all
    `46,587` session cycles**, `5` IEEE 802.3 NLPs ignored, on-chip HW `CRC0` RX verification
    (`0xDEBB20E3`) + outgoing TX FCS-32, and on-chip RFC 1071 IPv4 + ICMP checksum recomputation —
    emitting a **`65.08 µs` (`3,905` clks) 64B ARP Reply** + **`89.25 µs` (`5,355` clks) 74B ICMP
    Echo Reply** (`"BRAAVOS-ONCHIP-PING-OK! v035"`) while cleanly dropping both wrong-IP ARPs and
    1-bit-corrupted bad-FCS ARPs (**`5/5` PASS** via `/usr/bin/tshark` `4.2.2`: `eth.fcs.status == 1`,
    `ip.checksum.status == 1`, `icmp.checksum.status == 1`).
  - **`v0.3.5` 16-Protocol Named Real-World Bidirectional `.bproto` Showcase Pack
    (`v02/verif/real_protocol_catalog/test_real_protocol_catalog.py`, `results.json`):**
    **`16/16` PASS (`18/18` pytest)** compiled, Dual-Bound/RTC admitted, and verified live on
    frozen `v0.3.3` RTL (`0` open-drain violations, `0` bus contention) — **`10/16` true
    bidirectional TX+RX** (SMBus 2.0 PEC, 1-Wire DS18B20 `480 µs` real-time, PS/2 Keyboard, JTAG
    TAP IDCODE, ARM SWD DPIDR, QSPI 4-thread Quad read, Philips I2S `1.5 MHz`, Modbus RTU CRC-16,
    MIDI `31.25k`, DHT22 `850 µs` real-time 40-bit RX) + **6 TX protocols** (MIL-STD-1553B,
    DMX512-A, WS2812B, ARINC 429, SAE J2716 SENT, and NEC IR [*honest note: compiles at `1×`
    (`div=11249`) and runs RTL sim with `75×` integer prescaler (`div=149`); `15/16` run unscaled
    real-time*]).
  - *Additional & domain benchmarks:* LIN 2.2A + DPLL, IEEE 802.3 MDIO Cl. 22, IRIG-B ternary PWM,
    wire-speed 5 Mbps 8b/10b (`K28.5` Pin-CLC lock + Byte-Engine LUT), and `15.25 Mbps` 4-thread
    simultaneous overlap.
  - *Low-latency & hardware-timestamping stress demos (`test_v02_ouch_itch_hft.py`, `test_v02_hft_real_protos.py`):*
    **Custom 4-bit parallel / pre-staged framed low-latency kill-switch (`50.0 ns` / 3-clock
    deterministic reflex) and 0-jitter hardware timestamping benchmarks** exercising binary
    ITCH/OUCH-style and L2 PTP framing over BRAAVOS's digital pins — **not full exchange TCP/UDP
    network stacks**.
- **5-Pass VLIW Protocol Compiler v2 (`.bproto` DSL, `v02/compiler/`):**
  - First-class `.bproto` syntax for `dpll`/`wait_dpll`, `glitch_filter`, `event`, `dma`,
    `pair_compare`, `auto_fuzzer`, cached branch-and-bound `L ≤ 8` TDM wheel synthesis, Dual-Bound
    `d_max` static timing verification with exact `w × w` wheel-phase composition (`BUG-TV-01..03`
    fixed; `1,196`-representative non-uniform wheel sweep rejecting all `5/5` false-admit
    `gaps=[1,5]` 270-clk wheels and matching `6/6` `gaps=[2,4]`/`[4,2]` exact `[288, 292]` RTL
    bounds), **`v0.3.5` CFG reachable-OE dataflow fix for Lane-1 / side-set staged-Hi-Z early-OE**
    (`v02/compiler/ir.py`, `scheduler.py` — deferring safe Lane-1 staging onto `enable_oe` with
    exact `ZZ -> 1Z [20 clks] -> 11` live RTL verification in
    `test_16_regression_lane1_staged_hiz_two_pins_no_early_oe` and failing closed with
    `PinSafetyError` on `MAYBE_HIZ` / Lane-3 Hi-Z), a **Whole-Chip Real-Time Calculus (RTC)
    Admission Engine** (`v02/compiler/rtc_admission.py`) with hard-deadline non-blocking TX
    pre-edge visible-supply verification (`360/360` isolated boundary cases exact: `307` admits /
    `53` rejects / `0` false admits / `0` false rejects; `40/40` RTC unit tests, `96/96` compiler
    unit tests, **`136/136` total compiler/RTC pytest**, `16/16` RP2350 loader tests @ `5 MHz`
    default SCK, **`18/18` live RTL compiler cocotb**, **`30/30` compiler mutants killed**), the
    **`v0.3.6`/`v0.3.7` 5-axis adversarial compiler/timing/RTC/SMT/hostile fuzzing campaign** (`3,415`
    adversarial cases + `132` live frozen-RTL checks, `100%` oracle fidelity) which **uncovered and
    fixed 22 real software/compiler/RTC bugs** (`BUG-P2A-01..10`, `BUG-P2B-RTC-01..03`,
    `BUG-P2B-COMP-01..02`, `BUG-P2B-SAFETY-01`, `BUG-P2B-CRASH-01..03`, `BUG-P2B-SMT-01`, plus
    `v0.3.7` `FLOW_RPT` repeat-inside-body & multi-step `at_rate` loop-padding fixes verified across
    `5,085` strict loops + `2×229` two-step `step_rate` loops + 4 fresh fuzz seeds with `0` failures).
  - **Blinded 7D Unseen-Protocol Space (14 seeds total, live RTL):** **`803/804` compiled
    (`99.88%`)**, **`802/804` (`99.75%`) live RTL PASS** — comprising **`299/300` (`99.67%`)
    interior** (5 seeds) + **`503/504` (`99.80%`) adversarial** (9 fresh seeds), **`25/25`
    concurrent pairs**, **`53/54` multi-protocol tuples** (`29/30` 2-way, `16/16` 3-way, `8/8`
    4-way), `9/10` Wave 7B boundary probes, and **`28/28` exact `±1`-cycle boundary checks**
    (`14/14` exact-limit pass + `14/14` `+1` reject). *(Honest note: `798/804` passed on the
    original PWM test harness; the `+4` passes reflect fixing PWM test-harness framing/tolerance
    checks with zero RTL changes.)*
  - **Cryptographic Public-Beacon (`drand`) Blind Unseen-Protocol Draw (`5/5` PASS):** League of
    Entropy `drand` round `6766518` (`catalog_sha256` `dbec1f01...`, verifiable via
    `curl -sS https://api.drand.sh/public/6766518`) drew 5 unseen real-world protocols from a
    pre-committed 24-protocol catalog (`iso7816_t0`, `dali_iec62386`, `unio_microchip`, `lin_2_1`,
    `wiegand_26`) — **`5/5` compiled, Dual-Bound/RTC admitted, and live RTL PASS** (`0` OD
    violations, `0` contention, `≤0.456%` edge error) + **`4/4` negative checks**
    (`v02/verif/drand_blind_pack/results.json`). *(Scope note: `4/5` drawn protocols are TX-only —
    `iso7816_t0` with precomputed parity, `dali_iec62386`, `lin_2_1` with precomputed checksum, and
    `wiegand_26` — while `1/5`, `unio_microchip`, is bidirectional TX+RX with live slave `SAK`
    captured to SRAM #3 via DMA1.)*

---

## Verification Matrix & `v0.3.4`–`v0.3.11` Independent Audits

| Verification Layer | Verified Result | Artifact / Script |
|---|---|---|
| **CI RTL & Compiler Suites** | **`83/83` cocotb RTL tests** (`18/18` live RTL compiler cocotb) + **`161/161` compiler/superopt/RTC pytest** + `16/16` RP2350 loader tests (`5 MHz` default SCK) + SW/PDN pytest + `30/30` compiler mutants + `39` SAT checks + external decoders (`12/12`), **`59`-protocol every-byte `sigrok`/`tshark` `--spoil` suite (`61/61`, `249/249` bit-flips caught)**, on-chip 10BASE-T responder (`5/5`), **zero-host HFT risk bridge w/ 12-bit idle resync (`10/10`)**, 16-protocol catalog (`18/18`), hardened autonomous I2C/crossbar demos (`4/4`), 12-state + multi-fault diagnosis (`6/6`), `drand` offline verify, CDC & sign-off audits | `.github/workflows/v02_verify.yaml` |
| **`v0.3.8`–`v0.3.11` Bounded Adversarial VLIW Superoptimizer (`--superopt` V2) & Timing Hardening** | Opt-in wheel/`T_DIV`/sample-eye/multi-gear/delay-split superoptimizer gated by Z3 QF_BV + Dual-Bound + RTC (`161/161` compiler/superopt/RTC pytest, `0` OD/contention): **120-bundle blinded randomized multi-port sweep (`seed=20261228`, 7 families, strict `2%`):** admissibility **`63.3% (76/120) → 99.2% (119/120, +43 rescued)`** (2-port `100%`, 3-port `100%`, **4-port `45.0% → 97.5%`**), **`0` regressions**; **dynamic multi-gear:** 4-gear UART FD `2/4 → 4/4` & 4-port SPI `0/4 → 4/4`; **`12/12` live frozen-RTL PASS**; **120-case fuzzer (`0` failures)**; **`v0.3.10`–`v0.3.11` edge hardening:** `0/28` asymmetric `pulse ... for` shifts, **`248/248` (`100%`) Manchester/differential RX & TX audit (`120` 5-seed random pairs + `24` fast `10 Mbps` + `104` random senders)**, uneven-wheel first-bit `two_sided_ok` (`0` leaks), CLI `--strict-rate-tol` + `[WARN:UNDERRUN]`, & **`3,415`-case 5-axis re-fuzz (`0` real bugs)** | `v02/compiler/superopt.py`, `v02/compiler/timing_verifier.py`, `v02/verif/bench_superopt_v039.py`, `v02/verif/results/superopt_v0311_manchester_audit.json` |
| **`v0.3.9`/`v0.3.11` Zero-Host HFT Pre-Trade Risk Gate & Wire-to-Wire Translator** | **`10/10` PASS (`21.4s`)** via `/usr/bin/sigrok-cli` `0.7.2` on frozen `v0.3.3` RTL with **`0` host SPI transactions**, **`0` OD/contention**: ingests live 1.5 Mbps UART binary orders + HW `CRC0` with **12-bit continuous idle-HIGH framing resync**, enforces deterministic **`50.0 ns` (3-cycle) TCAM hardware kill-switch** (`0` false positives), drops bad-CRC & fat-finger orders (`0` leaked bytes), translates approved orders onto 2.5 Mbps SPI Mode 0 with **`0.0 ns` jitter (`14.33 µs` exact)**, + **`3/3` fault-recovery proofs** (early order, truncated 13B order, 1-bit & sub-bit spikes -> `0` multi-order desync) | `v02/verif/test_hft_risk_bridge_v039.py`, `v02/verif/results/hft_risk_bridge_v039.json` |
| **`v0.3.8`/`v0.3.10` `59`-Protocol `.bproto` + Strict Every-Byte `sigrok-cli`/`tshark` `--spoil` Suite** | **`59/59` positive exact-byte decode PASS + `59/59` `--spoil` PASS + `249/249` (`100.0%`) single-bit payload-flip strictness audit caught (`61/61` pytest)** across **`56` genuinely distinct external decoders** (`55` `sigrok-cli 0.7.2` decoders + `tshark 4.2.2` 10BASE-T) compiled from `.bproto` v2 and executed live on frozen `v0.3.3` RTL via Host SPI (`55/59` = **`93.2%` 1× unscaled real-time**; `0` OD violations, `0` contention) | `v02/verif/sigrok_50_pack/catalog_50.py`, `v02/verif/sigrok_50_pack/test_sigrok_50_pack.py`, `v02/verif/sigrok_50_pack/results.json` |
| **`v0.3.8`/`v0.3.10` Model-Based Hardware Fault Diagnosis Demo** | **`12/12` (`100%`) exact fault localization incl. both `+15%` fast and `-13%` slow baud drift (`0` false diagnoses, `0` OD/contention, `6/6` pytest)** on live frozen `v0.3.3` RTL using Shannon info-gain adaptive probe selection across 6 real BRAAVOS hardware probes: **`2.42` mean adaptive probes vs `6` exhaustive (`59.7%` reduction)** + **`3/3` single-fault & `2/2` iterative 2-simultaneous-fault closed-loop Diagnose → Self-Heal → `sigrok-cli` Verify** | `v02/verif/test_fault_diagnosis_v038.py`, `v02/verif/results/fault_diagnosis_v038.json` |
| **`v0.3.7`/`v0.3.10` Hardened Autonomous Hardware Showcase Demos** | **`4/4` PASS** via `/usr/bin/sigrok-cli` `0.7.2` with **`0` host SPI transactions** & `0` OD/contention: (1) **Hung-I2C 9-SCL Auto-Recovery** (`34.8 µs`), (2) **First-Address NACK Clean TX-FIFO Flush & Retry** (`[0xA5, 0x3C]` exact, zero stale bytes), (3) **Stuck-Low `SCL` Bounded Watchdog Abort** (`98.3 µs`, `SDA` released Hi-Z, explicit `0xFA11` status + `HOST_IRQ`), & (4) **Hardware Pin-Crossbar Cable Auto-Discovery** across 3 scrambled cables (`~122 µs`, unmodified VLIW SPI binary) | `v02/verif/results/autonomous_demos_v037.json`, `v02/verif/test_autonomous_demos_v037.py` |
| **`v0.3.6`/`v0.3.7` 5-Axis Adversarial Compiler/RTC/SMT Fuzzing Campaign** | **`3,415` adversarial cases + `132` live frozen-RTL checks (`100%` oracle fidelity)**: **uncovered & fixed `22` real software/compiler/RTC bugs** (`BUG-P2A-01..10`, `BUG-P2B-RTC-01..03`, `BUG-P2B-COMP-01..02`, `BUG-P2B-SAFETY-01`, `BUG-P2B-CRASH-01..03`, `BUG-P2B-SMT-01`, plus `v0.3.7` `FLOW_RPT` inside-repeat & multi-step `at_rate` loop padding — `0/5,085` strict loops & `2×229/229` two-step loops) -> re-verified **`0` real bugs**: Axis 1 CFG/OE/Hi-Z (`580` gen, `468/468` PASS, `0` real bugs, `19` intentional reset-Hi-Z packs, `48/48` live RTL); Axis 2 non-uniform wheel/`div`/two-step timing (`1,260` gen, `784/784` PASS, `0` bound/tol/lost-edge violations, `48/48` live RTL `±0` clk); Axis 3 RTC/DMA/FIFO-4 (`0/640` sim & `0/36` live RTL false admits, `36/36` sim==RTL); Axis 4 Z3 SMT (`480` progs, **`469/469` Pass-3 peephole UNSAT**, `0` UNKNOWN); Axis 5 hostile inputs (`0/455` crashes/miscompiles) | `v02/verif/fuzz_compiler_adversarial_v036.py`, `v02/verif/fuzz_rtc_smt_adversarial_v036.py`, `v02/verif/results/fuzz_*_adversarial_v036.json` |
| **`v0.3.5`/`v0.3.6` Autonomous On-Chip 10BASE-T ARP/ICMP Responder** | **`5/5` PASS** via `/usr/bin/tshark` `4.2.2` (`eth.fcs.status == 1`, `ip.checksum.status == 1`, `icmp.checksum.status == 1`): `244` Byte-Engine words + `5` TX / `14` RX VLIW insns, **`0` host SPI transactions (`0/46,587` session cycles)**, `5` NLPs ignored, on-chip HW `CRC0` RX (`0xDEBB20E3`) + TX FCS-32 + RFC 1071 IPv4/ICMP checksums, `65.08 µs` (`3,905` clks) 64B ARP Reply + `89.25 µs` (`5,355` clks) 74B ICMP Echo Reply (`"BRAAVOS-ONCHIP-PING-OK! v035"`), wrong-IP ARP & 1-bit bad-FCS ARP dropped | `v02/verif/results/eth10_onchip_responder_v035.json`, `v02/verif/test_eth10_onchip_responder.py` |
| **`v0.3.5` 16-Protocol Named Real-World `.bproto` Showcase Pack** | **`16/16` PASS (`18/18` pytest)** on frozen `v0.3.3` RTL: **`10/16` true bidirectional TX+RX** (SMBus 2.0 PEC, 1-Wire DS18B20 `480 µs`, PS/2, JTAG IDCODE, ARM SWD DPIDR, QSPI 4-thread Quad, Philips I2S `1.5 MHz`, Modbus RTU CRC-16, MIDI `31.25k`, DHT22 `850 µs` 40-bit RX) + **6 TX** (MIL-STD-1553B, DMX512-A, WS2812B, ARINC 429, SAE J2716 SENT, NEC IR [`1×` compile + `75×` integer prescaler sim]); `0` OD violations, `0` contention | `v02/verif/real_protocol_catalog/results.json`, `v02/verif/real_protocol_catalog/test_real_protocol_catalog.py` |
| **Formal SAT & Isolation** | **`47` Yosys MiniSAT Q.E.D. + `1` intentional CEX witness**: `38` core Q.E.D. (incl. unmasked `formal_v02_od_safety.v` `proof1c`/`proof1e` Q.E.D.) + `proof1d` exact Cycle-6 CEX witness (`3/3` compiler `PinSafetyError` static guards) + `9` thread isolation Q.E.D. | `v02/verif/formal/run_formal_v02.py`, `v02/verif/formal_v02_results.json` |
| **Formal `RTL === GL` & Z3** | `13/13` `equiv_induct` (`9,405/9,405` `$equiv`); `4/4` unbounded Z3 k-induction; `1,352/1,352` Wave 14B + `469/469` `v0.3.6` Z3 QF_BV timed TV UNSAT | `v02/verif/formal/equiv_gl_results.json`, `adv_math_02`/`05`, `fuzz_rtc_smt_adversarial_v036.json` |
| **Mutation Testing** | **`86/86` (`100.0%`) RTL mutants killed**; **`30/30` (`100.0%`) compiler mutants killed** | `mutation_v02_results.json`, `mutation_compiler_results.json` |
| **3rd-Party MIT IP Interop** | **`5/5` RTL & `5/5` flattened GL PASS** (`4,309` FFs randomized, `0` internal probes) | `v02/verif/interop_gl_results.json` |
| **Differential & Wave 14 Fuzz** | `152` barrel + `125` Full-SoC + `208` GL golden + `1,026` Wave 14 adversarial RTL runs | `v02/verif/fuzz_*`, `adv_math_01..05` |
| **`v0.3.4` External Decoders** | **`12/12` PASS** (`7/7` positive + `5/5` fault controls) via unmodified **`sigrok-cli 0.7.2`** & **`tshark 4.2.2`** | `v02/verif/results/external_decoders_v034.json` |
| **`v0.3.4` Full-Stack Peer Sessions** | **`3/3` PASS** via `sigrok-cli`/`tshark`: USB 1.1 LS 18-pkt HID enumeration (`6/6` CRC-5/16 OK), 10BASE-T ARP/ICMP Ping surviving 5 NLPs (host-assisted SRAM #3 precursor; superseded by `v0.3.5` 100% autonomous on-chip Byte-Engine responder above), CAN 2.0A `DLC=4/8` arb-loss & auto-retry (`21` stuff bits) | `v02/verif/results/fullstack_peers_v034.json` |
| **`v0.3.4` `drand` Blind Protocol Pack** | `drand` round `6766518`: **`5/5` unseen real-world `.bproto` protocols PASS** (`4/5` TX-only: `iso7816_t0` w/ precomputed parity, `dali_iec62386`, `lin_2_1` w/ precomputed checksum, `wiegand_26`; `1/5` bidirectional TX+RX: `unio_microchip` live slave `SAK` -> SRAM #3 via DMA1) + **`4/4` negative checks** | `v02/verif/drand_blind_pack/results.json`, `draw_receipt.json` |
| **`v0.3.4` 3-Corner SDF GL Sim & Magic Audit** | **`41,231/41,231` SDF timing cells** (out of `45,693` active non-fill cells; `131,288` IOPATHs) + **`703 / 89,679` top-level clock/I/O `INTERCONNECT`s** annotated (`(TIMINGCHECK ...)` setup/hold checks come from 3-corner OpenSTA while Icarus simulates full cell IOPATH + top-level clock/I/O wire propagation), `0` SDF err/warn, **`6/6` PASS at 60 MHz** across `slow`/`typ`/`fast` (`0` X/Z leaks, strictly monotonic SRAM `2.318/3.799/6.361 ns`), overclock neg-ctrl (`slow@100M` `2/6` FAIL & `slow@125M` `0/6` FAIL vs `fast@100M` `6/6` PASS), & **`104/104` Magic overlaps inside 4 SRAM bboxes (`28+28+24+24`, `0` outside)** | `v02/verif/results/gl_sdf_3corner_v034.json` |
| **`v0.3.4` Edge Cases, Illegal Opcodes & Non-Vacuity** | **`16/16`** 8-phase CSR, **`16/16`** slow-host backpressure, **`8/8`** mid-byte SPI `CS_N` abort, **`6/6`** $S_4$ symmetry, **`1,059`** illegal opcodes (`0` X/OD/hang), **`10/10` formal non-vacuity mutants CAUGHT**, + `BUG-TV-01..03` fixed (`340` fuzz / `44/44` live RTL); same-cycle W1C race disclosed | `v02/verif/results/v034_edge_cases.json`, `v02/verif/results/formal_nonvacuity.json` |
| **`v0.3.4`–`v0.3.6` Compiler & RTC Hardening** | Hard-deadline TX pre-edge visible-supply check (`360/360` exact + `0/640` `v0.3.6` adversarial false admits; `40/40` RTC tests); exact `w × w` wheel-phase composition (`1,196`-rep sweep + `0/1,140` `v0.3.6` timing bound violations); CFG reachable-OE dataflow & `v0.3.6` 20-bug hardening (`94/94` compiler unit, **`134/134` compiler/RTC pytest**, `16/16` RP2350 loader @ `5 MHz`, **`17/17` live RTL compiler cocotb**, **`30/30` mutants killed**) | `v02/compiler/ir.py`, `scheduler.py`, `rtc_admission.py`, `timing_verifier.py` |
| **`v0.3.4`/`v0.3.5` Structural 2-FF CDC** | **`16/16` data pins pure 2-FF PASS** committed on **both** frozen RTL (`cdc_audit_v034.json`) **and** the actual `91,027`-instance routed GL netlist (`bcb8f26e...`, **`cdc_audit_gl_v035.json`**, `687` clk-tree nets; `rst_n` advisory, `ena` unused, `3/3` neg self-tests) | `v02/verif/results/cdc_audit_v034.json`, `v02/verif/results/cdc_audit_gl_v035.json` |
| **`v0.3.4`/`v0.3.5` Cryptographic Sign-Off** | **`49/49` strict checks PASS**, SHA-256 CI `52182769925` match, Magic & slew forensics, `vpwr_all_shapes_connected: true` & `vgnd_all_shapes_connected: true` verified across `project-irdropreport.log` & `irdrop.rpt` | `v02/verif/results/signoff_audit_v034.json` |

---

## Honest Known Limitations

1. **No physical FPGA or fabricated silicon bring-up yet:** All hardware results come from RTL sim,
   post-layout functional & 3-corner SDF GL sim, OpenSTA, formal proofs, and KLayout/Netgen sign-off.
2. **No USB 1.1 Full-Speed (12 Mbps):** The 60 MHz (`16.67 ns`) single-edge grid caps USB at
   1.5 Mbps Low-Speed and drifting Manchester links at ~15–20 Mbps (see `v02/verif/ARCHIVED_DIAGNOSTIC_RESULTS.md`).
3. **1-bundle/clock shared barrel & `16.67 ns` async sampling grid:** Four simultaneous ultra-fast
   (`20–150 ns`) protocols cannot all receive 1-cycle service; asynchronous edge sampling carries
   `±1` clock quantization unless DPLL or synchronous framing is used.
4. **Synchronous `rst_n` (`≥ 2` clocks) & minor frozen-RTL behaviors:** Same-cycle cross-channel
   W1C/status-clear race (`ext1_pin_glitch_filter`, `pin_fe`, `barrel_core`, `ext2`), CH0-over-CH1
   TX DMA priority, live IMEM write steal, and raw TCAM override CSR OD contract (statically guarded
   by the `.bproto` compiler) are documented with exact software mitigations in
   [`docs/EVIDENCE_LEDGER.md`](docs/EVIDENCE_LEDGER.md) (`C6`, `C8`, `C12`, `C13`) and
   [`docs/PHYSICAL_TIMING_AND_PMODS.md`](docs/PHYSICAL_TIMING_AND_PMODS.md).

---

## Quick Start / Reproduce Everything

```bash
# 1. Verify frozen RTL identity (must produce empty output)
git diff 5c15dbb -- src/ v02/rtl/

# 2. Run core + protocol + third-party MIT IP + compiled .bproto cocotb RTL suites (83/83)
make -C v02/test WAVES=0
make -C v02/test protocols novel dpll_ext chaos paired_dpll hft_real ouch_itch interop WAVES=0
make -C v02/compiler WAVES=0

# 3. Run Python unit, compiler (96), RTC admission (40), superoptimizer V2 (18), RP2350 loader (16 @ 5 MHz), PDN & floorplan tests
pytest -v v02/sw/ v02/compiler/test_compiler_unit.py v02/compiler/test_rtc_admission.py \
          v02/compiler/test_superopt.py v02/physical/test_pdn_v02.py v02/physical/test_parse_librelane_summary.py
python3 v02/physical/validate_floorplan.py v02/physical/config_4sram.json

# 4. Run v0.3.5–v0.3.9 autonomous 10BASE-T responder (5/5), HFT risk bridge (7/7), autonomous I2C/crossbar demos (2/2),
#    model-based fault diagnosis (5/5), 59-protocol sigrok --spoil suite (60/60), 16-protocol catalog (18/18), & 5-axis fuzzers
pytest -v v02/verif/test_eth10_onchip_responder.py
pytest -v v02/verif/test_hft_risk_bridge_v039.py
pytest -v v02/verif/test_autonomous_demos_v037.py
pytest -v v02/verif/test_fault_diagnosis_v038.py
pytest -v v02/verif/sigrok_50_pack/test_sigrok_50_pack.py
pytest -v v02/verif/real_protocol_catalog/test_real_protocol_catalog.py
pytest -v v02/verif/fuzz_compiler_adversarial_v036.py v02/verif/fuzz_rtc_smt_adversarial_v036.py

# 5. Run v0.3.4 independent audits (external decoders, full-stack peers, drand blind pack,
#    structural 2-FF CDC, cryptographic sign-off, edge cases, formal non-vacuity, 3-corner SDF GL)
python3 v02/verif/test_external_decoders.py --out v02/verif/results/external_decoders_v034.json
python3 v02/verif/test_fullstack_peers.py --out v02/verif/results/fullstack_peers_v034.json
python3 v02/verif/drand_blind_pack/draw.py --verify && python3 v02/verif/drand_blind_pack/test_drand_blind.py
python3 v02/verif/cdc_check.py --self-test --out v02/verif/results/cdc_audit_v034.json
python3 v02/verif/signoff_audit.py --metrics-csv v02/physical/results/2026-12-27_v033_ci_52161333861/metrics.csv
python3 v02/verif/test_v034_edge_cases.py --out v02/verif/results/v034_edge_cases.json
python3 v02/verif/test_formal_nonvacuity.py --out v02/verif/results/formal_nonvacuity.json
python3 v02/verif/test_gl_sdf_3corner.py --out v02/verif/results/gl_sdf_3corner_v034.json

# 6. Run formal SAT (38 Q.E.D. + 1 CEX witness), RTL===GL equiv (13/13), and mutation suites (86 RTL / 30 compiler)
python3 v02/verif/formal/run_formal_v02.py
python3 v02/verif/formal/run_equiv_gl.py
python3 v02/verif/mutate_compiler.py
python3 v02/verif/mutate_v02.py --workers 4
```

For full version history see [`CHANGELOG.md`](CHANGELOG.md). For the Tiny Tapeout datasheet summary
see [`docs/info.md`](docs/info.md); for the archived v0.1 baseline see
[`docs/architecture.md`](docs/architecture.md).
