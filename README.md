# BRAAVOS v0.3 — Reprogrammable 60 MHz Protocol Emulator ASIC

[![GDS / Precheck / GL Sim](https://github.com/Kaenyne/braavos-v0.2-lab/actions/workflows/gds.yaml/badge.svg)](https://github.com/Kaenyne/braavos-v0.2-lab/actions/workflows/gds.yaml)
[![RTL / Compiler / Formal Verify](https://github.com/Kaenyne/braavos-v0.2-lab/actions/workflows/v02_verify.yaml/badge.svg)](https://github.com/Kaenyne/braavos-v0.2-lab/actions/workflows/v02_verify.yaml)

**BRAAVOS (`tt_um_lucasew0_braavos_v02`, `G_ID = 0xC402`)** is a latch-free, runtime-reprogrammable protocol emulator ASIC targeting Tiny Tapeout `ttihp27a` (**IHP `sg13cmos5l`, 8×4 tiles, `1.225 mm²`, `60 MHz`**) for the [Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/). It combines a **4-context 32-bit VLIW barrel core**, a **16-bit Byte Engine**, **4×1 KiB IHP SRAMs**, a **60 MHz pin crossbar with TCAM/CLC/PI-DPLL**, and **dual-channel burst DMA**, all programmed over RP2350 SPI from a high-level `.bproto` DSL with static timing and Real-Time Calculus (RTC) admission.

> **Frozen Silicon Release (`5c15dbb`, `v0.3.3`–`v0.3.14`):** Every RTL file under `src/` and `v02/rtl/` is byte-identical to frozen commit `5c15dbb` (`git diff 5c15dbb -- src/ v02/rtl/` is empty). Official Tiny Tapeout Cloud CI Run [`52581332797`](https://github.com/Kaenyne/braavos-v0.2-lab/actions/workflows/gds.yaml) (alongside Runs `52387186455`, `52161333861`, and `52182769925`) passed **`gds`**, **`precheck` (`10/10`)**, **`gl_test` (`8/8`)**, and **`viewer`** on this exact RTL; all `v0.3.4`–`v0.3.14` work is pure compiler, firmware, verification, and documentation with **zero RTL changes**.

---

## 1. Architecture & Silicon at a Glance

![BRAAVOS v0.3 Real Silicon GDS Layout (IHP sg13cmos5l, 8×4 tiles, 1.225 mm²)](docs/figures/die_gds_v03_annotated.png)

![BRAAVOS v0.3 Architecture Overview](docs/figures/architecture_overview.png)

*Additional visual plates: [32-bit VLIW ISA & Asymmetric TDM Wheel](docs/figures/vliw_isa_and_tdm_wheel.png) · [Live Silicon Waveforms (10BASE-T, HFT TCAM Kill-Switch, 8b/10b SerDes, 8-FSK Acoustic)](docs/figures/live_waveforms_showcase.png) · [Verification & 3-Corner SDF Sign-Off Dashboard](docs/figures/verification_and_sdf_dashboard.png) · [Experimental `v0.4-exp` GDS Render](docs/figures/die_gds_v04_annotated.png) (all regenerated from real GDS & JSON logs via [`v02/docs/gen_figures.py`](v02/docs/gen_figures.py)).*

| Subsystem | Frozen `5c15dbb` Hardware Specification |
|---|---|
| **Silicon & Timing** | IHP `sg13cmos5l`, 8×4 tiles (`1724.16 × 710.64 µm` = `1.225 mm²`), `60 MHz` (`16.67 ns`), `45,854` stdcells (`4,210` FFs, `0` latches), `70.65%` total util (`65.47%` stdcell), `22.44 mW` typ |
| **VLIW Barrel Core** | 4 hardware threads sharing a `512×32` dual-SRAM code store (`128` words/thread) on a programmable `L ≤ 8` TDM wheel (`[0,1,2,3]` balanced, `[0,1,2]` 10BASE-T FD, `[0,0,0,0]` 60 MHz single-thread); zero-overhead `FLOW_RPT` loops |
| **Pin Front-End & Reflex** | Full pin crossbar (`uio[7:0]`, `uo[5:0]`, `ui[4:0]`), per-cycle push-pull/open-drain OE, 4× LUT4 Pin-CLCs with sustain filters, 6-rule wildcard TCAM (`16.7 ns` / 1-clk reflex), Majority-3 EMI filter, 24-bit timestamp |
| **Clock Recovery & Lockstep** | 2× 60 MHz fractional PI-DPLLs (verified `[-4.0%, +4.25%]` frequency drift on 10BASE-T, 400× IEEE ±100 ppm) + on-chip dual-stream lockstep comparator (`braavos_pair`) |
| **Byte Engine & DMA** | 16-bit protocol processor on dedicated `512×16` SRAM #3, 2× programmable CRC-1..32 engines, 10× `4×16` FWFT FIFOs, 1-cycle 4×4 event crossbar, dual-channel burst DMA bridging FIFOs and SRAMs |
| **On-Chip Debug & Trace** | Dedicated `512×16` SRAM #4 lossless 60 MHz RLE logic analyzer + TCAM-triggered Ext3 wire-glitch injector; runtime-loaded via RP2350 SPI Mode 0 |

---

## 2. 2-Minute Copyable Quickstart

Run a real non-catalog protocol flow end-to-end on the frozen `5c15dbb` RTL (`python3`, `iverilog`, and unmodified `sigrok-cli` required — completes in **~3 seconds**):

```bash
# Option A: Run the self-contained quickstart script (verifies frozen RTL + compiles + simulates + decodes)
bash v02/examples/quickstart_unfamiliar_proto.sh

# Option B: Run the two core commands directly
# 1) Compile a bidirectional ARM SWD .bproto specification to VLIW bundles with static TDM timing
python3 -m v02.compiler.cli v02/compiler/examples/arm_swd.bproto --report

# 2) Compile -> load over Host SPI into live frozen RTL -> decode with unmodified sigrok-cli + --spoil controls
python3 v02/verif/sigrok_50_pack/test_sigrok_50_pack.py \
    --only arm_swd_dpidr dmx512a_lighting --spoil --workers 2 --out /tmp/braavos_quickstart.json
```

**Actual verbatim output** (executed live on frozen `5c15dbb` RTL with Icarus Verilog `12.0` and `sigrok-cli 0.7.2`):

```text
==> [1/3] Verify frozen silicon RTL identity (commit 5c15dbb)
OK: src/ and v02/rtl/ are byte-identical to frozen silicon commit 5c15dbb.

==> [2/3] Compile bidirectional ARM SWD .bproto specification
BRAAVOS v0.2 Protocol Compile Report: ARM_SWD
========================================================================
System Clock : 60.000 MHz (16.667 ns/cycle)
TDM Wheel    : [0, 1, 2, 3] (len=4, mask=0b0001)
Wheel Solver : wheel=[0, 1, 2, 3] selected (infeasible=0, total_timing_err=0.00 ns, divs={0: 0}, d_min={0: 4}, d_max={0: 4})
Code Size    : 37 micro-ops -> 21 VLIW words (packing ratio 1.76x, 21/512 total SRAM)
...

==> [3/3] Compile -> Live Frozen-RTL Sim -> Unmodified sigrok-cli + --spoil
    Protocols: arm_swd_dpidr (bidirectional 2.5 MHz SWD) & dmx512a_lighting (250 kbaud DMX512-A)
================================================================================================================
BRAAVOS 59-PROTOCOL STRICT EVERY-BYTE .bproto + UNMODIFIED EXTERNAL DECODER SUITE (2 protocols)
================================================================================================================
  1. [PASS] dmx512a_lighting       | dmx512           | 1x  | 18w | aud=6/6  |  2.58s | DMX512 slots=['0x0', '0xff', '
  2. [PASS] arm_swd_dpidr          | swd              | 1x  |  7w | aud=5/5  |  1.21s | swd-1: IDCODE | swd-1: OK | sw
----------------------------------------------------------------------------------------------------------------
TOTAL: 2/2 POS | 2/2 SPOIL | AUDIT: 11/11 (100.0%) | Decoders: 2 | 1x RT: 2/2 | OD=0(0) Cont=0(0) | Time: 2.64s
================================================================================================================

Decoded External Traces & Negative Controls:
  * dmx512a_lighting (ANSI E1.11 DMX512-A Stage Lighting (250 kbaud), 1x_rt=True, 18 VLIW words, 27675 clks)
      sigrok-cli (dmx512): DMX512 slots=['0x0', '0xff', '0x80', '0x40', '0x1', '0xaa']
      --spoil control : PASS (corrupt DMX512 BREAK pulse (col=0, samples=368..656))
      bit-flip audit  : 6/6 single-bit payload flips caught
  * arm_swd_dpidr (ARM Serial Wire Debug SWD (DPIDR 0x2BA01477), 1x_rt=True, 7 VLIW words, 1710 clks)
      sigrok-cli (swd): swd-1: IDCODE | swd-1: OK | swd-1: 0x2ba01477
      --spoil control : PASS (flip SWD DPIDR data bit)
      bit-flip audit  : 5/5 single-bit payload flips caught
```

---

## 3. Headline Results & Direct Evidence Map

Every metric below is reproduced directly on the frozen `5c15dbb` RTL and backed by committed JSON artifacts and runnable scripts:

| Area | Verified Result | Direct Script & Artifact |
|---|---|---|
| **59-Protocol External Decoder Suite** | **`59/59` `.bproto` PASS + `59/59` `--spoil` PASS + `249/249` (`100%`) single-bit payload flips caught** across **`56` unmodified external decoders** (`55` `sigrok-cli 0.7.2` + `tshark 4.2.2`; `55/59` unscaled 1× real-time; `0` OD/contention) | [`test_sigrok_50_pack.py`](v02/verif/sigrok_50_pack/test_sigrok_50_pack.py) · [`results.json`](v02/verif/sigrok_50_pack/results.json) |
| **Bidirectional & Blind Protocols** | **`16/16` real-world catalog PASS** (`10/16` bidirectional TX+RX: SMBus PEC, 1-Wire DS18B20, PS/2, JTAG, SWD, QSPI 4-thread, I2S, Modbus, MIDI, DHT22); **`5/5` `drand` round `6766518` blind draw PASS** (`+4/4` neg checks; `1/5` bidir `unio_microchip`, `4/5` TX); **`802/804` (`99.75%`) blinded 7D space** | [`test_real_protocol_catalog.py`](v02/verif/real_protocol_catalog/test_real_protocol_catalog.py) · [`test_drand_blind.py`](v02/verif/drand_blind_pack/test_drand_blind.py) |
| **Autonomous 10BASE-T ARP + ICMP** | **`5/5` `tshark 4.2.2` PASS**, **`0/46,587` host SPI cycles**: `244`-word on-chip Byte-Engine stack verifies HW `CRC0` RX FCS, computes RFC 1071 IPv4/ICMP checksums + TX FCS-32, emits **`65.08 µs` ARP Reply** & **`89.25 µs` ICMP Reply**, drops bad-FCS & wrong-IP ARPs | [`test_eth10_onchip_responder.py`](v02/verif/test_eth10_onchip_responder.py) · [`eth10_onchip_responder_v035.json`](v02/verif/results/eth10_onchip_responder_v035.json) |
| **Autonomous Hardware Recovery** | **`4/4` `sigrok-cli` PASS (`0` host SPI)**: Hung-I2C 9-SCL UM10204 auto-recovery (`34.8 µs`), NACK TX-FIFO flush & clean retry, `98.3 µs` stuck-low `SCL` watchdog abort (`0xFA11` + `HOST_IRQ`), and Hardware Pin-Crossbar scrambled-cable auto-discovery (`~122 µs`) | [`test_autonomous_demos_v037.py`](v02/verif/test_autonomous_demos_v037.py) · [`autonomous_demos_v037.json`](v02/verif/results/autonomous_demos_v037.json) |
| **Model-Based Fault Diagnosis** | **`12/12` (`100%`) fault states localized** (incl. `+15%`/`-13%` baud drift) in **`2.42` mean adaptive probes** vs `6` exhaustive (`59.7%` reduction) + **`3/3` single-fault & `2/2` iterative 2-fault closed-loop self-heal** verified via `sigrok-cli` | [`test_fault_diagnosis_v038.py`](v02/verif/test_fault_diagnosis_v038.py) · [`fault_diagnosis_v038.json`](v02/verif/results/fault_diagnosis_v038.json) |
| **Zero-Host HFT Risk Gate & Bridge** | **`10/10` `sigrok-cli` PASS (`0/45,301` host SPI)**: `1.5 Mbps` UART binary orders with **12-bit idle-HIGH framing resync** & HW `CRC0`, deterministic **`50.0 ns` (3-clk) TCAM kill-switch**, `0.0 ns`-jitter `2.5 Mbps` SPI Mode 0 output, `3/3` fault-recovery proofs *(framed digital-pin demo, not exchange TCP/IP)* | [`test_hft_risk_bridge_v039.py`](v02/verif/test_hft_risk_bridge_v039.py) · [`hft_risk_bridge_v039.json`](v02/verif/results/hft_risk_bridge_v039.json) |
| **Creative Zero-RTL Showcase Demos (`v0.3.14`)** | **`4/4` PASS (`16/16` live scenarios on frozen `5c15dbb`, `0` host SPI)**: (1) **Signed Device-Supplied Driver Boot** (48B driver + HW `CRC0` verify -> Thread 1 IMEM load -> `0xA53C`/`0x5AC3` challenge-response; **`6/6` tampered drivers caught with exact `0`-clk constant-time refusal `1,228` clks**, `0` tampered loads), (2) **2-LED Optical Boot** (`Ext1 Maj-3` filters 7 spikes, live `CRC_RX` tap, **`±2%` drift / `±8%` jitter** -> `0xA55A` ACK, rejects glitched/missed flash), (3) **Single-Pin `8-FSK` Acoustic Telemetry** (`uio[0]` only, Goertzel FFT decodes **`"BRAAVOS-OK"`** clean [`21.74 dB`] & through `0.6 s` 64-tap room echo [`3.07 dB`], catches corrupted tone), (4) **8b/10b Running-Disparity SerDes TX+RX** (40-word SRAM #3 LUT, `DPLL0` `87` edges + K28.5 alignment at offset `13`, `max_run=5`, catches both invalid-10b code & pure RD violation) | [`test_creative_demos_v0314.py`](v02/verif/test_creative_demos_v0314.py) · [`creative_demos_v0314.json`](v02/verif/results/creative_demos_v0314.json) |
| **VLIW Superoptimizer, UART & Startup Align** | Blinded 120-bundle sweep (`seed=20261228`, strict `2%`): **`63.3% → 99.2%` (`119/120`, `4-port: 45% → 97.5%`)**; **`248/248` Manchester audit**; **`49/49` native 8N1 UART duplex** (`--uart-abs-edge`, `<=1` clk auto / `<=2` clks `0123`, incl. 4B bursts); **`317/320` (`77/80` @45% jitter)** unseen 4-way UART RX on `20–60 clk/bit` generator groups (`295–307/320` on wider `12–60 clk/bit` + sub-clock phase sets) via 2× HW DPLL (`--uart-4rx-dpll`); generalized **`--abs-edge` Bresenham unroller**: **`297/320` (`92.8%`, `59/80` 4/4 groups, `0` early replies, `8/8` families 100% TX-FIFO message-independent)** on 80 slow (`≥150 ns`) & **`40/160`** on 40 fast (`20–150 ns`) mixed groups; **`--adv-superopt` instruction-structure & `L=4..8` catalog (`1,544` wheel entries) + 2×-DPLL synthesizer**: `12.0`-clk 2 Mbaud UART boundary (Z3 UNSAT), **`24/24` (`96/96`)** 4-port 45%-jitter UART, **`80/80`** SPI Modes 0–3 Target RX at `5` clks/half-period, **`49/160`** fast mixed; **`488/500`** (`7/7` historical, `173/173` RTL phases) startup alignment | [`superopt.py`](v02/compiler/superopt.py) · [`abs_edge_opt.py`](v02/compiler/abs_edge_opt.py) · [`adv_superopt.py`](v02/compiler/adv_superopt.py) · [`uart_8n1_opt.py`](v02/compiler/uart_8n1_opt.py) · [`startup_align.py`](v02/compiler/startup_align.py) · [`adv_superopt_v0313.json`](v02/verif/results/adv_superopt_v0313.json) |
| **Invented Unseen Protocols & Isolation** | **`12/12` genuinely invented non-standard protocols** compiled & passed against separately written wire peers with injected jitter + **`12/12` malformed/corrupted controls caught** (`0` contention/OD); **`16/16` solo + `40/40` 4-way concurrent groups (`160/160` lanes)** isolation proof (`0` host SPI, `0` cross-lane corruption, `0`-clk pure-VLIW/DMA delta) | [`test_invented_protocols_peers_v0312.py`](v02/verif/test_invented_protocols_peers_v0312.py) · [`test_solo_vs_4way_isolation_v0312.py`](v02/verif/test_solo_vs_4way_isolation_v0312.py) · [`invented_protocols_peers_v0312.json`](v02/verif/results/invented_protocols_peers_v0312.json) · [`solo_vs_4way_isolation_v0312.json`](v02/verif/results/solo_vs_4way_isolation_v0312.json) |
| **Domain Predictor, Fault Recovery & Promises** | **Zero-shared-code independent domain predictor**: **`12,160/12,160` exact matches** across `13,040` declared points (`880` logged exclusions, `0` mismatches) + **`56/56` live RTL boundary cases**; **`72/72` Clean → Faulted → Clean recovery** across 5 families (`0` sticky state); **`50/50` ISA/HW corner promises** (`div=511/512`, DPLL `±512`, FIFO full+pop, W1C, OD clamp) | [`test_domain_predictor_v0312.py`](v02/verif/test_domain_predictor_v0312.py) · [`test_fault_followup_and_promises_v0312.py`](v02/verif/test_fault_followup_and_promises_v0312.py) · [`domain_predictor_v0312.json`](v02/verif/results/domain_predictor_v0312.json) · [`fault_followup_promises_v0312.json`](v02/verif/results/fault_followup_promises_v0312.json) |
| **Formal, RTC, Fuzz & Mutation** | `47` Yosys MiniSAT Q.E.D. (`+1` intentional CEX witness); `13/13` `RTL === GL` `equiv_induct` (`9,405` `$equiv`); `1,352` + `469` Z3 QF_BV timed TV UNSAT; RTC admission `360/360` exact (`111/111` live RTL sound); **`3,415`-case 5-axis + `3,070`-case 6-axis clean-room hostile fuzzers (`120/120` live RTL `0`-clk match, `0` failures)**; **`30/30` compiler + `86/86` RTL mutants killed (`100%`)**; `83/83` cocotb RTL + `5/5` 3rd-party MIT IP (RTL & GL) | [`run_formal_v02.py`](v02/verif/formal/run_formal_v02.py) · [`fuzz_compiler_hostile_cleanroom_v0313.py`](v02/verif/fuzz_compiler_hostile_cleanroom_v0313.py) · [`hostile_compiler_fuzz_v0313.json`](v02/verif/results/hostile_compiler_fuzz_v0313.json) · [`mutate_compiler.py`](v02/verif/mutate_compiler.py) · [`mutate_v02.py`](v02/verif/mutate_v02.py) |
| **Physical Sign-Off & 3-Corner SDF (`5c15dbb`)** | **60 MHz 3-corner STA**: slow **`+1.239 ns`** (`64.82 MHz`), typ **`+6.887 ns`**, fast hold **`+0.116 ns`**, `0.000 ns` TNS; **`0` DRC / `0` LVS / `0` Antenna / `0` max-cap**; `0.345 mV` VPWR / `0.444 mV` VGND IR drop; **`10/10` TT Precheck**, **`8/8` CI GL**, **`16/16` routed GL 2-FF CDC**; **`14/14` (`10` families + `4` planted neg) × 3-corner SDF GL (`42/42` PASS**, `41,231` cells, `0` X/Z, strictly monotonic `slow > typ > fast`) | [`signoff_audit.py`](v02/verif/signoff_audit.py) · [`test_gl_sdf_family_matrix_v0312.py`](v02/verif/test_gl_sdf_family_matrix_v0312.py) · [`gl_sdf_family_matrix_v0312.json`](v02/verif/results/gl_sdf_family_matrix_v0312.json) |

![Live Frozen-Silicon Waveforms (10BASE-T, HFT Kill-Switch, 8b/10b SerDes, 8-FSK Acoustic)](docs/figures/live_waveforms_showcase.png)

![Verification & 3-Corner SDF Sign-Off Dashboard](docs/figures/verification_and_sdf_dashboard.png)

---

## 4. Explicit Limitations & Engineering Contracts

We disclose BRAAVOS's architectural, compiler, and physical boundaries upfront rather than burying them in appendices:

1. **Shared 4-Context VLIW Barrel (`60 M bundles/s` shared vs. independent bit engines):**
   - All 4 threads share one 60 MHz issue pipeline via an `L ≤ 8` TDM wheel. Under extreme 4-way simultaneous high-jitter traffic (`45%` jitter, where pure uniform `[0,1,2,3]` drops to `26–32/80` before `--uart-4rx-dpll` recovers `73–77/80` on `20–60 clk/bit` sets and `295–307/320` lanes on wider `12–60 clk/bit` + sub-clock phase sets) or four concurrent ultra-fast (`20–150 ns`) mixed-rate streams (`25–27/160` default rising to `40/160` with `--abs-edge` / `49/160` with `--adv-superopt`, and `297/320` on `≥150 ns` slow mixed suites), slots contend. Fail-closed static timing refusal applies specifically to `at_rate`-checked regions (`11/11` sound on `at_rate` admissions) and RTC-checked FIFO/DMA flows, whereas bare unchecked `wait`/`delay` loops are not rate-checked by the static verifier.
   - Single-edge `60 MHz` (`16.67 ns`) sampling caps USB at `1.5 Mbps` Low-Speed (no `12 Mbps` Full-Speed) and drifting Manchester links at `~15–20 Mbps` (empirical cliff sweeps are preserved verbatim in [`v02/verif/ARCHIVED_DIAGNOSTIC_RESULTS.md`](v02/verif/ARCHIVED_DIAGNOSTIC_RESULTS.md)).
2. **Compiler Rate Tolerance (`±2%` default) vs. Strict Per-Edge External Oracles:**
   - The compiler's general `±2%` rate tolerance guarantees frame-level receiver correctness rather than zero cycle displacement on every individual edge (e.g., general `--superopt` UART duplex passes `39/49` RX-correct vs `37/49` strict zero-displacement TX edges; opt-in `--uart-abs-edge` reaches `49/49` `<=1` clk auto / `<=2` clks `0123` under an explicit 8N1 wire contract). Use `--strict-rate-tol`, `--superopt`, `--abs-edge`, and `--uart-abs-edge` when tighter edge budgets are required.
3. **Physical Slew Advisories on Frozen `v0.3` (`5c15dbb`):**
   - CI Run `52182769925` reports **`48` slow / `9` typ / `1` fast** transition flags against the `0.75 ns` constraint — including **`5` slow SRAM input pins** exceeding the SRAM `.lib` `0.595 ns` limit (worst: `u_be_sram/A_DIN[10]` at `0.936 ns` slow, `0.613 ns` typ, `0.405 ns` fast) and `1` stdcell net (`_40275_/A2` at `1.582 ns` slow). All three corners still close with `0` setup/hold/max-cap/max-fanout/DRC/LVS/antenna violations and pass both `8/8` CI GL sim and `6/6` 3-corner SDF GL sim (`signoff_audit_v034.json`).
   - *Separate experimental track:* An experimental single-edge branch (`v0.4-exp`, kept strictly separate from the frozen `main` release) reduces slow-corner slew while exploring transactional DMA and pipelined Byte Engine fetch-ahead.
   - *Other frozen sign-off disclosures:* `104/104` Magic illegal-overlap markers are coordinate-audited strictly inside the 4 IHP SRAM macro bboxes (`0` outside, `0` KLayout SG13CMOS5L DRC on merged GDS, `0` Netgen LVS); Step-21's PDN warning occurs prior to Step-22's `Project.ExtendPowerStripes` SRAM bridge (Step-60 IR-drop confirms 100% VPWR/VGND connectivity).
4. **Digital/SDF Simulation Scope & Minor RTL Contracts:**
   - No physical silicon or board-level pull-up/analog probe measurement exists yet; all hardware evidence is from RTL sim, post-layout GL & 3-corner SDF GL sim, OpenSTA, formal proofs, and KLayout/Netgen sign-off.
   - Synchronous `rst_n` (`≥ 2` clocks) and minor frozen-RTL behaviors (same-cycle cross-channel W1C race, CH0-over-CH1 DMA priority, live IMEM write steal, and raw TCAM override CSR OD contract statically guarded by the compiler) have documented software mitigations in [`docs/EVIDENCE_LEDGER.md`](docs/EVIDENCE_LEDGER.md) (`C6`, `C8`, `C12`, `C13`) and [`docs/PHYSICAL_TIMING_AND_PMODS.md`](docs/PHYSICAL_TIMING_AND_PMODS.md). Three unused legacy v0.1 files in `src/` (`project.v`, `braavos_bit_engine.v`, `braavos_store.v`, excluded by `info.yaml`) remain untouched to preserve `5c15dbb` directory identity.

---

## 5. Repository Map & Deep-Dive Documentation

| Path | Contents & Purpose |
|---|---|
| [`v02/rtl/`](v02/rtl/) & [`src/`](src/) | Frozen `5c15dbb` Verilog RTL (10 promoted modules, byte-identical between `v02/rtl/` and `src/`) |
| [`v02/compiler/`](v02/compiler/) | 5-pass `.bproto` v2 compiler, Dual-Bound timing verifier, RTC admission engine, `--superopt` V2, `--abs-edge`, & `--adv-superopt` |
| [`v02/examples/`](v02/examples/) | Copyable [`quickstart_unfamiliar_proto.sh`](v02/examples/quickstart_unfamiliar_proto.sh) plus Python protocol & novel protocol builders |
| [`v02/verif/`](v02/verif/) | 59-protocol `sigrok-cli`/`tshark` pack, creative zero-RTL demos, autonomous demos, fault diagnosis, HFT risk bridge, formal SAT/GL equiv, fuzzers, mutants, and raw JSON logs |
| [`docs/figures/`](docs/figures/) | Publication-grade annotated GDS renders, vector architecture & ISA/TDM diagrams, live silicon waveforms, and verification dashboard (reproducible via [`v02/docs/gen_figures.py`](v02/docs/gen_figures.py)) |
| [`docs/EVIDENCE_LEDGER.md`](docs/EVIDENCE_LEDGER.md) | Claim-by-claim provenance ledger (SHA-256 digests, CI run IDs, exact commands, and caveats) |
| [`docs/PHYSICAL_TIMING_AND_PMODS.md`](docs/PHYSICAL_TIMING_AND_PMODS.md) | CMOS5L pad/mux timing budgets, RP2350 clock ppm, `rst_n` behavior, Pmod BOM, and sign-off forensics |
| [`docs/JANE_STREET_RUBRIC.md`](docs/JANE_STREET_RUBRIC.md) · [`docs/AI_USAGE.md`](docs/AI_USAGE.md) | Competition rubric mapping & transparent AI-usage disclosure |
| [`v02/docs/architecture.md`](v02/docs/architecture.md) · [`v02/verif/ARCHIVED_DIAGNOSTIC_RESULTS.md`](v02/verif/ARCHIVED_DIAGNOSTIC_RESULTS.md) | Complete VLIW ISA, TDM wheel & CSR reference; transparent guide to boundary/cliff sweeps (`37/59`, `46/55`, etc.) |

### Full Reproduction Commands

```bash
# 1. Verify frozen silicon RTL identity (empty diff required)
git diff 5c15dbb -- src/ v02/rtl/

# 2. Core + protocol + third-party MIT IP + compiled .bproto cocotb RTL suites (83/83)
make -C v02/test WAVES=0
make -C v02/test protocols novel dpll_ext chaos paired_dpll hft_real ouch_itch interop WAVES=0
make -C v02/compiler WAVES=0

# 3. Compiler, RTC admission, superoptimizer V2, RP2350 loader & physical checks (161+ pytest)
pytest -v v02/sw/ v02/compiler/test_compiler_unit.py v02/compiler/test_rtc_admission.py \
          v02/compiler/test_superopt.py v02/physical/test_pdn_v02.py v02/physical/test_parse_librelane_summary.py

# 4. External decoders (59-proto --spoil), creative demos, autonomous demos, fault diagnosis, HFT bridge & fuzzers
pytest -v v02/verif/sigrok_50_pack/test_sigrok_50_pack.py \
          v02/verif/test_creative_demos_v0314.py \
          v02/verif/test_eth10_onchip_responder.py \
          v02/verif/test_hft_risk_bridge_v039.py \
          v02/verif/test_autonomous_demos_v037.py \
          v02/verif/test_fault_diagnosis_v038.py \
          v02/verif/real_protocol_catalog/test_real_protocol_catalog.py \
          v02/verif/fuzz_compiler_adversarial_v036.py v02/verif/fuzz_rtc_smt_adversarial_v036.py

# 5. Formal SAT, RTL===GL equiv, mutation suites (30 compiler / 86 RTL), CDC, sign-off & 3-corner SDF GL
python3 v02/verif/formal/run_formal_v02.py && python3 v02/verif/formal/run_equiv_gl.py
python3 v02/verif/mutate_compiler.py && python3 v02/verif/mutate_v02.py --workers 4
python3 v02/verif/cdc_check.py --self-test && python3 v02/verif/test_gl_sdf_3corner.py
python3 v02/verif/signoff_audit.py --metrics-csv v02/physical/results/2026-12-27_v033_ci_52161333861/metrics.csv
```

See [`CHANGELOG.md`](CHANGELOG.md) for full release history and [`docs/info.md`](docs/info.md) for the Tiny Tapeout datasheet summary.
