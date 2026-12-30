# BRAAVOS v0.4 — Reprogrammable 60 MHz Protocol Emulator ASIC

[![GDS / Precheck / GL Sim](https://github.com/Kaenyne/braavos-v0.2-lab/actions/workflows/gds.yaml/badge.svg)](https://github.com/Kaenyne/braavos-v0.2-lab/actions/workflows/gds.yaml)
[![RTL / Compiler / Formal Verify](https://github.com/Kaenyne/braavos-v0.2-lab/actions/workflows/v02_verify.yaml/badge.svg)](https://github.com/Kaenyne/braavos-v0.2-lab/actions/workflows/v02_verify.yaml)

**BRAAVOS v0.4 (`tt_um_lucasew0_braavos_v02`, `G_ID = 0xC402`)** is a 100% single-edge, latch-free, runtime-reprogrammable protocol emulator ASIC targeting Tiny Tapeout `ttihp27a` (**IHP `sg13cmos5l`, 8×4 tiles, `1.225 mm²`, `60 MHz`**) for the [Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/). It combines a **4-context 32-bit VLIW barrel core**, a **pipelined 16-bit Byte Engine (2× ALU speed with DMA-aware prefetch throttle)**, **4×1 KiB IHP SRAMs**, a **60 MHz pin crossbar with TCAM/CLC/PI-DPLL**, and **dual-channel fair-RR transactional burst DMA (`TXN_HOLD/KEEP/UNDO/RESUME`)**, all programmed over RP2350 SPI from a high-level `.bproto` DSL with static timing and Real-Time Calculus (RTC) admission.

> **Frozen Silicon Release (`bfd2169`, `v0.4.0`):** Every RTL file under `src/` and `v02/rtl/`, `src/config.json`, and `info.yaml` is byte-identical to frozen commit `bfd2169` (`git diff bfd2169 -- src/ v02/rtl/ src/config.json info.yaml` is empty). Official Tiny Tapeout Cloud CI Run [`52624177553`](https://github.com/Kaenyne/braavos-v0.2-lab/actions/workflows/gds.yaml) passed **`gds`**, **`precheck` (`10/10`)**, **`gl_test` (`8/8`)**, and **`viewer`** at **`+1.615 ns` slow setup (`66.44 MHz` Fmax)**, **`0` DRC / `0` LVS / `0` Antenna / `0` latches**, plus **`42/42` 3-corner SDF GL** and **`16/16` routed GL 2-FF CDC** (`v02/verif/results/v04_bfd2169_sdf_signoff.json`). The prior frozen `v0.3` baseline (`5c15dbb`) is preserved unchanged on branch `v0.3-frozen` / tag `v0.3.14`.

---

## 1. Architecture & Silicon at a Glance

![BRAAVOS v0.4 Real Silicon GDS Layout (IHP sg13cmos5l, 8×4 tiles, 1.225 mm², 66.44 MHz slow Fmax)](docs/figures/die_gds_v04_annotated.png)

![BRAAVOS Architecture Overview](docs/figures/architecture_overview.png)

*Additional visual plates: [32-bit VLIW ISA & Asymmetric TDM Wheel](docs/figures/vliw_isa_and_tdm_wheel.png) · [Live Silicon Waveforms (10BASE-T, HFT TCAM Kill-Switch, 8b/10b SerDes, 8-FSK Acoustic)](docs/figures/live_waveforms_showcase.png) · [Verification & 3-Corner SDF Sign-Off Dashboard](docs/figures/verification_and_sdf_dashboard.png) · [Archived `v0.3` GDS Render](docs/figures/die_gds_v03_annotated.png) (all regenerated from real GDS & JSON logs via [`v02/docs/gen_figures.py`](v02/docs/gen_figures.py)).*

| Subsystem | Frozen `v0.4` (`bfd2169`) Hardware Specification |
|---|---|
| **Silicon & Timing** | IHP `sg13cmos5l`, 8×4 tiles (`1724.16 × 710.64 µm` = `1.225 mm²`), `60 MHz` (`16.67 ns`), **`+1.615 ns` slow slack (`66.44 MHz` Fmax)**, `48,186` stdcells (`4,283` FFs, `0` latches, `0` `negedge clk`), `72.81%` total util (`68.01%` stdcell), `22.75 mW` typ |
| **VLIW Barrel Core** | 4 hardware threads sharing a `512×32` dual-SRAM code store (`128` words/thread) on a programmable `L ≤ 8` TDM wheel (`[0,1,2,3]` balanced, `[0,1,2]` 10BASE-T FD, `[0,0,0,0]` 60 MHz single-thread); zero-overhead `FLOW_RPT` loops |
| **Pin Front-End & Reflex** | Full pin crossbar (`uio[7:0]`, `uo[5:0]`, `ui[4:0]`), per-cycle push-pull/open-drain OE, 4× LUT4 Pin-CLCs with sustain filters, 6-rule wildcard TCAM (`16.7 ns` / 1-clk reflex), Majority-3 EMI filter, race-free W1C sticky status (`C12`), 24-bit timestamp |
| **Clock Recovery & Lockstep** | 2× 60 MHz fractional PI-DPLLs (verified `[-4.0%, +4.25%]` frequency drift on 10BASE-T, 400× IEEE ±100 ppm) + on-chip dual-stream lockstep comparator (`braavos_pair`) |
| **Byte Engine & Transactional DMA** | Pipelined 16-bit protocol processor on `512×16` SRAM #3 (**2-cycle ALU via speculative prefetch + DMA-aware holdoff throttle**, `30–40%` faster end-to-end), 2× HW CRC-1..32, 10× `4×16` FWFT FIFOs with 1-cycle synchronous `flush_i`, 1-cycle 4×4 event crossbar, **dual-channel fair-RR transactional burst DMA (`TXN_HOLD/KEEP/UNDO/RESUME`, 1-FF/ch `addr_sat`)** |
| **On-Chip Debug & Trace** | Dedicated `512×16` SRAM #4 lossless 60 MHz RLE logic analyzer + TCAM-triggered Ext3 wire-glitch injector; runtime-loaded via RP2350 SPI Mode 0 |

---

## 2. 2-Minute Copyable Quickstart

Run a real non-catalog protocol flow end-to-end on the frozen `bfd2169` RTL (`python3`, `iverilog`, and unmodified `sigrok-cli` required — completes in **~3 seconds**):

```bash
# Option A: Run the self-contained quickstart script (verifies frozen bfd2169 RTL + compiles w/ v0.4 RTC + simulates + decodes)
bash v02/examples/quickstart_unfamiliar_proto.sh

# Option B: Run the two core commands directly
# 1) Compile a bidirectional ARM SWD .bproto specification with v0.4 Real-Time Calculus admission
python3 -m v02.compiler.cli v02/compiler/examples/arm_swd.bproto --hw-rev v0.4 --rtc --report

# 2) Compile -> load over Host SPI into live frozen RTL -> decode with unmodified sigrok-cli + --spoil controls
python3 v02/verif/sigrok_50_pack/test_sigrok_50_pack.py \
    --only arm_swd_dpidr dmx512a_lighting --spoil --workers 2 --out /tmp/braavos_quickstart.json
```

**Actual verbatim output** (executed live on frozen `bfd2169` RTL with Icarus Verilog `12.0` and `sigrok-cli 0.7.2`):

```text
==> [1/3] Verify frozen v0.4 silicon RTL identity (commit bfd2169)
OK: src/, v02/rtl/, src/config.json, and info.yaml are byte-identical to frozen v0.4 commit bfd2169.

==> [2/3] Compile bidirectional ARM SWD .bproto specification (--hw-rev v0.4 --rtc)
BRAAVOS v0.2 Protocol Compile Report: ARM_SWD
========================================================================
System Clock : 60.000 MHz (16.667 ns/cycle)
Hardware Rev : v0.4
TDM Wheel    : [0, 1, 2, 3] (len=4, mask=0b0001)
Wheel Solver : wheel=[0, 1, 2, 3] selected (infeasible=0, total_timing_err=0.00 ns, divs={0: 0}, d_min={0: 4}, d_max={0: 4})
Code Size    : 37 micro-ops -> 21 VLIW words (packing ratio 1.76x, 21/512 total SRAM)
...
BRAAVOS v0.4 Real-Time Calculus Admission Report: ARM_SWD [ADMITTED]
==============================================================================
Hardware Rev : v0.4
Clock: 60.000 MHz | Horizon: 2048 clks | FIFO Safe Limit: B_max <= 3 (braavos_fifo.v full&&pop drop at 4)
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

Every metric below is reproduced directly on the frozen `v0.4` (`bfd2169`) RTL and backed by committed JSON artifacts and runnable scripts:

| Area | Verified Result (`v0.4` `bfd2169`) | Direct Script & Artifact |
|---|---|---|
| **59-Protocol External Decoder Suite** | **`59/59` `.bproto` PASS + `59/59` `--spoil` PASS + `249/249` (`100%`) single-bit payload flips caught** across **`56` unmodified external decoders** (`55` `sigrok-cli 0.7.2` + `tshark 4.2.2`; `55/59` unscaled 1× real-time; `0` OD/contention) | [`test_sigrok_50_pack.py`](v02/verif/sigrok_50_pack/test_sigrok_50_pack.py) · [`v04_bfd2169_suite_parity.json`](v02/verif/results/v04_bfd2169_suite_parity.json) |
| **Bidirectional & Blind Protocols** | **`16/16` real-world catalog PASS** (`10/16` bidirectional TX+RX: SMBus PEC, 1-Wire DS18B20, PS/2, JTAG, SWD, QSPI 4-thread, I2S, Modbus, MIDI, DHT22); **`5/5` `drand` round `6766518` blind draw PASS** (`+4/4` neg checks; `1/5` bidir `unio_microchip`, `4/5` TX); **`802/804` (`99.75%`) blinded 7D space** | [`test_real_protocol_catalog.py`](v02/verif/real_protocol_catalog/test_real_protocol_catalog.py) · [`test_drand_blind.py`](v02/verif/drand_blind_pack/test_drand_blind.py) |
| **Autonomous 10BASE-T ARP + ICMP** | **`5/5` `tshark 4.2.2` PASS (`0` host SPI)**: `244`-word on-chip Byte-Engine stack verifies HW `CRC0` RX FCS, computes RFC 1071 IPv4/ICMP checksums + TX FCS-32, emits **`45.83 µs` ARP Reply (`-29.6%` vs `v0.3`)** & **`61.75 µs` ICMP Reply (`-30.8%` vs `v0.3`)**, drops bad-FCS & wrong-IP ARPs | [`test_eth10_onchip_responder.py`](v02/verif/test_eth10_onchip_responder.py) · [`v04_bfd2169_suite_parity.json`](v02/verif/results/v04_bfd2169_suite_parity.json) |
| **Autonomous Hardware Recovery** | **`4/4` `sigrok-cli` PASS (`0` host SPI)**: Hung-I2C 9-SCL UM10204 auto-recovery, NACK TX-FIFO flush & clean retry, stuck-low `SCL` watchdog abort (`0xFA11` + `HOST_IRQ`), and Hardware Pin-Crossbar scrambled-cable auto-discovery | [`test_autonomous_demos_v037.py`](v02/verif/test_autonomous_demos_v037.py) · [`autonomous_demos_v037.json`](v02/verif/results/autonomous_demos_v037.json) |
| **Model-Based Fault Diagnosis** | **`12/12` (`100%`) fault states localized** (incl. `+15%`/`-13%` baud drift) in **`2.42` mean adaptive probes** vs `6` exhaustive (`59.7%` reduction) + **`3/3` single-fault & `2/2` iterative 2-fault closed-loop self-heal** verified via `sigrok-cli` | [`test_fault_diagnosis_v038.py`](v02/verif/test_fault_diagnosis_v038.py) · [`fault_diagnosis_v038.json`](v02/verif/results/fault_diagnosis_v038.json) |
| **Zero-Host HFT Risk Gate & Bridge** | **`10/10` `sigrok-cli` PASS (`0` host SPI)**: `1.5 Mbps` UART binary orders with **12-bit idle-HIGH framing resync** & HW `CRC0`, deterministic **`50.0 ns` (3-clk) TCAM kill-switch**, **`9.53 µs` wire-to-wire bridge latency (`-33.5%` vs `v0.3`)**, `0.0 ns`-jitter `2.5 Mbps` SPI Mode 0 output, `3/3` fault-recovery proofs *(framed digital-pin demo, not exchange TCP/IP)* | [`test_hft_risk_bridge_v039.py`](v02/verif/test_hft_risk_bridge_v039.py) · [`v04_bfd2169_suite_parity.json`](v02/verif/results/v04_bfd2169_suite_parity.json) |
| **Creative Zero-RTL Showcase Demos** | **`4/4` PASS (`16/16` live scenarios on `bfd2169`, `0` host SPI)**: (1) **Signed Device-Supplied Driver Boot** (48B driver + HW `CRC0` verify -> Thread 1 IMEM load -> `0xA53C`/`0x5AC3` handshake; **`831` clks [`-32.3%` vs `v0.3`] with exact `0`-clk constant-time refusal across valid & `6/6` tampered drivers**, `0` tampered loads), (2) **2-LED Optical Boot** (`Ext1 Maj-3` filters 7 spikes, live `CRC_RX` tap, **`±2%` drift / `±8%` jitter** -> `0xA55A` ACK, rejects glitched/missed flash), (3) **Single-Pin `8-FSK` Acoustic Telemetry** (`uio[0]` only, Goertzel FFT decodes **`"BRAAVOS-OK"`** clean [`21.65 dB`] & through `0.6 s` 64-tap room echo [`3.89 dB`], catches corrupted tone), (4) **8b/10b Running-Disparity SerDes TX+RX** (`251.1 µs` [`-40.1%` vs `v0.3`], 40-word SRAM #3 LUT, `DPLL0` + K28.5 alignment, `max_run=5`, catches invalid-10b code & pure RD violation) | [`test_creative_demos_v0314.py`](v02/verif/test_creative_demos_v0314.py) · [`v04_bfd2169_suite_parity.json`](v02/verif/results/v04_bfd2169_suite_parity.json) |
| **VLIW Superoptimizer, UART & Startup Align** | Blinded 120-bundle sweep (`seed=20261228`, strict `2%`): **`63.3% → 99.2%` (`119/120`, `4-port: 45% → 97.5%`)**; **`248/248` Manchester audit**; **`49/49` native 8N1 UART duplex** (`--uart-abs-edge`, `<=1` clk auto / `<=2` clks `0123`, incl. 4B bursts); **`317/320` (`77/80` @45% jitter)** unseen 4-way UART RX on `20–60 clk/bit` generator groups (`295–307/320` on wider `12–60 clk/bit` + sub-clock phase sets) via 2× HW DPLL (`--uart-4rx-dpll`); generalized **`--abs-edge` Bresenham unroller**: **`297/320` (`92.8%`, `59/80` 4/4 groups, `0` early replies, `8/8` families 100% TX-FIFO message-independent)** on 80 slow (`≥150 ns`) & **`40/160`** on 40 fast (`20–150 ns`) mixed groups; **`--adv-superopt` (`1,544`-wheel catalog + 2×-DPLL synthesizer)**: `12.0`-clk 2 Mbaud UART Z3 UNSAT boundary, **`24/24` (`96/96`)** 4-port 45%-jitter UART, **`80/80`** SPI Modes 0–3 Target RX at `5` clks/half-period, **`49/160`** fast mixed; **`488/500`** (`7/7` historical, `173/173` RTL phases) startup alignment | [`superopt.py`](v02/compiler/superopt.py) · [`abs_edge_opt.py`](v02/compiler/abs_edge_opt.py) · [`adv_superopt.py`](v02/compiler/adv_superopt.py) · [`uart_8n1_opt.py`](v02/compiler/uart_8n1_opt.py) · [`startup_align.py`](v02/compiler/startup_align.py) · [`adv_superopt_v0313.json`](v02/verif/results/adv_superopt_v0313.json) |
| **Invented Unseen Protocols & Isolation** | **`12/12` genuinely invented non-standard protocols** compiled & passed against separately written wire peers with injected jitter + **`12/12` malformed/corrupted controls caught** (`0` contention/OD); **`16/16` solo + `40/40` 4-way concurrent groups (`160/160` lanes)** isolation proof (`0` host SPI, `0` cross-lane corruption, `0`-clk pure-VLIW/DMA delta) | [`test_invented_protocols_peers_v0312.py`](v02/verif/test_invented_protocols_peers_v0312.py) · [`test_solo_vs_4way_isolation_v0312.py`](v02/verif/test_solo_vs_4way_isolation_v0312.py) · [`v04_bfd2169_suite_parity.json`](v02/verif/results/v04_bfd2169_suite_parity.json) |
| **v0.4 Whole-Chip & Niche-Edge Hostile Fuzzing** | **`540/540` PASS (`12.46M` cycles, `0` X/Z, `0` OD)**: `380/380` `Cat1–Cat6` whole-chip stress (`8.20M` cycles, dual-DMA + BE + Host SPI SRAM #3 storms, `80/80` mid-burst `dma_base` overwrite + back-to-back Transfer B, `C12` W1C & `FINDING-2` IRQ collisions) + **`160/160` `Cat7–Cat10` niche-edge fuzzer** (`4.26M` cycles: live VLIW `TX_PULL`/`RX_PUSH` vs. `TXN_UNDO`, `60/60` `xbar_dma_kick_i` × TXN CSR races at `Δ=-2..+2`, BE soft-reset/SMC/wrap, `wrap=0` boundaries); **`11,051/11,051` TX RESUME** + **`1,800/1,800` quiescent HOLD** (`0/87,440` lost); `228/228` compiler/RTC/edge-guard/loader pytest | [`fuzz_v04_wholechip_hostile.py`](v02/verif/fuzz_v04_wholechip_hostile.py) · [`test_v04_niche_edge_fuzzer.py`](v02/verif/test_v04_niche_edge_fuzzer.py) · [`test_v04_edge_guards.py`](v02/compiler/test_v04_edge_guards.py) · [`v04_wholechip_hostile_results.json`](v02/verif/results/v04_wholechip_hostile_results.json) · [`v04_niche_edge_fuzzer.json`](v02/verif/results/v04_niche_edge_fuzzer.json) |
| **Formal, RTC, Domain Predictor & Mutation** | `39/39` Yosys MiniSAT Q.E.D. + `ext2_dma_v033_fairness.sby` k-induction/BMC/COVER PASS; **`13/13` full-chip `RTL === GL` `equiv_induct` (`9,556/9,556` `$equiv`, `0` unproven)**; `1,821` Z3 QF_BV timed TV UNSAT; RTC admission (`hw_rev=v0.4` fair-RR + BE prefetch throttle) `100%` sound; **zero-shared-code domain predictor `12,160/12,160` exact** (`+56/56` live RTL); **`3,415` + `3,070`-case clean-room compiler fuzzers (`120/120` live RTL `0`-clk match, `0` fails)**; **`30/30` compiler + `98/98` RTL mutants killed (`100%`)**; `5/5` 3rd-party MIT IP (RTL & GL) | [`run_formal_v02.py`](v02/verif/formal/run_formal_v02.py) · [`run_equiv_gl.py`](v02/verif/formal/run_equiv_gl.py) · [`mutate_compiler.py`](v02/verif/mutate_compiler.py) · [`mutate_v02.py`](v02/verif/mutate_v02.py) · [`fuzz_compiler_hostile_cleanroom_v0313.py`](v02/verif/fuzz_compiler_hostile_cleanroom_v0313.py) |
| **Physical Sign-Off & 3-Corner SDF (`bfd2169`, CI `52624177553`)** | **60 MHz 3-corner STA**: slow **`+1.615 ns` (`66.44 MHz` Fmax)**, typ **`+7.184 ns`** (`105.45 MHz`), fast hold **`+0.109 ns`**, `0.000 ns` TNS; **`0/0/0` KLayout DRC / `0` Netgen LVS / `0` Antenna / `0` max-cap / `0` max-fanout**; `0.318 mV` VPWR / `0.329 mV` VGND IR drop; **`10/10` TT Precheck**, **`8/8` CI GL**, **`49/49` `signoff_audit.py`**, **`16/16` routed GL 2-FF CDC**; **`14/14` (`10` families + `4` planted neg) × 3-corner SDF GL (`42/42` PASS**, `4,283` FFs, `0` X/Z, strictly monotonic `slow > typ > fast`) + **`6/6` + overclock controls PROVEN** | [`signoff_audit.py`](v02/verif/signoff_audit.py) · [`test_gl_sdf_family_matrix_v0312.py`](v02/verif/test_gl_sdf_family_matrix_v0312.py) · [`v04_bfd2169_sdf_signoff.json`](v02/verif/results/v04_bfd2169_sdf_signoff.json) |

![Live Frozen-Silicon Waveforms (10BASE-T, HFT Kill-Switch, 8b/10b SerDes, 8-FSK Acoustic)](docs/figures/live_waveforms_showcase.png)

![Verification & 3-Corner SDF Sign-Off Dashboard](docs/figures/verification_and_sdf_dashboard.png)

---

## 4. Explicit Limitations & Engineering Contracts

We disclose BRAAVOS v0.4's architectural, compiler, and physical boundaries upfront rather than burying them in appendices:

1. **Shared 4-Context VLIW Barrel (`60 M bundles/s` shared vs. independent bit engines):**
   - All 4 threads share one 60 MHz issue pipeline via an `L ≤ 8` TDM wheel. Under extreme 4-way simultaneous high-jitter traffic (`45%` jitter, where pure uniform `[0,1,2,3]` drops to `26–32/80` before `--uart-4rx-dpll` recovers `73–77/80` on `20–60 clk/bit` sets and `295–307/320` lanes on wider `12–60 clk/bit` + sub-clock phase sets) or four concurrent ultra-fast (`20–150 ns`) mixed-rate streams (`25–27/160` default rising to `40/160` with `--abs-edge` / `49/160` with `--adv-superopt`, and `297/320` on `≥150 ns` slow mixed suites), slots contend. Fail-closed static timing refusal applies specifically to `at_rate`-checked regions (`11/11` sound on `at_rate` admissions) and RTC-checked FIFO/DMA flows, whereas bare unchecked `wait`/`delay` loops are not rate-checked by the static verifier.
   - Single-edge `60 MHz` (`16.67 ns`) sampling caps USB at `1.5 Mbps` Low-Speed (no `12 Mbps` Full-Speed) and drifting Manchester links at `~15–20 Mbps` (empirical cliff sweeps are preserved verbatim in [`v02/verif/ARCHIVED_DIAGNOSTIC_RESULTS.md`](v02/verif/ARCHIVED_DIAGNOSTIC_RESULTS.md)).
2. **Compiler Rate Tolerance (`±2%` default) vs. Strict Per-Edge External Oracles:**
   - The compiler's general `±2%` rate tolerance guarantees frame-level receiver correctness rather than zero cycle displacement on every individual edge (e.g., general `--superopt` UART duplex passes `39/49` RX-correct vs `37/49` strict zero-displacement TX edges; opt-in `--uart-abs-edge` reaches `49/49` `<=1` clk auto / `<=2` clks `0123` under an explicit 8N1 wire contract). Use `--strict-rate-tol`, `--superopt`, `--abs-edge`, and `--uart-abs-edge` when tighter edge budgets are required.
3. **Physical Slew Advisories on Frozen `v0.4` (`bfd2169`, CI `52624177553`):**
   - CI Run `52624177553` reports **`61` slow / `3` typ / `2` fast** transition advisories against the `0.75 ns` stdcell / `0.595 ns` SRAM constraints — specifically **`2` slow SRAM input pins** (`u_be_sram/A_DIN[11]` at `0.789 ns` slow / `0.513 ns` typ, `u_be_sram/A_DIN[10]` at `0.617 ns` slow; down from `v0.3`'s `5` SRAM pins up to `0.936 ns`) and worst stdcell slew `1.140 ns` (`_36663_/C`; down from `v0.3`'s `1.582 ns`). All three corners close with **`+1.615 ns` slow setup (`66.44 MHz`)**, `0` setup/hold/max-cap/max-fanout/DRC/LVS/antenna violations, `8/8` CI GL, `42/42` 3-corner SDF GL, and `6/6` + overclock controls PROVEN (`v04_bfd2169_sdf_signoff.json`).
   - *Other sign-off disclosures:* `100/100` Magic `obsm4-metal4` overlap markers are coordinate-audited strictly inside the 4 IHP SRAM macro bboxes (`0` outside, `0/0/0` KLayout SG13CMOS5L DRC on merged GDS, `0` Netgen LVS); Step-21's PDN warning occurs prior to Step-22's `Project.ExtendPowerStripes` SRAM bridge (Step-60 IR-drop confirms 100% VPWR/VGND connectivity).
4. **Digital/SDF Simulation Scope & Explicit Hardware Contracts:**
   - No physical silicon or board-level pull-up/analog probe measurement exists yet; all hardware evidence is from RTL sim, post-layout GL & 3-corner SDF GL sim, OpenSTA, formal proofs, and KLayout/Netgen sign-off.
   - Explicit `v0.4` software/compiler contracts (enforced statically in [`ir.py`](v02/compiler/ir.py), [`rtc_admission.py`](v02/compiler/rtc_admission.py), and [`rp2350_loader.py`](v02/sw/rp2350_loader.py) and live-verified in [`test_v04_niche_edge_fuzzer.py`](v02/verif/test_v04_niche_edge_fuzzer.py)):
     - Non-wrapping (`wrap=0`) DMA bursts must stay in-bounds (`base + eff_len <= 512`) so 1-bit `addr_sat` remains exact on `TXN_HOLD` rewind.
     - Pause/quiesce the target VLIW thread before TX-direction `TXN_UNDO` (`quiesce_thread=True` default in `rp2350_loader.py`) so FWFT `TX_PULL` cannot launch one head word on the exact `flush_i` cycle.
     - Clear `be_run=0` for `>=2` cycles before pulsing `G_CTRL[10]` (`be_rst_req`) (`soft_reset_byte_engine()` in `rp2350_loader.py`) to drain any in-flight `rd1/rd2` bus read.
     - Do not assign RX DMA to `tid ∈ {0,1}` while `pair_mode=1` or assign both CH0 and CH1 to the same `(tid, direction)`.
   - Synchronous `rst_n` (`≥ 2` clocks), live IMEM write steal, and raw TCAM override CSR OD guard remain documented in [`docs/EVIDENCE_LEDGER.md`](docs/EVIDENCE_LEDGER.md) and [`docs/PHYSICAL_TIMING_AND_PMODS.md`](docs/PHYSICAL_TIMING_AND_PMODS.md). Three unused legacy v0.1 files in `src/` (`project.v`, `braavos_bit_engine.v`, `braavos_store.v`, excluded by `info.yaml`) remain untouched.

---

## 5. Repository Map & Deep-Dive Documentation

| Path | Contents & Purpose |
|---|---|
| [`v02/rtl/`](v02/rtl/) & [`src/`](src/) | Frozen `v0.4` (`bfd2169`) Verilog RTL (10 promoted modules, byte-identical between `v02/rtl/` and `src/`) |
| [`v02/compiler/`](v02/compiler/) | 5-pass `.bproto` v2 compiler, Dual-Bound timing verifier, `v0.4` RTC admission engine (`--hw-rev v0.4 --rtc`), `--superopt` V2, `--abs-edge`, & `--adv-superopt` |
| [`v02/examples/`](v02/examples/) | Copyable [`quickstart_unfamiliar_proto.sh`](v02/examples/quickstart_unfamiliar_proto.sh) plus Python protocol & novel protocol builders |
| [`v02/verif/`](v02/verif/) | 59-protocol `sigrok-cli`/`tshark` pack, creative zero-RTL demos, `540`-scenario `v0.4` hostile+niche fuzzers, autonomous demos, fault diagnosis, HFT risk bridge, formal SAT/GL equiv, mutants, and raw JSON logs |
| [`docs/figures/`](docs/figures/) | Publication-grade annotated GDS renders, vector architecture & ISA/TDM diagrams, live silicon waveforms, and verification dashboard (reproducible via [`v02/docs/gen_figures.py`](v02/docs/gen_figures.py)) |
| [`docs/EVIDENCE_LEDGER.md`](docs/EVIDENCE_LEDGER.md) | Claim-by-claim provenance ledger (SHA-256 digests, CI run IDs, exact commands, and caveats) |
| [`docs/PHYSICAL_TIMING_AND_PMODS.md`](docs/PHYSICAL_TIMING_AND_PMODS.md) | CMOS5L pad/mux timing budgets, RP2350 clock ppm, `rst_n` behavior, Pmod BOM, and sign-off forensics |
| [`docs/JANE_STREET_RUBRIC.md`](docs/JANE_STREET_RUBRIC.md) · [`docs/AI_USAGE.md`](docs/AI_USAGE.md) | Competition rubric mapping & transparent AI-usage disclosure |
| [`v02/docs/architecture.md`](v02/docs/architecture.md) · [`v02/verif/ARCHIVED_DIAGNOSTIC_RESULTS.md`](v02/verif/ARCHIVED_DIAGNOSTIC_RESULTS.md) | Complete VLIW ISA, TDM wheel & CSR reference; transparent guide to boundary/cliff sweeps (`37/59`, `46/55`, etc.) |

### Full Reproduction Commands

```bash
# 1. Verify frozen v0.4 silicon RTL & config identity (empty diff required)
git diff bfd2169 -- src/ v02/rtl/ src/config.json info.yaml

# 2. Core + protocol + third-party MIT IP + v0.4 DMA/BE + compiled .bproto cocotb RTL suites
make -C v02/test WAVES=0
make -C v02/test protocols novel dpll_ext chaos paired_dpll hft_real ouch_itch interop WAVES=0
make -C v02/compiler WAVES=0

# 3. Compiler, v0.4 edge guards, RTC admission, superoptimizer V2, RP2350 loader & physical checks (228+ pytest)
pytest -v v02/sw/ v02/compiler/test_v04_edge_guards.py v02/compiler/test_compiler_unit.py \
          v02/compiler/test_rtc_admission.py v02/compiler/test_superopt.py \
          v02/physical/test_pdn_v02.py v02/physical/test_parse_librelane_summary.py

# 4. External decoders (59-proto --spoil), creative demos, v0.4 hostile+niche fuzzers, autonomous/HFT demos
pytest -v v02/verif/sigrok_50_pack/test_sigrok_50_pack.py \
          v02/verif/test_creative_demos_v0314.py \
          v02/verif/test_v04_niche_edge_fuzzer.py \
          v02/verif/test_eth10_onchip_responder.py \
          v02/verif/test_hft_risk_bridge_v039.py \
          v02/verif/test_autonomous_demos_v037.py \
          v02/verif/test_fault_diagnosis_v038.py \
          v02/verif/real_protocol_catalog/test_real_protocol_catalog.py
python3 v02/verif/fuzz_v04_wholechip_hostile.py --recompile

# 5. Formal SAT, RTL===GL equiv, mutation suites (30 compiler / 98 RTL), CDC, sign-off & 3-corner SDF GL
python3 v02/verif/formal/run_formal_v02.py && python3 v02/verif/formal/run_equiv_gl.py
python3 v02/verif/mutate_compiler.py && python3 v02/verif/mutate_v02.py --workers 4
python3 v02/verif/cdc_check.py --self-test && python3 v02/verif/test_gl_sdf_3corner.py
```

See [`CHANGELOG.md`](CHANGELOG.md) for full release history, [`docs/info.md`](docs/info.md) for the Tiny Tapeout datasheet summary, and branch `v0.3-frozen` (tag `v0.3.14`) for the archived `5c15dbb` baseline.
