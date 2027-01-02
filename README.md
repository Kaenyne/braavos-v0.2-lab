# BRAAVOS v0.4.1 — Reprogrammable 60 MHz Protocol Emulator ASIC

[![GDS / Precheck / GL Sim](https://github.com/Kaenyne/braavos-v0.2-lab/actions/workflows/gds.yaml/badge.svg)](https://github.com/Kaenyne/braavos-v0.2-lab/actions/workflows/gds.yaml)
[![RTL / Compiler / Formal Verify](https://github.com/Kaenyne/braavos-v0.2-lab/actions/workflows/v02_verify.yaml/badge.svg)](https://github.com/Kaenyne/braavos-v0.2-lab/actions/workflows/v02_verify.yaml)

**BRAAVOS v0.4.1 (`tt_um_lucasew0_braavos_v02`, `G_ID = 0xC402`, `CSR_HW_REV = 0x0401`)** is a 100% single-edge, latch-free, runtime-reprogrammable protocol emulator ASIC targeting Tiny Tapeout `ttihp27a` (**IHP `sg13cmos5l`, 8×4 tiles, `1.225 mm²`, `60 MHz`**) for the [Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/). It combines a **4-context 32-bit VLIW barrel core**, a **pipelined 16-bit Byte Engine (2-cycle ALU via speculative prefetch with DMA-aware holdoff)**, **4×1 KiB IHP SRAMs**, a **60 MHz pin crossbar with TCAM/CLC/PI-DPLL and post-mux hardware open-drain clamp (`CSR_PIN_OD_MASK`)**, and **dual-channel fair-RR transactional burst DMA (`TXN_HOLD/KEEP/UNDO/RESUME`)**, all programmed over RP2350 Host SPI from a high-level `.bproto` DSL with static timing and Real-Time Calculus (RTC) admission.

> **Release Identity & Provenance ([`docs/RELEASE_MANIFEST.md`](docs/RELEASE_MANIFEST.md) · [`docs/HISTORY.md`](docs/HISTORY.md)):**
> - **Frozen Silicon (`v0.4.1-silicon`):** Commit **`734b7c45bb6913c10018d6523ed5374cde5020d2`** (`734b7c4`) · Original Cloud CI GDS Run **[`53101752250`](https://github.com/Kaenyne/braavos-v0.2-lab/actions/runs/53101752250)** (`53/53` strict sign-off PASS) · 60 MHz 3-corner STA (`EXTRACTED (OpenSTA/RCX)`): **`+1.167 ns`** slow setup (**`64.52 MHz`** internal Fmax), **`+0.109 ns`** fast hold, **`0` SRAM-pin `.lib` slew violations across all 3 corners**, **`69.92%`** utilization (**`46,294`** stdcells, **`4,334`** FFs, `0` latches, `0` `negedge clk`), **`0.272 mV`** static IR drop, **`0` DRC / `0` LVS / `0` Antenna**, **`100%` full-interconnect + per-bit SRAM 3-corner SDF**, and **routed `RTL === GL` equivalence**.
> - **Initial Release Tag (`v0.4.1`) vs. Post-Release Software Hardening:** Historical tag `v0.4.1` (`95842ac`) is kept immutable and never moved. Subsequent software/compiler/loader/CI hardening and GDS reverification (Run **[`53217822005`](https://github.com/Kaenyne/braavos-v0.2-lab/actions/runs/53217822005)** on `6b52869`, `4/4` workflows green) leave all 12 frozen silicon paths byte-for-byte identical to `734b7c4`.
> - **Pre-Silicon Scope:** *(All ASIC physical/timing metrics are post-layout EDA/simulation — no fabricated silicon exists yet; see [`docs/KNOWN_LIMITATIONS.md`](docs/KNOWN_LIMITATIONS.md) and the synthesizable physical-peer FPGA bench kit in [`v02/fpga/`](v02/fpga/).)*

---

## 1. Three Reproducible Engineering Claims

### Claim 1 — Runtime-Programmable Flexibility + Blind Stateful Protocol Ablation
On unmodified RTL with **zero host SPI traffic after startup**, BRAAVOS executes an unseen full-duplex stateful protocol (**`AETHER-16`**: `1.500 Mbps` 8N1 async serial, `CTS_N` egress backpressure, CRC-16/USB `0xA001`, 4 opcodes, `FAULT_IN`/`KILL_OUT` emergency reflex, 16 hidden events: 10 valid, 2 bad-CRC, 1 truncated, 3 mid-frame faults, 2 backpressure stalls, final state `0x8EFE`) **concurrently with 2 bit-exact background protocols** (Thread 2: `1.875 MHz` SPI Mode 0 telemetry [`298/298` bit-exact]; Thread 3: `1.000 Mbps` UART 8N1 beacon [`69/69` bit-exact]). Matched hardware-accelerator ablation ([`test_blind_stateful_ablation_v041.py`](v02/verif/test_blind_stateful_ablation_v041.py) · [`blind_stateful_ablation_v041.json`](v02/verif/results/blind_stateful_ablation_v041.json)):

| Ablation Config (Unmodified RTL, `0` Host SPI, `0` Bg Errors) | Pin-to-Action Reflex (`FAULT_IN → KILL_OUT`) | Byte-Engine Turnaround (No BP, Mean) | Complete E2E Txn (No BP, Mean) | BE Processing Throughput |
|---|---|---|---|---|
| **Config A — Full Hardware Accel** (`TCAM + HW CRC + DMA`) | **`50.0 ns`** (`3` clks, **`0 ns` jitter**) | **`6.20 µs`** (`372.25` clks) | **`86.85 µs`** (`5,211.25` clks) | **`161,182` frames/s** |
| **Config B — No TCAM** (SW polling; `HW CRC + DMA` ON) | `816.7 ns` mean / **`1,667 ns` max** (`18–100` clks) | `6.50 µs` (`390.00` clks) | `87.15 µs` (`5,229.00` clks) | `153,846` frames/s |
| **Config C — No HW CRC + No DMA** (`TCAM` ON, SW CRC+FIFO)* | `50.0 ns` (`3` clks, `0 ns` jitter) | **`28.64 µs`** (`1,718.25` clks) | `109.29 µs` (`6,557.25` clks) | `34,919` frames/s |
| **Measured Hardware Accelerator Gain** | **`16.3×` mean / `33.3×` worst-case speedup** | **`4.62×` faster turnaround** | **`1.26×` faster E2E** | **`4.62×` BE throughput** |

*\*Disclosure (`blind_stateful_ablation_v041.json`): On frozen RTL, Byte-Engine speculative prefetch remains enabled when DMA is idle, so Config C isolates pure HW CRC + DMA removal; disabling prefetch as well would roughly double Config C's SW CRC loop (`~3,400` clks).*

Beyond `AETHER-16`, the same frozen RTL passes **`59/59` `.bproto` protocols + `59/59` `--spoil` negative controls + `249/249` single-bit payload flips** across `56` unmodified external decoders (`sigrok-cli 0.7.2` + `tshark 4.2.2`), plus **`12/12` genuinely invented unseen protocols** (`+ 12/12` malformed controls caught) against independently written wire peers with injected jitter ([`v041_a073155_suite_parity.json`](v02/verif/results/v041_a073155_suite_parity.json)).

### Claim 2 — Deterministic Wire-to-Action Latency & Autonomous Framing (`0` Host SPI)
Every latency figure below is measured directly on external pins at `60 MHz` (`16.667 ns`/clk) with **`0` host SPI transactions** during active execution and explicit start/stop boundaries:

| Autonomous Benchmark | Latency (`v0.4.1`) | Exact Start Boundary (External Pin) | Exact Stop Boundary (External Pin) | Scope & Artifact |
|---|---|---|---|---|
| **Staged Symbol-Edge-to-Kill** (HFT Risk Gate) | **`50.0 ns`** (`3` clks, `0 ns` jitter) | Rising edge of restricted symbol bit-2 clock on `SYM_CLK` (`uio[5]`) | Falling edge of open-drain `KILL_ALERT_N` (`uio[6]`) | `10/10` `sigrok-cli` PASS · [`v041_a073155_suite_parity.json`](v02/verif/results/v041_a073155_suite_parity.json) |
| **Unstaged Pin-to-Action Reflex** (`AETHER-16`) | **`50.0 ns`** (`3` clks, `0 ns` jitter) | Rising edge of external `FAULT_IN` (`uio[0]`) | Rising edge of external `KILL_OUT` (`uio[1]`) | `3/3` mid-frame faults · [`blind_stateful_ablation_v041.json`](v02/verif/results/blind_stateful_ablation_v041.json) |
| **HFT Risk Bridge Turnaround** (UART → SPI)* | **`9.53 µs`** (`572` clks, `-33.5%` vs `v0.3`, `0 ns` jitter) | End of final `1.5 Mbps` UART RX payload data bit (`ui[0]`) | Falling edge of egress `2.5 MHz` SPI `CS_n` (`uio[2]`) | Also `8.87 µs` (`532` clks) stop-bit → `CS_n`; `10.13 µs` (`608` clks) data → first `SCLK` |
| **`AETHER-16` Byte-Engine Turnaround** (No BP) | **`6.20 µs`** mean (`372.25` clks; `6.00–6.33 µs`) | End of last ingress `1.5 Mbps` UART frame bit (`ui[0]`) | Start of first egress reply start bit (`uo[0]`) | Complete E2E (first RX bit → last TX stop bit): `86.85 µs` mean |
| **Autonomous 10BASE-T ARP Reply** | **`45.83 µs`** (`2,750` clks, `-29.6%` vs `v0.3`) | First `60 MHz` cycle after RX differential carrier ends on `uio_in[5:4]` (end of RX `TP_IDL`) | First `60 MHz` cycle where TX differential driver asserts `uio_oe[1:0]` (TX preamble bit 0) | `tshark 4.2.2` verified FCS & ARP · [`v041_a073155_suite_parity.json`](v02/verif/results/v041_a073155_suite_parity.json) |
| **Autonomous 10BASE-T ICMP Echo Reply** | **`61.75 µs`** (`3,705` clks, `-30.8%` vs `v0.3`) | First `60 MHz` cycle after RX differential carrier ends on `uio_in[5:4]` (end of RX `TP_IDL`) | First `60 MHz` cycle where TX differential driver asserts `uio_oe[1:0]` (TX preamble bit 0) | `tshark 4.2.2` verified FCS + RFC 1071 IPv4/ICMP checksums |

*\*Scope note: The HFT Risk Gate & Bridge is a framed digital-pin UART-to-SPI risk filter with HW CRC-32, 12-bit idle-HIGH framing resync, and TCAM kill-switch — not an exchange TCP/IP NIC.*

### Claim 3 — Formal, Physical & Release Integrity
- **Immutable Silicon Freeze & Provenance (`v0.4.1-silicon`):** All RTL, config, GDS, STA, equivalence, and sign-off digests are pinned in [`docs/RELEASE_MANIFEST.md`](docs/RELEASE_MANIFEST.md) (frozen silicon commit `734b7c4`, original GDS CI Run `53101752250`, `53/53` strict PASS; historical release tag `v0.4.1` at `95842ac` never moved; GDS reverification Run `53217822005` on `6b52869` green with `0` diff across all 12 frozen paths).
- **Physical Sign-Off (`0` SRAM-Pin Library Slew Across All 3 Corners):** `+1.167 ns` slow setup (`64.52 MHz` internal Fmax), `+0.109 ns` fast hold, `0` max-cap / `0` max-fanout / `0` SRAM-pin library slew violations across slow, typ, and fast corners, `0.272 mV` static IR drop, `0` KLayout DRC, `0` Netgen LVS, `0` Antenna, `0` latches, `0` `negedge clk`.
- **`100%` Full-Interconnect + Per-Bit SRAM 3-Corner SDF:** Post-layout timing simulation annotates `100.0%` of extracted interconnect arcs (`93,446/93,446` arcs on the bucketed hierarchical netlist, `136,373` IOPATHs, `64` distinct per-bit SRAM arcs across all 4 macros) across slow/typ/fast corners (`0` SDF/warn/VPI errors, `0` X/Z, strictly monotonic `slow > typ > fast`, plus `125 MHz` slow overclock failure negative control proven; [`gl_sdf_full_interconnect_v041.json`](v02/verif/results/gl_sdf_full_interconnect_v041.json)).
- **Formal Proofs, Equivalence, Mutation & Whole-Chip Fuzzing:** **`41/41`** ([`formal_v041_results.json`](v02/verif/formal/formal_v041_results.json)) + **`9/9`** ([`formal_v03_isolation_results.json`](v02/verif/formal/formal_v03_isolation_results.json)) Yosys MiniSAT Q.E.D. (including unbounded zero-assumption proof `proof1f_od_postmux_top_unbounded` & BMC8 `proof1g_od_postmux_unconstrained_bmc8` of post-mux hardware open-drain clamp `CSR_PIN_OD_MASK`, plus `ext2_dma_v033_fairness.sby` k-induction/BMC/COVER and `10/10` formal non-vacuity checks), **true routed PDK `RTL === GL` equivalence** (`1/1` full-chip routed netlist: **`4,433/4,433`** `$equiv` proven / `0` unproven in [`equiv_gl_routed_v041.json`](v02/verif/formal/equiv_gl_routed_v041.json), plus `13/13` Yosys-synthesized targets with explicit 4-macro SRAM cut-points; [`run_equiv_gl.py`](v02/verif/formal/run_equiv_gl.py)), **`108/108` RTL + `30/30` compiler mutants killed (`100%`)**, **`1,040/1,040` hostile + niche + deep-boundary whole-chip fuzz scenarios** (`19.70M` cycles, `0` X/Z, `0` OD violations), **`540/540` end-to-end `.bproto` → live-RTL differential fuzz cases** (`705` RTL sims, `3/3` negative controls caught), and **`1,200`-flip software-configured hardware Lockstep Twins** (`228/228` = `100.0%` twin wire-fault catch, `0` silent corruptions).

---

## How BRAAVOS Programs a Wire (30-Second Worked Example)

Before diving into architecture and verification tables, here is the entire `.bproto` → 32-bit VLIW → wire flow in one concrete bidirectional exchange (**8b TX → Hi-Z turnaround → 8b RX at `7.5 Mbps` on `60 MHz`**, full walkthrough in **[`docs/TUTORIAL_WORKED_EXAMPLE.md`](docs/TUTORIAL_WORKED_EXAMPLE.md)**):

```text
protocol BIDIR_SYNC8 {
    clock 60 MHz;
    pins { sdio: uio[0] push_pull init=hiz; sclk: uio[1] push_pull init=0; cs_n: uio[3] push_pull init=1; }
    thread host [mode=txrx, tx_bits=8, rx_bits=8, order=msb] {
        pull; drive cs_n=0; enable_oe sdio;
        repeat 8 { at_rate 7.5 Mbps { drive sclk=0; shift_out sdio; drive sclk=1; } }
        tristate sdio; drive sclk=0;                               // 1-slot Hi-Z bus turnaround
        repeat 8 { at_rate 7.5 Mbps { drive sclk=0; drive sclk=1; shift_in sdio; } }
        drive sclk=0; drive cs_n=1; push; halt;
    }
}
```

- **15 micro-ops → `8` 32-bit VLIW words (`1.88×` packing, `+0.00 ns` skew, `--rtc` `[ADMITTED]`):** Per [`v02/spec/isa_spec.py`](v02/spec/isa_spec.py) (`[31:28] TX | [27:25] RX | [24:22] OE | [21:19] SS | [18:17] CRC | [16:13] FLOW | [12:10] DLY | [9:0] IMM`), **`PC 0 = 0xC060C088`** executes **4 operations in one slot** (`TX_PULL` + `OE_L0_DRV` + `SS_L3_0` + `FLOW_RPT(len=2, cnt=8)`), and **`PC 3 = 0x0088C088`** releases `sdio` Hi-Z (`OE_L0_HIZ`), drops `sclk=0`, and arms the 8× RX loop (`PC 4..5`).
- **Deterministic TDM Wheel & Live Wire Timing (`0` Host SPI):** On `[0, 1, 2, 3]` (`4` clks = `66.7 ns`/slot, `d_min = 4`, `0` hazards; or interference-safe `[0, 1, 2, 3, 1, 0, 3, 2]` with `d_min = 3`, `0` flushes), live RTL executes `t = 0` (`cs_n` fall) → `t = 4..64` (`0xA5` TX) → `t = 68` (`sdio_oe 1→0`, `0` contention) → `t = 72..132` (`0x5C` RX) → `t = 140` (`cs_n` rise, `2,333.3 ns`, `0` Host SPI clocks).
- **Fail-Closed Static Refusal & Zero-Shift Concurrency:** Tightening TX by 1 clock (`at_rate 8.571 Mbps` = `7` clks vs `8` clks) fails at compile time (`overshoot of +1.00 cycles (+16.7 ns, +14.3%)`, exit `1`, no JSON emitted), and adding a concurrent `1.5 Mbps` UART TX thread on Thread 1 leaves Thread 0's `8/8` words and every single wire edge **bit-identical (`0` mismatches over `602` RTL cycles)**. See **[`docs/TUTORIAL_WORKED_EXAMPLE.md`](docs/TUTORIAL_WORKED_EXAMPLE.md)** for the full bit-by-bit decode, RTC refusal, and cycle table.

---

## 2. Architecture & Post-Layout Profile at a Glance

![BRAAVOS Post-Layout GDS View (IHP sg13cmos5l, 8×4 tiles, 1.225 mm²)](docs/figures/die_gds_v04_annotated.png)

![BRAAVOS Architecture Overview](docs/figures/architecture_overview.png)

*Additional visual plates: [32-bit VLIW ISA & Asymmetric TDM Wheel](docs/figures/vliw_isa_and_tdm_wheel.png) · [RTL Simulation Waveforms Showcase (10BASE-T, HFT Kill-Switch, 8b/10b SerDes, 8-FSK Acoustic)](docs/figures/live_waveforms_showcase.png) · [Verification & 3-Corner SDF Sign-Off Dashboard](docs/figures/verification_and_sdf_dashboard.png) (regenerated from GDS & JSON artifacts via [`v02/docs/gen_figures.py`](v02/docs/gen_figures.py)). Full architecture & CSR specification in [`docs/architecture.md`](docs/architecture.md).*

| Subsystem | BRAAVOS `v0.4.1` (`734b7c4`) Hardware Specification |
|---|---|
| **Physical & 3-Corner STA** | IHP `sg13cmos5l`, 8×4 tiles (`1724.16 × 710.64 µm` = `1.225 mm²`), `60 MHz` (`16.667 ns`), **`+1.167 ns`** slow setup (**`64.52 MHz`** Fmax), **`+0.109 ns`** fast hold, **`0` SRAM-pin slew violations (all 3 corners)**, **`46,294`** stdcells (**`4,334`** FFs, `0` latches, `0` `negedge clk`), **`69.92%`** util, **`0.272 mV`** IR drop |
| **VLIW Barrel Core** | 4 hardware threads sharing a `512×32` dual-SRAM code store (`128` words/thread) on a programmable `L ≤ 8` TDM wheel (`[0,1,2,3]`, `[0,1,2]`, `[0,0,0,0]` single-thread `60 MHz`); zero-overhead `FLOW_RPT` loops |
| **Pin Front-End & Safety** | Full pin crossbar (`uio[7:0]`, `uo[5:0]`, `ui[4:0]`), per-cycle push-pull/OD OE, **post-mux HW open-drain clamp `CSR_PIN_OD_MASK` (`0x80F9`)**, 4× LUT4 Pin-CLCs with sustain filters, 6-rule wildcard TCAM (`50 ns` pin-to-pin reflex), Majority-3 EMI filter, W1C sticky status, atomic 24-bit timestamp/TCAP |
| **Clock Recovery & Lockstep** | 2× 60 MHz fractional PI-DPLLs (verified `[-4.0%, +4.25%]` frequency drift on 10BASE-T, 400× IEEE ±100 ppm) + on-chip dual-stream lockstep comparator (`braavos_pair`) |
| **Byte Engine & Transactional DMA** | Pipelined 16-bit protocol processor on `512×16` SRAM #3 (2-cycle ALU via speculative prefetch + DMA-aware holdoff, clean `be_rst_req` pipe drain), 2× HW CRC-1..32, 10× `4×16` FWFT FIFOs with consumer-side `flush_i` priority + sticky `CSR_FIFO_DROP_STAT` (`0x80F8`), 1-cycle 4×4 event crossbar, dual-channel fair-RR transactional burst DMA (`TXN_HOLD/KEEP/UNDO/RESUME`, HW `wrap=0` clamp & conflict guard) |
| **On-Chip Debug & Host Bring-Up** | Dedicated `512×16` SRAM #4 lossless 60 MHz RLE logic analyzer with sticky wrap flag (`LA_STAT[15]`) + TCAM-triggered Ext3 wire-glitch injector; `CSR_HW_REV = 0x0401` (`0x80FA`); RP2350 SPI Mode 0 loader ([`rp2350_bringup_minimal.py`](v02/examples/rp2350_bringup_minimal.py)) |

---

## 3. 2-Minute Copyable Quickstart

Run an end-to-end compile → SHA-256 JSON round-trip → live RTL simulation → unmodified `sigrok-cli` positive & `--spoil` negative control flow in **~3 seconds** (`python3`, `iverilog`, and `sigrok-cli` required):

```bash
# Option A: Self-contained quickstart (verifies v02/rtl/ == src/, compiles arm_swd.bproto w/ v0.4 RTC,
# hashes & round-trips JSON, loads THAT EXACT image into live RTL, and verifies sigrok-cli + --spoil)
bash v02/examples/quickstart_unfamiliar_proto.sh

# Option B: Reproduce the AETHER-16 blind stateful protocol ablation (Config A vs B vs C, ~1.2 s)
python3 v02/verif/test_blind_stateful_ablation_v041.py --out /tmp/aether16_ablation.json

# Option C: Run the 5-stage RP2350 hardware bring-up & recovery sequence against the v0.4.1 behavioral mock
python3 v02/examples/rp2350_bringup_minimal.py --mock
```

**Representative verbatim output of `bash v02/examples/quickstart_unfamiliar_proto.sh`** (Icarus Verilog `12.0` + `sigrok-cli 0.7.2`):

```text
==> [1/3] Verify RTL tree parity (v02/rtl/ == src/) and compute RTL fingerprint
OK: 10 shared RTL files byte-identical between v02/rtl/ and src/ (HEAD=734b7c4, rtl_sha256=e5bd2a314fcce5f3...)

==> [2/3] Compile v02/compiler/examples/arm_swd.bproto (--hw-rev v0.4 --rtc --json)
BRAAVOS v0.2 Protocol Compile Report: ARM_SWD
  System Clock : 60.000 MHz (16.667 ns/cycle) | Hardware Rev : v0.4 | TDM Wheel : [0, 1, 2, 3]
  Code Size    : 37 micro-ops -> 21 VLIW words (packing ratio 1.76x, 21/512 total SRAM)
  Checked Props: edge_mode=rate_tol, rtc_admitted=true, pin_safety_checked=true, hw_od_mask=0x00
BRAAVOS v0.4 Real-Time Calculus Admission Report: ARM_SWD [ADMITTED]
OK: Compiled image SHA-256 : 58841169479d951878e7663f08038cbf79b93a985b8fb66704358cc15998c48b
OK: JSON round-trip        : deserialize(serialize()) and from_json(to_json()) exact match

==> [3/3] Load EXACT Step-2 Image (SHA-256 verified) -> Live RTL Sim -> Unmodified sigrok-cli + --spoil
Exact-Image End-to-End Verification Summary:
  * Source / Image  : v02/compiler/examples/arm_swd.bproto (sha256=58841169479d9518...)
  * Compiled Stats  : 21 VLIW words, wheel=[0, 1, 2, 3], 1122 RTL clks
  * Safety Checks   : halted=1, od_violations=0, contention=0
  * Positive Control: PASS — sigrok-cli (swd): swd-1: IDCODE | swd-1: OK | swd-1: 0x2ba01477
  * Negative Control: PASS — --spoil (flip SWD DPIDR data bit -> parity mismatch) rejected (spoiled_accepted=False)
```

---

## 4. Protocol Coverage, 4-Way Concurrency & Verification Evidence

### 4.1 Protocol Coverage Breakdown (Real-Time 1× vs Scaled · Bidirectional vs TX-Only)

| Protocol Suite | Total | Real-Time (`1×`) | Scaled Sim | Bidirectional | TX-Only | Negative Controls / Payload Audit | Script & Artifact |
|---|---:|---:|---:|---:|---:|---|---|
| **59-Protocol External Decoder Suite** (`56` unmodified decoders: `55` `sigrok-cli` + `tshark`) | **`59/59`** | **`55/59`** (`93.2%`) | **`4/59`** *(DALI 25×, IR-NEC 75×, IR-RC5 50×, Wiegand 25×; all 4 compile 1× OK)* | **`30/59`** (`19` multi-byte peer data RX + `11` peer ACK/handshake) | **`29/59`** (`0` RX-only) | **`59/59` `--spoil` PASS + `249/249` (`100%`) single-bit flips caught**; `0` OD/contention | [`test_sigrok_50_pack.py`](v02/verif/sigrok_50_pack/test_sigrok_50_pack.py) · [`v041_a073155_suite_parity.json`](v02/verif/results/v041_a073155_suite_parity.json) |
| **`AETHER-16` Blind Stateful Ablation** (with 2 concurrent bg threads) | **`3/3`** configs | **`3/3`** (`1×`) | `0` | **`3/3`** full-duplex + CTS + reflex | `0` | `2` bad-CRC + `1` truncated + `3` fault + `2` CTS stalls; `0` host SPI | [`test_blind_stateful_ablation_v041.py`](v02/verif/test_blind_stateful_ablation_v041.py) · [`blind_stateful_ablation_v041.json`](v02/verif/results/blind_stateful_ablation_v041.json) |
| **Invented Unseen Protocols** (independent wire peers + jitter) | **`12/12`** | **`12/12`** (`1×`) | `0` | Mixed bidir / framed peers | — | **`12/12` malformed/corrupted controls caught**; `0` OD/contention | [`test_invented_protocols_peers_v0312.py`](v02/verif/test_invented_protocols_peers_v0312.py) · [`v041_a073155_suite_parity.json`](v02/verif/results/v041_a073155_suite_parity.json) |
| **Real-World Protocol Catalog** | **`16/16`** | **`16/16`** (`1×`) | `0` | **`10/16`** (SMBus PEC, 1-Wire, PS/2, JTAG, SWD, QSPI, I2S, Modbus, MIDI, DHT22) | **`6/16`** | `0` OD/contention | [`test_real_protocol_catalog.py`](v02/verif/real_protocol_catalog/test_real_protocol_catalog.py) |
| **`drand` Round `6766518` Blind Draw** | **`5/5`** | **`5/5`** (`1×`) | `0` | **`1/5`** (`unio_microchip`) | **`4/5`** | **`4/4` negative checks**; plus `802/804` (`99.75%`) blinded 7D space | [`test_drand_blind.py`](v02/verif/drand_blind_pack/test_drand_blind.py) |

### 4.2 4-Way Concurrency Isolation & Fast Mixed-Rate Saturation Envelopes

Measured on `v0.4.1` RTL (`16/16` solo baselines + `5` tuples × `8` deterministic `sha256` seeds = `40` concurrent 4-way groups, `0` host SPI, `0` OD/contention; [`test_solo_vs_4way_isolation_v0312.py`](v02/verif/test_solo_vs_4way_isolation_v0312.py) · [`solo_vs_4way_isolation_v0312.json`](v02/verif/results/solo_vs_4way_isolation_v0312.json)):

| Suite | Lane Pass | All-4-Correct Groups | Simultaneous On-Wire Overlap | Exact `solo == concurrent` Equality | Determinism & Envelopes |
|---|---|---|---|---|---|
| **4-Way Isolation Proof** (`T01..T16`, dual-DMA + CRC + OD + bidir replies) | **`160/160`** | **`40/40`** (`0` refusals/misses) | **`40/40` groups (`min 400 clks`)** | **`40/40` groups / `160/160` lanes** (`160/160` payload, `160/160` OE, `104/104` pure-VLIW edge-exact, `0`-clk pure-VLIW & DMA delta) | Deterministic `sha256` seeds (`sha256_le32_mod997_deterministic`) |

For explicit **fast mixed-rate saturation envelopes, observability floors, and host-contention service curves**, see [`concurrency_admission_curves_v041.json`](v02/verif/results/concurrency_admission_curves_v041.json) ([`test_concurrency_admission_curves_v041.py`](v02/verif/test_concurrency_admission_curves_v041.py)):
- **Single-pulse observability floor:** `16.67 ns` (`1` clk) edge-latched vs `16.67 × N ns` (`16.67 / 33.33 / 50.0 / 66.67 ns` for `1–4` lanes) TDM level-polled.
- **Framed 8-bit 100%-all-N admission floor:** `66.67 ns` (1/2/4 lanes) and `50.0 ns` (3 lanes); symmetric drift `±2.0%` (1/2/4 lanes) / `±1.0%` (3 lanes) at `5 Mbps` (`16` bits).
- **Host-SPI / DMA / IMEM service curves:** BE ALU CPI `2.06` (prefetch ON) vs `4.64` (DMA holdoff, `2.25×`); live 16-bit Host IMEM write steals exactly `1` clk on `[0]` (`2` clks per 32-bit VLIW word) or `4` clks on `1/4` phases (`mean 1` clk) on `[0,1,2,3]`.

### 4.3 Full Verification & Autonomous Showcase Evidence Map

| Area | Verified Result (`v0.4.1`) | Direct Script & Artifact |
|---|---|---|
| **Autonomous 10BASE-T ARP + ICMP** | **`5/5` `tshark 4.2.2` PASS (`0` host SPI)**: `244`-word on-chip Byte-Engine stack verifies HW `CRC0` RX FCS, computes RFC 1071 IPv4/ICMP checksums + TX FCS-32, emits **`45.83 µs` ARP Reply** & **`61.75 µs` ICMP Reply**, drops bad-FCS & wrong-IP ARPs | [`test_eth10_onchip_responder.py`](v02/verif/test_eth10_onchip_responder.py) · [`v041_a073155_suite_parity.json`](v02/verif/results/v041_a073155_suite_parity.json) |
| **Zero-Host HFT Risk Gate & Bridge** | **`10/10` `sigrok-cli` PASS (`0` host SPI)**: `1.5 Mbps` UART binary orders with **12-bit idle-HIGH resync** & HW `CRC0`, deterministic **`50.0 ns` (3-clk) TCAM kill-switch**, **`9.53 µs` wire-to-wire turnaround**, `0.0 ns`-jitter `2.5 MHz` SPI Mode 0 egress, `3/3` fault-recovery proofs *(framed digital-pin demo, not exchange TCP/IP)* | [`test_hft_risk_bridge_v039.py`](v02/verif/test_hft_risk_bridge_v039.py) · [`v041_a073155_suite_parity.json`](v02/verif/results/v041_a073155_suite_parity.json) |
| **Autonomous Recovery & Fault Diagnosis** | **`4/4` `sigrok-cli` PASS (`0` host SPI)** (hung-I2C 9-SCL UM10204 recovery, NACK TX-FIFO flush & retry, stuck-SCL watchdog abort, scrambled-cable crossbar discovery); **`12/12` fault states localized** in `2.42` mean adaptive probes vs `6` exhaustive (`59.7%` reduction) + `3/3` single-fault & `2/2` 2-fault closed-loop self-heal | [`test_autonomous_demos_v037.py`](v02/verif/test_autonomous_demos_v037.py) · [`test_fault_diagnosis_v038.py`](v02/verif/test_fault_diagnosis_v038.py) · [`autonomous_demos_v037.json`](v02/verif/results/autonomous_demos_v037.json) · [`fault_diagnosis_v038.json`](v02/verif/results/fault_diagnosis_v038.json) |
| **Creative Zero-RTL Showcase Demos** | **`4/4` PASS (`16/16` live scenarios, `0` host SPI)**: (1) **CRC-Checked Autonomous Driver Boot (Constant-Time Corruption Rejection)** (48B driver + HW `CRC0` verify → Thread 1 IMEM load → `0xA53C`/`0x5AC3` handshake; **`831` clks [`-32.3%` vs `v0.3`] with exact `0`-clk constant-time delta across valid & `6/6` corrupted drivers**, `0` corrupted loads; *trusted-peripheral integrity check, NOT a cryptographic signature/MAC*), (2) **2-LED Optical Boot** (`Ext1 Maj-3` filters 7 spikes, `±2%` drift / `±8%` jitter → `0xA55A` ACK, rejects glitched/missed flash), (3) **Single-Pin `8-FSK` Acoustic Telemetry** (`uio[0]` only, Goertzel FFT decodes `"BRAAVOS-OK"` clean `21.65 dB` & `0.6 s` room echo `3.89 dB`, catches corrupted tone), (4) **8b/10b Running-Disparity SerDes TX+RX** (`251.1 µs` [`-40.1%` vs `v0.3`], 40-word SRAM #3 LUT, `DPLL0` + K28.5, `max_run=5`, catches invalid-10b & pure RD violations) | [`test_creative_demos_v0314.py`](v02/verif/test_creative_demos_v0314.py) · [`v041_a073155_suite_parity.json`](v02/verif/results/v041_a073155_suite_parity.json) |
| **18-Protocol Zero-Context External Programmer Trial** | **3 isolated zero-context programmers** (`specs.sha256` frozen pre-coding, zero examples/RTL access): **Attempt 1 (zero-shot, 0 compiler runs):** `12/18` compiled (`6` static `TimingError` refusals), **`5/18` (`27.8%`)** live RTL pass; **Final (1 assisted retry using raw judge + `--report` only):** **`18/18` (`100.0%`) live `v0.4.1` RTL pass**, `15/18` RTC admitted, **`0` silent wrong accepts**, `0` OD/contention (`28.1` avg VLIW words) | [`blind_stranger_bench/REPORT.md`](v02/verif/blind_stranger_bench/REPORT.md) · [`judge.py`](v02/verif/blind_stranger_bench/judge.py) · [`results.json`](v02/verif/blind_stranger_bench/results.json) |
| **Host-Disconnected 4-Port Stateful & Overload Trial** | **`5/5` PASS (`0` Host SPI clks across `41,704` clks / `695.1 µs`)**: `100.0%` 4-port simultaneous overlap (`39,763` clks) with pre-peer frozen SHA-256 images; Port A stateful tagged WRITE→`10.65 µs` ACK→bad-CRC/truncated/extra-byte silent rejects→READ integrity; Ports B/C/D **`0`-clk exact `solo == concurrent` edge/OE/payload equality across `2,979` wire edges**; Stage 2 proves live RX FIFO overflow (`CSR_FIFO_DROP_STAT = 0x0040`), **exact same-cycle `set-wins-over-clear` (`cycle 16108`)**, and clean recovery | [`test_host_disconnected_4port_v041.py`](v02/verif/test_host_disconnected_4port_v041.py) · [`host_disconnected_4port_v041.json`](v02/verif/results/host_disconnected_4port_v041.json) |
| **Cumulative Fractional PWM/PPM & Wheel-Steal Proofs** | **`40/40` (`100%`)** certified cumulative fractional schedules across all `(i,j)` prefix states & `45–55%` duty margins (`max 9.33 ns` vs `4/40` naive = **`33.6×` median / `59.1×` max drift reduction**; live RTL `8.00 ns` vs `160 ns` drift); interference-tolerant wheel solver (`[0,1,2,3]` starved under `steal_period=4` → solves `[0,1,2,3,1,0,3,2]` across 2,127 candidates); `13`-clk ADMITTED (`0` RTL misses) vs `12`-clk REJECTED (`4` RTL misses) boundary pair | [`scheduler.py`](v02/compiler/scheduler.py) · [`test_v041_top4_compiler.py`](v02/compiler/test_v041_top4_compiler.py) · [`v041_compiler_wheel_and_pwm_proof.json`](v02/verif/results/v041_compiler_wheel_and_pwm_proof.json) |
| **Sparse-Sampling Waveform Classifier & Ambiguity Witness** | **256-alphabet exact sweep**: `155/256` minimal Hamming-`≥3` sample masks + `101/256` concrete `AmbiguityWitness` fail-closed guards (`256/256` symbolic VLIW verified); live `v0.4.1` RTL (`6` ROBDD classifiers): **`25/25` clean, `423/423` shifted+1-bit-flipped corrected, `66/66` ambiguous/invalid erased, `0` silent wrong replies** | [`waveform_classifier.py`](v02/compiler/waveform_classifier.py) · [`test_waveform_classifier_v041.py`](v02/verif/test_waveform_classifier_v041.py) · [`waveform_classifier_v041.json`](v02/verif/results/waveform_classifier_v041.json) |
| **VLIW Superoptimizer, Fast 4-Way & UART** | Blinded 120-bundle sweep (`2%` tol): **`63.3% → 99.2%` (`119/120`, `4-port: 45% → 97.5%`)**; **`248/248` Manchester audit**; **`49/49` native 8N1 UART duplex**; **`317/320` (`77/80` @45% jitter)** unseen 4-way UART RX via 2× HW DPLL; **`297/320`** slow mixed (`≥150 ns`); **`fastTri` fast mixed (`20–150 ns`, upgraded `fast_parallel_solver` on frozen `v0.4.1`):** **`49/160 → 84/160` (`52.5%`, `+71.4%` gain, `100.0%` admission precision `0` false admits, `2/40` all-4 groups `G20`/`G25`, `12/40` `≥3/4`, `35/36` in `100–150 ns`, `13` Pin-CLC + `28` DPLL wins)**; **`488/500`** startup align | [`fast_parallel_solver.py`](v02/compiler/fast_parallel_solver.py) · [`test_fasttri_v041_upgrade.py`](v02/verif/test_fasttri_v041_upgrade.py) · [`fasttri_v041_upgrade.json`](v02/verif/results/fasttri_v041_upgrade.json) · [`adv_superopt.py`](v02/compiler/adv_superopt.py) |
| **Software-Configured Hardware Lockstep Twins** | **Zero-RTL-edit hardware lockstep on frozen `v0.4.1`:** T0+T1 `[0,1,0,1]` + `60 MHz` `Pin-CLC 0` (`prev_uio ^ uio_s2`) + `TCAM` 1-clk Hi-Z release + RLE LA trigger; `0` false trips across `9,400` 1-wire UART & 2-wire SPI cycles; **`1,200`-flip live-RTL campaign:** **`228/228` (`100.0%`)** twin-domain wire faults caught & released Hi-Z in `4–6` clks (`83–100 ns`, `0` silent corruptions vs `118/118` unpaired), plus **`15/15`** shared-pipeline SEUs caught by 1-clk barrel staggering (`94/125` shared-domain catch, common-mode blind spots explicitly reported) | [`lockstep_twins.py`](v02/sw/lockstep_twins.py) · [`test_lockstep_twins_v041.py`](v02/verif/test_lockstep_twins_v041.py) · [`lockstep_twins_v041.json`](v02/verif/results/lockstep_twins_v041.json) |
| **End-to-End `.bproto` → Live-RTL Differential Fuzzer** | **`540/540` PASS (`0` failed across `705` live-RTL `vvp` sims incl. `165` `--superopt`)** against a 100% independent zero-shared-code `.bproto` semantic interpreter covering stalling waits, bundling/CRC/shifts, control flow, multi-thread asymmetric wheels, and timed `at_rate`; **`3/3` deliberate compiler-fault negative controls caught** | [`test_bproto_rtl_diff_fuzzer.py`](v02/verif/test_bproto_rtl_diff_fuzzer.py) · [`bproto_rtl_diff_fuzzer_v041.json`](v02/verif/results/bproto_rtl_diff_fuzzer_v041.json) |
| **Whole-Chip, Niche-Edge & Deep Hostile Fuzzing (`Cat1–Cat16`)** | **`1,040/1,040` PASS (`19.70M` cycles, `0` X/Z, `0` OD)**: `380/380` `Cat1–Cat6` (`8.20M` clks) + `160/160` `Cat7–Cat10` (`4.26M` clks) + **`500/500` `Cat11–Cat16` deep boundary fuzzer** (`7.25M` clks: SRAM #3 storms + `TX_PULL`/`TXN_UNDO` + `FIFO_DROP_STAT` W1C, `190,765` live `CSR_PIN_OD_MASK` clamp interceptions, LA wrap chaos, `190` in-flight BE reset drain races, 24b timer wrap + live `rp2350_loader` hot-replace, `0x1000` SPI burst & precedence matrix); `308` compiler/SW/RTC/loader/hygiene pytest | [`test_v041_deep_hostile_fuzzer.py`](v02/verif/test_v041_deep_hostile_fuzzer.py) · [`v041_deep_hostile_fuzzer.json`](v02/verif/results/v041_deep_hostile_fuzzer.json) · [`fuzz_v04_wholechip_hostile.py`](v02/verif/fuzz_v04_wholechip_hostile.py) · [`test_v04_niche_edge_fuzzer.py`](v02/verif/test_v04_niche_edge_fuzzer.py) |
| **Formal, Equivalence, Mutation & Domain** | **`41/41`** + **`9/9`** Yosys MiniSAT Q.E.D. (incl. unbounded `CSR_PIN_OD_MASK` clamp) + `ext2_dma_v033_fairness.sby` k-induction/BMC/COVER + `10/10` formal non-vacuity; **true routed PDK `RTL === GL` `equiv_induct` (`1/1` full-chip routed netlist: `4,433/4,433` `$equiv` proven / `0` unproven, plus `13/13` Yosys-synthesized targets)**; `1,821` Z3 QF_BV timed TV UNSAT; RTC admission `100%` sound; **`108/108` RTL + `30/30` real-sandbox compiler mutants killed (`100%`, incl. live RTL diff kills)**; `12,160/12,160` zero-shared-code domain predictor; `5/5` 3rd-party MIT IP | [`run_formal_v02.py`](v02/verif/formal/run_formal_v02.py) · [`run_formal_v03_isolation.py`](v02/verif/formal/run_formal_v03_isolation.py) · [`equiv_gl_routed_v041.json`](v02/verif/formal/equiv_gl_routed_v041.json) · [`run_equiv_gl.py`](v02/verif/formal/run_equiv_gl.py) · [`mutate_v02.py`](v02/verif/mutate_v02.py) · [`mutate_compiler.py`](v02/verif/mutate_compiler.py) · [`mutation_compiler_v041.json`](v02/verif/results/mutation_compiler_v041.json) · [`formal_nonvacuity.json`](v02/verif/results/formal_nonvacuity.json) |
| **Physical Sign-Off & Full-Interconnect SDF** | **Original GDS CI `53101752250` (`734b7c4`, `v0.4.1-silicon`) + Reverification CI `53217822005` (`6b52869`, `4/4` green)**: `+1.167 ns` slow setup (`64.52 MHz` internal Fmax), `+0.109 ns` fast hold, **`0` SRAM-pin library slew across all 3 corners**, `0.272 mV` IR drop, `0` KLayout DRC / `0` Netgen LVS / `0` Antenna, `10/10` TT Precheck, `16/16` routed GL 2-FF CDC, **`100%` full-interconnect (`93,446/93,446`) + `64` per-bit SRAM 3-corner SDF** + `125 MHz` overclock negative control PROVEN | [`docs/RELEASE_MANIFEST.md`](docs/RELEASE_MANIFEST.md) · [`signoff_audit.py`](v02/verif/signoff_audit.py) · [`test_gl_sdf_full_interconnect.py`](v02/verif/test_gl_sdf_full_interconnect.py) · [`gl_sdf_full_interconnect_v041.json`](v02/verif/results/gl_sdf_full_interconnect_v041.json) |

![RTL Simulation Waveforms Showcase (10BASE-T, HFT Kill-Switch, 8b/10b SerDes, 8-FSK Acoustic)](docs/figures/live_waveforms_showcase.png)

![Verification & 3-Corner SDF Sign-Off Dashboard](docs/figures/verification_and_sdf_dashboard.png)

---

## 5. Explicit Limitations & Engineering Contracts

For the complete, unvarnished engineering register, see **[`docs/KNOWN_LIMITATIONS.md`](docs/KNOWN_LIMITATIONS.md)**. Key boundaries upfront:

1. **Shared 4-Context VLIW Barrel (`60 M bundles/s` aggregate) & Fast Mixed-Rate Ceiling:**
   - All 4 threads share one 60 MHz issue pipeline via an `L ≤ 8` TDM wheel and 2 hardware PI-DPLLs. Four concurrent ultra-fast (`20–150 ns`) mixed-rate streams saturate the barrel (`49/160` baseline → `84/160` [`52.5%`, `2/40` all-4 groups, `100%` admission precision] with `fast_parallel_solver.py`, vs `297/320` on `≥150 ns` slow mixed suites; see [`concurrency_admission_curves_v041.json`](v02/verif/results/concurrency_admission_curves_v041.json) and [`fasttri_v041_upgrade.json`](v02/verif/results/fasttri_v041_upgrade.json)).
   - Single-edge `60 MHz` (`16.667 ns`) sampling caps USB at `1.5 Mbps` Low-Speed (no `12 Mbps` Full-Speed) and drifting Manchester links at `~15–20 Mbps`. Fail-closed static timing refusal applies to `at_rate`-checked regions and RTC-checked FIFO/DMA flows; bare unchecked `wait`/`delay` loops are counted explicitly in `checked_properties`.
2. **RP2350 Host SPI Service Rate (`5 MHz` Default / `7.5 MHz` Max) & `4×16` FIFO Policy:**
   - `braavos_fifo.v` evaluates `full` (`cnt == 4`) before `pop`, dropping incoming pushes on `full && pop` and latching sticky W1C `CSR_FIFO_DROP_STAT` (`0x80F8`; safe RTC limit `B_max <= 3`).
   - Accounting for full Mode 0 CSR framing overhead, Host SPI sustains **`~99.3 kw/s`** (`604` clks/word) at the **`5 MHz`** board default (`--host-spi-hz 5000000`) and **`~148.5 kw/s`** (`404` clks/word) at the **`7.5 MHz`** board cap (`--host-spi-hz 7500000`). Streams exceeding that rate without on-chip DMA are honestly rejected by default RTC admission (`v02/compiler/README.md`).
3. **Simulation/EDA Provenance (No Fabricated Silicon Yet) & FPGA Physical-Peer Kit:**
   - No fabricated `ttihp27a` dies or PCB oscilloscope measurements exist yet. All ASIC timing, area, power, IR-drop, DRC/LVS, and SDF results are **`EXTRACTED (OpenSTA/RCX)`** / **`VERIFIED-IN-GL-SDF`**; pad/mux, pull-up, and crystal budgets in [`docs/PHYSICAL_TIMING_AND_PMODS.md`](docs/PHYSICAL_TIMING_AND_PMODS.md) are **`MODELED`**, and true wafer measurements remain **`UNMEASURED`** until chips return.
   - [`v02/fpga/`](v02/fpga/) provides a synthesizable FPGA bench kit (`ECP5` / `Arty A7`, `4× BRAM`, `0` latches) whose captures are strictly stamped `ENVIRONMENT = FPGA_BENCH`.
4. **Explicit `v0.4.1` Hardware/Software Contracts & Sign-Off Footnotes:**
   - `v0.4.1` enforces key safety invariants in hardware (`CSR_PIN_OD_MASK` post-mux OD clamp, `wrap=0` DMA clamp, consumer-side `txf_flush_i` priority, `be_rst_req` read-pipe drain, sticky `CSR_FIFO_DROP_STAT` & `LA_STAT[15]`, strict CSR decode, atomic timer/TCAP latching). Software contracts enforced by [`rp2350_loader.py`](v02/sw/rp2350_loader.py) and [`rtc_admission.py`](v02/compiler/rtc_admission.py) include: synchronous `rst_n` low `≥ 2` clks (`≥ 16` rec) and high `≥ 2` clks before `CS_n` falls; hot-reload OD clamp ordering (disconnect stale `PINSEL` before replacing `CSR_PIN_OD_MASK`); DMA `(tid, dir)` ownership tracking across `HOLD`/`UNDO`/`RESUME`; serialized phase-locked Lockstep Twin launch (`launch_strategy = "lockstep_twins_phase_locked"`); and avoiding live IMEM writes while hard-real-time threads run.
   - *Sign-off footnotes ([`docs/PHYSICAL_TIMING_AND_PMODS.md`](docs/PHYSICAL_TIMING_AND_PMODS.md) · [`docs/KNOWN_LIMITATIONS.md`](docs/KNOWN_LIMITATIONS.md)):* `104/104` Magic `obsm4-metal4` markers lie strictly inside the 4 IHP SRAM bboxes (`0` outside; KLayout DRC = `0/0/0`, Netgen LVS = `0`); Step-21's pre-extension PDN count precedes Step-22's `Project.ExtendPowerStripes` (Step-60 IR-drop confirms 100% VPWR/VGND connectivity). Three unused legacy `v0.1` files in `src/` (excluded by `info.yaml`) remain untouched to preserve the frozen silicon tree.

---

## 6. Repository Map & Full Reproduction Commands

| Path | Contents & Purpose |
|---|---|
| [`docs/TUTORIAL_WORKED_EXAMPLE.md`](docs/TUTORIAL_WORKED_EXAMPLE.md) | 1-page worked tutorial from `.bproto` source → 32-bit VLIW bitfields → TDM wheel & live pin/OE timeline → static timing/RTC refusal → zero-shift 2nd thread |
| [`docs/RELEASE_MANIFEST.md`](docs/RELEASE_MANIFEST.md) | Authoritative `v0.4.1` release manifest (frozen SHA `734b7c4`, CI run IDs, GDS/netlist/SDF digests, 3-corner STA, routed `RTL === GL` & sign-off checklist) |
| [`docs/KNOWN_LIMITATIONS.md`](docs/KNOWN_LIMITATIONS.md) | Canonical honest register of hardware, clock-grid, FIFO, Host SPI, SRAM, Lockstep Twin common-mode, DMA, and pre-silicon limits |
| [`docs/HISTORY.md`](docs/HISTORY.md) | Clean chronological record (`v0.1` → `v0.4.1` + immutable tag policy) separating current `v0.4.1` evidence from archived milestones |
| [`docs/PHYSICAL_TIMING_AND_PMODS.md`](docs/PHYSICAL_TIMING_AND_PMODS.md) | Provenance-tagged CMOS5L pad/mux budgets, RP2350 `5/7.5 MHz` framed SPI, `rst_n` & OD-safe hot-reload, DMA/twin loader contracts, external Pmod BOM, and sign-off forensics |
| [`docs/architecture.md`](docs/architecture.md) | Complete BRAAVOS `v0.4.1` architecture, 32-bit VLIW ISA, TDM wheel, Byte-Engine ISA, and CSR register reference |
| [`docs/EVIDENCE_LEDGER.md`](docs/EVIDENCE_LEDGER.md) · [`docs/JANE_STREET_RUBRIC.md`](docs/JANE_STREET_RUBRIC.md) · [`docs/AI_USAGE.md`](docs/AI_USAGE.md) | Claim-by-claim provenance ledger, competition rubric mapping, and AI-usage disclosure |
| [`v02/compiler/README.md`](v02/compiler/README.md) · [`v02/compiler/`](v02/compiler/) | 5-pass `.bproto` v2 compiler, Dual-Bound timing verifier, `v0.4` RTC admission (`--host-spi-hz`), `--lockstep-twins`, `--superopt`, `--abs-edge`, & `--adv-superopt` |
| [`v02/fpga/`](v02/fpga/) | Turnkey synthesizable FPGA physical-peer bench kit (`fpga_sram_512x16.v`, `top_fpga_bench.v`, `run_fpga_peer_bench.py`, ULX3S/Arty A7 Pmod pinouts) |
| [`v02/examples/quickstart_unfamiliar_proto.sh`](v02/examples/quickstart_unfamiliar_proto.sh) | 2-minute copyable end-to-end compile → SHA-256 JSON → live RTL → unmodified `sigrok-cli` + `--spoil` script |
| [`v02/examples/rp2350_bringup_minimal.py`](v02/examples/rp2350_bringup_minimal.py) | Minimal 5-stage RP2350 hardware bring-up, single-buffer SHA-256 verified-byte load, `CSR_HW_REV` / `CSR_PIN_OD_MASK` check, VLIW readback & SPI-fault recovery (`--mock` or `--port`) |
| [`v02/rtl/`](v02/rtl/) & [`src/`](src/) | Frozen `v0.4.1` Verilog RTL (`10` promoted modules, byte-identical between `v02/rtl/` and `src/`) |
| [`v02/verif/`](v02/verif/) | `AETHER-16` ablation, 59-proto `--spoil` pack, 4-way isolation & admission curves, creative demos, `1,040`-scenario hostile+niche+deep fuzzers, `540`-case diff fuzzer, formal SAT/equiv, `108` RTL / `30` compiler mutants, full-interconnect 3-corner SDF, and committed JSON artifacts |
| [`v02/verif/ARCHIVED_DIAGNOSTIC_RESULTS.md`](v02/verif/ARCHIVED_DIAGNOSTIC_RESULTS.md) · [`CHANGELOG.md`](CHANGELOG.md) | Empirical cliff/boundary sweeps and early `v0.2`/`v0.3` changelog |

```bash
# 1. 2-minute unfamiliar-protocol quickstart + AETHER-16 ablation + RP2350 mock bring-up + FPGA bench sim
bash v02/examples/quickstart_unfamiliar_proto.sh
python3 v02/verif/test_blind_stateful_ablation_v041.py
python3 v02/examples/rp2350_bringup_minimal.py --mock
python3 v02/fpga/run_fpga_peer_bench.py --sim

# 2. Core, protocol, 3rd-party MIT IP, Byte-Engine/DMA & compiled .bproto cocotb RTL suites
make -C v02/test WAVES=0
make -C v02/test protocols novel dpll_ext chaos paired_dpll hft_real ouch_itch interop WAVES=0
make -C v02/compiler WAVES=0

# 3. 59-proto --spoil, invented peers, 4-way isolation, admission curves, autonomous/HFT/creative demos & fuzzers
python3 v02/verif/sigrok_50_pack/test_sigrok_50_pack.py --spoil --workers 4
python3 v02/verif/test_invented_protocols_peers_v0312.py --workers 4
python3 v02/verif/test_solo_vs_4way_isolation_v0312.py
python3 v02/verif/test_concurrency_admission_curves_v041.py
pytest -v v02/verif/test_creative_demos_v0314.py v02/verif/test_eth10_onchip_responder.py \
          v02/verif/test_hft_risk_bridge_v039.py v02/verif/test_autonomous_demos_v037.py \
          v02/verif/test_fault_diagnosis_v038.py v02/verif/test_v04_niche_edge_fuzzer.py
python3 v02/verif/fuzz_v04_wholechip_hostile.py --recompile

# 4. Formal SAT (41+9), RTL===GL equivalence, mutants (108 RTL / 30 compiler), CDC & full-interconnect 3-corner SDF
python3 v02/verif/formal/run_formal_v02.py && python3 v02/verif/formal/run_formal_v03_isolation.py
python3 v02/verif/formal/run_equiv_gl.py --workers 4
python3 v02/verif/mutate_compiler.py && python3 v02/verif/mutate_v02.py --workers 4
python3 v02/verif/cdc_check.py --self-test && python3 v02/verif/test_gl_sdf_full_interconnect.py
```

See [`docs/info.md`](docs/info.md) for the Tiny Tapeout datasheet summary and [`docs/HISTORY.md`](docs/HISTORY.md) (plus branch `v0.3-frozen` / tag `v0.3.14`) for archived milestones.
