# BRAAVOS v0.4.1 — Known Limitations & Engineering Boundaries

> **Document Purpose (`D1`):** This is the canonical, unvarnished register of hardware,
> timing, host-interface, compiler, verification-scope, and pre-silicon boundaries for
> **BRAAVOS `v0.4.1`** (`tt_um_lucasew0_braavos_v02`, `G_ID = 0xC402`, `CSR_HW_REV = 0x0401`,
> frozen silicon tag `v0.4.1-silicon` at commit `734b7c45bb6913c10018d6523ed5374cde5020d2`).
> For detailed architecture specs see [`architecture.md`](architecture.md); for board/Pmod
> budgets and sign-off forensics see [`PHYSICAL_TIMING_AND_PMODS.md`](PHYSICAL_TIMING_AND_PMODS.md);
> for claim-by-claim receipts see [`EVIDENCE_LEDGER.md`](EVIDENCE_LEDGER.md); for historical
> milestones see [`HISTORY.md`](HISTORY.md).

---

## 1. Silicon Fabrication Status & Evidence Provenance

No fabricated Tiny Tapeout `ttihp27a` (`IHP sg13cmos5l`) silicon dies or PCB oscilloscope
captures exist yet. Every metric reported in this repository falls into one of six explicit
evidence grades:

| Label | Meaning | Applies To |
|---|---|---|
| `EXTRACTED (OpenSTA/RCX)` | Measured directly from post-route RC-extracted netlists, 3-corner OpenSTA/OpenROAD, KLayout DRC, Netgen LVS, and IR-drop reports on Cloud CI GDS Run `53101752250` (`734b7c4`) and reverification Run `53217822005` (`6b52869`). | 3-corner STA (`+1.167 ns` slow / `+0.109 ns` fast hold), `0/0/0` SRAM `.lib` slew, `0` DRC/LVS/Antenna, `0.272 mV` static IR drop, `69.92%` util. |
| `VERIFIED-IN-GL-SDF` | Post-layout back-annotated gate-level timing simulation (`iverilog -gspecify -ginterconnect`, 3 corners). | `93,446/93,446` (`100%`) interconnects + `64` per-bit SRAM arcs + `125 MHz` slow overclock negative control. |
| `FORMAL-PROVED` | Symbolic proof via Yosys MiniSAT, `yosys-smtbmc`/Z3 k-induction, `equiv_induct`, or Z3 QF_BV SMT. | `41/41` + `9/9` SAT proofs (incl. unbounded `CSR_PIN_OD_MASK`), `4,433/4,433` routed `RTL === GL`, `16/16` routed 2-FF CDC, `1,821` Z3 timed TV. |
| `VERIFIED-IN-RTL-SIM` | Live cycle-accurate RTL simulation (`iverilog` / `Verilator` + behavioral IHP SRAM models). | Protocol suites, `AETHER-16` ablation, 4-way isolation, fuzzers, Lockstep Twins, and `v02/fpga/run_fpga_peer_bench.py --sim` (`ENVIRONMENT = FPGA_BENCH`). |
| `MODELED (board/pad budget)` | Analytical or behavioral system budgets (not wafer measurements). | TT mux + CMOS5L pad round-trip (`~10 ns`), pad jitter (`2–4 ns`), RP2350 `+92 ppm` crystal, pull-up RC times, framed Host SPI service curve. |
| `UNMEASURED (pending fabricated silicon)` | True on-bench physical ASIC silicon measurements. | Real wafer PVT Fmax, on-PCB pad slew/jitter, quiescent/dynamic supply current, ESD/EMI noise floor, physical FPGA-to-IC captures. |

---

## 2. Clock Grid, Sampling Floor & Protocol Speed Ceilings

### 2.1 Single-Edge `60 MHz` (`16.667 ns`) Grid — No Sub-Cycle Edges, No USB 1.1 Full-Speed
- BRAAVOS `v0.4.1` is 100% single-edge synchronous (`0` latches, `0` `negedge clk`, `0` DDR
  output stages, `0` analog delay lines). Every pin transition and sample aligns to the rising
  `60 MHz` clock edge (`16.667 ns` granularity).
- **No USB 1.1 Full-Speed (`12 Mbps`):** At `60 MHz`, `12 Mbps` leaves only `5` clocks/bit,
  which cannot accommodate NRZI bit-stuffing, oversampling, fractional DPLL phase nudges, and
  multi-thread slot sharing. Only **USB 1.1 Low-Speed (`1.5 Mbps`, `40` clocks/bit)** is
  supported and verified (TX+RX, NRZI, 6-ones stuffing, HW CRC-5/16, 18-packet HID enumeration).
- **Drifting Link Ceiling:** Asynchronous inputs pass through 2-FF synchronizers (`±1` clock =
  `16.67 ns` quantization uncertainty). High-rate open-loop sampling degrades when `16.67 ns` is
  a large fraction of the bit window (`~15–20 Mbps` practical ceiling for drifting Manchester
  links without external synchronous clocking; see
  [`v02/verif/ARCHIVED_DIAGNOSTIC_RESULTS.md`](../v02/verif/ARCHIVED_DIAGNOSTIC_RESULTS.md)).
- **Short-Pulse Observability Floors** (verified in
  [`concurrency_admission_curves_v041.json`](../v02/verif/results/concurrency_admission_curves_v041.json)):
  - **Edge-latched / Pin-CLC / TCAM / RLE LA:** `≥ 16.67 ns` (`1` clock + `t_su + t_h`).
  - **Unlatched TDM level polling (`FLOW_JPIN`, `WM_PIN_0`/`WM_PIN_1`):** `≥ 16.67 × N ns`
    where `N = d_max` is the thread's worst circular wheel gap (`16.67 / 33.33 / 50.0 / 66.67 ns`
    for `1–4` balanced lanes).

### 2.2 Shared 4-Context Barrel (`60 M bundles/s` Aggregate) & 4-at-Once `20–150 ns` Sharing Bounds
- Four hardware threads (`T0..T3`) share **one** `60 MHz` VLIW issue pipeline via a programmable
  `L ≤ 8` TDM wheel and share **two** `60 MHz` hardware PI-DPLLs (`DPLL0`, `DPLL1`).
- **Fast Mixed-Rate Saturation (`20–150 ns` bit/half-bit periods):** Four concurrent ultra-fast
  streams compete directly for TDM slots and the two DPLLs. On the 40-group / 160-lane `fastTri`
  benchmark (`20–150 ns`), the upgraded `fast_parallel_solver.py` admits **`84/160` (`52.5%`)**
  lanes with **`100.0%` admission precision (`0` false admits)** and `2/40` all-4 groups
  (`G20`, `G25`), compared to `297/320` (`92.8%`) on slow mixed suites (`≥ 150 ns`).
- **Feasibility vs. Exhaustive Optimality (`M10`):** In `v02/compiler/fast_parallel_solver.py`,
  bounded search mode (`max_wheels`) can terminate once a feasible solution satisfies all active
  lane margins without proving global optimality across all canonical wheels (`1 / 77 / 1,119 /
  6,620` for `1–4` active threads). The solver reports explicit `termination_reason` and
  `optimality_status` (`bounded_feasible` vs `exhaustive_optimal`) so callers never mistake a
  budget-stopped feasible wheel for an exhaustive optimum.

---

## 3. On-Chip Memory, FIFO Policy & Live Code Access Limits

### 3.1 Fixed SRAM Capacities (`4 × 512×16` = `4 KiB` Total)
- **VLIW Code Store (`SRAM #1/#2`, `512×32`):** Strictly partitioned into **`128` 32-bit VLIW
  words per thread** (`T0..T3`). Programs exceeding 128 words on any thread fail statically with
  `ResourceError`.
- **Byte-Engine Memory (`SRAM #3`, `512×16`):** Shared single-port memory for Byte-Engine code,
  data, and DMA Bank 0 (`Host SPI > Byte-Engine > DMA0/DMA1`, with hardware `dma_sram3_holdoff`
  throttling BE speculative prefetch during active DMA bursts; BE CPI shifts from `2.06` to
  `4.64` under continuous DMA holdoff).
- **RLE Logic Analyzer Buffer (`SRAM #4`, `512×16`):** Lossless `60 MHz` RLE trace memory
  (`512` words = `8.53 µs` worst-case every-clock transitions, up to `2.18 ms` 8-ch / `34.95 ms`
  4-ch sparse). Ring-buffer wrap sets sticky `LA_STAT[15]`.
- **Volatility:** IHP `RM_IHPSG13_1P_512x16_c2_bm_bist` macros have no hardware reset and lose
  contents when power-gated or deselected on Tiny Tapeout; full host reload is required after
  power-on or project deselection.

### 3.2 `4×16` FWFT FIFO `push && full && pop` Rejection Policy
- Inside `v02/rtl/braavos_fifo.v`, `full` (`cnt == 4`) is evaluated **before** `pop`:
  `do_push = push && (cnt != 3'd4)`.
- When a `4×16` FIFO is already full (`cnt == 4`), a simultaneous `push` and `pop` completes the
  `pop` (`cnt <= 3`), **drops the incoming `push`**, and latches the corresponding sticky
  race-free W1C overflow bit in **`CSR_FIFO_DROP_STAT` (`0x80F8`)** (`[3:0]` TX, `[7:4]` RX,
  `[8]` `h2b`, `[9]` `b2h`, `[11:10]` DMA cfg error).
- Consequently, whole-chip RTC admission (`v02/compiler/rtc_admission.py`) enforces the exact
  hardware cliff **`B_max <= 3`** (not `4`) for lossless operation.

### 3.3 Live Code-SRAM (`0x4000–0x43FF`) Access Steals 1 Fetch Slot
- Because the `512×32` VLIW code store is single-port (`host_code_en` preempts `if_can_fetch`),
  any live Host SPI read or write to `0x4000..0x43FF` while threads are running steals **1 clock**
  from the barrel `IF` stage per 16-bit bus access (`2` clocks per 32-bit VLIW word on `[0]`;
  `4`-clock slip on `1/4` phases / `1.0` mean on `[0,1,2,3]`; verified in
  [`concurrency_admission_curves_v041.json`](../v02/verif/results/concurrency_admission_curves_v041.json)).
- **Software enforcement:** `rp2350_loader.py:load_vliw_program()` refuses live IMEM writes
  whenever `G_CTRL[3:0] != 0` unless `force_live_reload=True` is explicitly passed. CSR, SRAM #3,
  and SRAM #4 accesses cause `0` IMEM fetch stalls.

---

## 4. RP2350 Host SPI Bandwidth Limit (`5 MHz` Default / `7.5 MHz` Max)

- **Electrical Ceiling (`MODELED`):** Because Host SPI (`ui[7:5]` / `uo[7]`) crosses the 2-FF
  input synchronizers (`33.3–50.0 ns`) and Tiny Tapeout mux/pad round-trip (`~10 ns`), the hard
  operating ceiling is **`≤ 7.5 MHz` (`clk/8`)**, with **`5 MHz` (`4–6 MHz` recommended)** as
  the conservative board default (`100 ns` half-SCK leaving `≥ 40 ns` setup margin).
- **Framed Sustained Service Rate (`H3`):** Modeling exact Host SPI Mode 0 CSR framing overhead
  (`1` cmd byte + `2` addr bytes + `1` dummy byte + `2` CS framing SCK cycles + `4`-clk bus
  contention overhead = `604` system clocks/word at `5 MHz`, `404` clocks/word at `7.5 MHz`),
  sustained single-word FIFO service is:
  - **`5.0 MHz` default (`--host-spi-hz 5000000`):** **`~99.3 kw/s`** (`99,337.7` 16-bit words/s;
    `~1.59 Mbps` raw payload).
  - **`7.5 MHz` documented max (`--host-spi-hz 7500000`):** **`~148.5 kw/s`** (`148,514.9`
    16-bit words/s; `~2.38 Mbps` raw payload).
- **Honest RTC Rejection:** DMA-less streaming protocols whose FIFO arrival rate exceeds the
  framed Host SPI service curve (such as `dpll_eth_rx.bproto` at `1.250 Mw/s` and
  `spi_mode0.bproto` at `0.469 Mw/s`) are **rejected by default RTC admission** unless offloaded
  to on-chip Ext2 DMA + Byte Engine or run as finite pre-filled bursts. `rp2350_loader.py` also
  rejects images whose recorded `host_service` assumptions exceed the configured loader baud rate
  unless explicitly overridden (`allow_host_spi_override=True`).
- **RP2350 Pin-Mux Note:** On the Tiny Tapeout Demo Board v3, `ui[7]=SCK` maps to `GPIO 24`,
  which cannot attach to a hardware SPI SCK peripheral on RP2350; stock MicroPython `SoftSPI`
  runs slower than its nominal `baudrate` argument (an RP2350 PIO SPI program is required for full
  sustained `5 MHz` throughput).

---

## 5. Hardware/Software Contracts & Lockstep Twin Common-Mode Blind Spots

### 5.1 Lockstep Twins Common-Mode Blind Spots & Launch Contract (`H10`, `H11`)
- Software-configured Hardware Lockstep Twins (`v02/sw/lockstep_twins.py`,
  `--lockstep-twins`) pair `T0` + `T1` on an alternating `[0, 1, 0, 1]` wheel with a `60 MHz`
  `Pin-CLC 0` XOR comparator and `TCAM` 1-clock Hi-Z release.
- **Proven Detection Scope:** In the `1,200`-bit-flip live RTL campaign
  ([`lockstep_twins_v041.json`](../v02/verif/results/lockstep_twins_v041.json)), twins catch
  **`228/228` (`100.0%`)** twin-domain wire faults (`4–6` clks / `83–100 ns` Hi-Z release, `0`
  silent corruptions) and **`15/15`** shared-pipeline SEUs via 1-clock barrel staggering
  (`94/125` shared-domain faults caught overall).
- **Explicit Common-Mode Blind Spots:** Twin agreement cannot detect faults that affect both
  threads identically or bypass the comparator (`38` explicitly reported common-mode blind spots
  in `lockstep_twins_v041.json`): global `clk`/`rst_n`/power glitches, shared `TDM_CFG`/wheel
  corruption affecting both twins equally, faults inside `Pin-CLC 0` / `TCAM` comparator/release
  logic itself, or identical external pad/board-level shorts.
- **Phase-Locked Serialized Launch (`H11`):** Serialized JSON twin images encode
  `metadata["launch_strategy"] = "lockstep_twins_phase_locked"` so `rp2350_loader.py` executes
  wheel disable (`TDM_CFG.wheel_en=0`), simultaneous thread start, CLC/TCAM/LA arming, and final
  wheel enable (resetting `wheel_idx=0` for exact 1-clock stagger). Generic launch paths refuse
  `lockstep_twins_phase_locked` images rather than starting twins out of phase.

### 5.2 DMA Transactional Ownership Through `HOLD` / `UNDO` / `RESUME` (`M17`)
- Hardware rejects a fresh DMA `START` or XBAR kick colliding on `(tid, dir)` with an active or
  XBAR-armed peer channel (`CSR_FIFO_DROP_STAT[11:10]`). However, a channel parked in a
  checkpointed state (`txn_held=1`, `dma_busy=0`, `dma_armed_xbar=0`) is neither busy nor armed,
  and `TXN_RESUME` bypasses `fresh_start`.
- **Software enforcement:** `rp2350_loader.py` tracks reserved `(tid, direction)` ownership across
  `HOLD` and `UNDO`, validates live peer and `pair_mode` state on `RESUME` and `UNDO|RESUME`, and
  requires explicit `TXN_KEEP` or `ABORT` before reassigning `(tid, direction)`.
- **Formal scope note:** `v02/formal/ext2_dma_v033_props.sv` constrains `HOLD=KEEP=UNDO=RESUME=0`
  to prove uninterrupted burst conservation and arbiter fairness unboundedly; transactional
  rollback/resume behavior is verified via dedicated RTL/cocotb and hostile fuzzer suites.

### 5.3 Hot-Reload Open-Drain Protection Ordering (`M3`) & Atomic Timer Discipline
- **Hot-Reload OD Ordering (`M3`):** Stopping a thread clears `t_running`, but lane output/enable
  registers persist until reset or reprogrammed. Clearing `CSR_PIN_OD_MASK` before disconnecting
  stale `PINSEL` routes could transiently expose a push-pull HIGH drive. `rp2350_loader.py`
  therefore disconnects stale `PINSEL[0..13]` *while the existing `CSR_PIN_OD_MASK` remains
  active*, clears stale thread state, writes the replacement `CSR_PIN_OD_MASK`, preloads
  `T_LANECFG`, and only then reconnects `PINSEL`.
- **Atomic `TMR_LO`/`TCAP_LO` Single-Word Read Rule:** Host SPI speculative burst read-ahead does
  not assert `csr_re` on words `1..N`, so bursting across `TMR_LO` (`0x80B8`) leaves
  `tmr_snap_valid` set. Always read `TMR_LO`/`TMR_HI` and `TCAP_LO`/`TCAP_HI` via single-word
  transactions (`BraavosV02Loader.read_timer24()` / `read_tcap24()`), with only one active reader
  (Host SPI or Byte Engine, never interleaved concurrently).
- **Synchronous `rst_n`:** Requires `≥ 2` rising `clk` edges low (recommend `≥ 16` clocks low
  and `≥ 16` clocks high before the first `CS_n` fall).

---

## 6. Compiler, Physical Staging & Benchmark Scope Disclosures

- **Default Rate Tolerance (`±2%`) vs. Per-Edge Guarantees:** Default `.bproto` compilation
  verifies average frame-level rate tolerance (`±2%`) across `at_rate` regions rather than
  zero-jitter per-edge placement; use `--strict-rate-tol`, `--superopt`, `--abs-edge`, or
  `--uart-abs-edge` for tighter edge contracts. Bare `wait`/`delay` loops outside `at_rate` are
  not timing-certified and are counted explicitly in `checked_properties.unchecked_wait_delay_loops`.
- **Experimental 3-SRAM Floorplan (`M4`):** `v02/physical/config_3sram.json` omits
  `u_la_fuzz.u_la_sram` while frozen production RTL instantiates all 4 SRAM macros. `stage_tapeout.py`
  blocks `--mode 3sram` unless `--experimental-allow-subset` is explicitly passed; never use
  3-SRAM for production tapeout sign-off.
- **Physical Summary `INCOMPLETE` Semantics (`M6`):** `v02/physical/parse_librelane_summary.py`
  reports `INCOMPLETE` (never `PASS`) whenever mandatory 3-corner timing, IR-drop, DRC, LVS, or
  antenna fields are absent or null.
- **Frozen Legacy Files in `src/`:** Three unused `v0.1` files (`src/project.v`,
  `src/braavos_bit_engine.v`, `src/braavos_store.v`) remain in `src/` solely to preserve the
  frozen silicon directory state; they are excluded from `info.yaml` `source_files` and audited
  as inactive by `v02/verif/check_source_manifest.py`.
- **Sign-Off & Demo Scope Footnotes:**
  - `104/104` Magic `obsm4-metal4` overlap markers lie strictly inside the 4 IHP SRAM macro
    bounding boxes (`0` outside; merged-GDS KLayout DRC = `0/0/0`, Netgen LVS = `0`).
  - Step-21 `GeneratePDN` counts occur before Step-22 `Project.ExtendPowerStripes`; Step-60
    `Project.IRDropReport` proves 100% `VPWR`/`VGND` connectivity (`0.272 mV` worst static drop).
  - `ena` is intentionally tied unused (`PASS_UNUSED`).
  - The HFT Risk Gate & Bridge is a framed digital-pin UART→SPI risk filter with HW CRC-32 and
    TCAM kill-switch, **not** a 10GbE / TCP / MoldUDP64 exchange NIC.
  - CRC-Checked Autonomous Driver Boot is a constant-time wire/storage integrity check (HW
    CRC-32), **not** a cryptographic signature or MAC.
  - 4 of 59 `sigrok-cli` suite protocols (DALI 25×, IR-NEC 75×, IR-RC5 50×, Wiegand 25×) run
    with integer prescaler scaling in RTL simulation for wall-clock speed (`55/59` run `1×`
    unscaled real-time; all 4 compile `1×` cleanly).
