# Transparent AI Usage & Verification Independence Disclosure

The [Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/)
explicitly invites open discussion of AI-assisted chip design and verification methodologies.
This document discloses exactly how AI tools were used on **BRAAVOS `v0.4.1` (frozen silicon `734b7c4`, tag `v0.4.1-silicon`, CI `53101752250` — `53/53` strict sign-off PASS)**, what human engineering decisions governed the project,
and—most importantly—the concrete technical defenses we built against **AI-shared blind spots**
(the "grading your own homework" failure mode).

---

## 1. AI Assistant Families & Where Assistance Was Used

Development and verification used **Google Gemini / Antigravity coding agents** as primary
high-throughput engineering collaborators under human architectural direction, paired with
**independent LLM code-review and adversarial audit passes** (separate-context reasoning/review
agents) to critique RTL invariants, compiler edge cases, physical sign-off reports, and
documentation claims before acceptance:

| Subsystem | Role of AI Assistance (Gemini / Antigravity Agents & LLM Code Reviewers) |
|---|---|
| **Architecture & RTL (`v02/rtl/`)** | Prototyping and iterating Verilog-2005 implementations of the 4-stage (`IF -> ID -> EX -> WB`) 4-context barrel VLIW core, 60 MHz Pin-CLC/TCAM front-end, post-mux `CSR_PIN_OD_MASK` clamp, RLE logic analyzer/glitch fuzzer, fractional PI-DPLLs, Ext1/Ext2/Ext3 extensions, and `braavos_pair` comparator; generating ISA/CSR definitions from `v02/spec/isa_spec.py`. |
| **Compiler & Static Analysis (`v02/compiler/`, `v02/sw/`)** | Drafting and refining the 5-pass `.bproto` VLIW compiler, branch-and-bound `L ≤ 8` TDM wheel synthesizer, Dual-Bound `d_max` timing verifier, Real-Time Calculus (RTC) admission engine, waveform classifier, fast parallel solver, Lockstep Twins wrapper, and RP2350 SPI host loader. |
| **Physical Scripts (`v02/physical/`)** | Auditing v0.1 single-SRAM PDN scripts for multi-SRAM corridors (`odb_stripes.py`, `irdrop_lef.py`), adding surgical post-resizer SRAM input buffering (`odb_buffer_sram_inputs.py`), writing floorplan geometry validators, and parsing LibreLane/OpenSTA sign-off logs. |
| **Verification Harnesses (`v02/test/`, `v02/verif/`)** | Writing cocotb protocol testbenches, constrained-random differential fuzzers (incl. `.bproto` -> live-RTL independent interpreter), Yosys MiniSAT / SymbiYosys / Z3 SMT harnesses, routed `RTL === GL` equivalence, 100% full-interconnect 3-corner SDF, mutation runners, external-decoder pipelines, and release sign-off audit scripts. |
| **Adversarial Review & Documentation (`README.md`, `docs/`, `v02/docs/`)** | Running independent LLM code-review and claim-audit passes against raw EDA logs/JSONs, drafting technical specifications, synthesizing verification metrics from JSON/CSV artifacts, and cross-checking claims against CI logs. |

---

## 2. Human Direction, Architectural Ownership, and Iteration

AI tools did not run unattended toward unchecked outputs; human engineering direction governed
every major boundary and acceptance decision:

- **Architectural Trade-Offs:** Selecting the 8×4 `4× 512×16` IHP SRAM + 4-stage (`IF -> ID -> EX -> WB`) 4-context barrel VLIW +
  60 MHz Pin-CLC/TCAM architecture over multi-core or latch-backed alternatives, enforcing a
  strictly latch-free synchronous clock domain (zero analog delay cells), and explicitly accepting
  the `16.67 ns` single-edge clock grid (hence targeting USB 1.1 Low-Speed rather than Full-Speed).
- **Silicon Freeze Discipline:** Freezing RTL at commit `734b7c4` (`v0.4.1-silicon`) once official Tiny Tapeout
  Cloud CI (`LibreLane 3.1.0`, `sg13cmos5l`, Run `53101752250`) achieved **`53/53` strict sign-off PASS** with 3-corner 60 MHz timing closure, `0/0/0` SRAM `.lib` slew, `0/0/0` max-fanout, `10/10` precheck, `0` KLayout DRC/LVS/Antenna, and `8/8` post-layout GL sim—and enforcing empty diffs across all 12 RTL/config/plugin identity paths thereafter.
- **Failure-Driven Triage:** Reviewing failed LibreLane PnR runs (Runs 1–3 → Run 4 → Cloud CI
  `52161333861` / `52182769925`), investigating formal counterexamples and fuzzer failures, and
  insisting that every real physical or RTL caveat (`48/9/1` max-slew incl. 5 SRAM pins,
  `104` Magic `obsm4` overlaps, synchronous `rst_n` 2-clock requirement, Ext2 DMA static CH0
  priority) be disclosed openly rather than glossed over.

---

## 3. Defending Against AI-Shared Blind Spots ("Grading Your Own Homework")

The primary risk of AI-assisted ASIC verification is **correlated error**: if the same model
family writes both the RTL (or compiler) and its testbench, both can silently share the same
protocol misinterpretation, timing assumption, or vacuous assertion.

We engineered **six independent layers of oracle diversity** specifically to break that correlation:

### 3.1 Off-the-Shelf External Protocol Decoders (`sigrok-cli` & `tshark`)
- **Why this defeats blind spots:** `sigrok-cli 0.7.2` (`libsigrokdecode`) and `tshark 4.2.2`
  (Wireshark) were written independently over decades by external open-source communities and
  share zero code or assumptions with our RTL or testbenches.
- **Evidence (`v02/verif/results/external_decoders_v034.json`):** **`12/12` PASS** on live VCD
  pin waveforms emitted by frozen `5c15dbb` RTL—`7/7` positive protocol captures (UART 1.5 Mbps,
  SPI Modes 0 & 3, I2C open-drain, CAN 2.0A 1 Mbps w/ 5 stuff bits & CRC-15, USB 1.1 LS 1.5 Mbps
  NRZI + CRC-16, and 10BASE-T Ethernet IPv4/UDP with full FCS/IP/UDP checksum validation) plus
  **`5/5` negative fault-injection controls** proving the decoders catch single-bit flips,
  15% baud skew, wrong SPI CPHA phase, dropped I2C ACK, corrupted USB CRC-16, and corrupted
  Ethernet FCS.

### 3.2 Independent Third-Party MIT Verilog IP Cores on Gate-Level Netlists
- **Why this defeats blind spots:** Rather than testing BRAAVOS only against our own Python
  protocol checkers, BRAAVOS communicates pin-to-pin with independent open-source Verilog RTL
  implementations (`alexforencich/verilog-uart`, `verilog-i2c`, `verilog-ethernet`, and
  `nandland/spi-master`).
- **Evidence (`v02/verif/interop_gl_results.json`):** **`5/5` PASS on RTL AND `5/5` PASS on the
  flattened gate-level netlist** (`4,309/4,309` flops randomized, `0` internal RTL probes).

### 3.3 Mathematical Formal Proofs & Independent Solvers
- **Why this defeats blind spots:** SAT/SMT solvers (`MiniSAT`, `Z3`) exhaustively search for
  counterexamples across all symbolic inputs and reachable states without relying on human- or
  AI-chosen test vectors.
- **Evidence:**
  - **`13/13` Formal `RTL === Gate-Level` Equivalence (`equiv_induct`):** `9,405/9,405` `$equiv`
    cells proven (`0` unproven) across 12 submodules and the flattened top module.
  - **`47` Yosys MiniSAT Proofs Q.E.D. + `1` Intentional CEX Witness:** `38` core safety proofs
    across all 11 RTL blocks (incl. unmasked `formal_v02_od_safety.v` `proof1c`/`proof1e` Q.E.D.) +
    `proof1d` exact Cycle-6 CEX witness (paired with `3/3` compiler `PinSafetyError` static guards)
    + `9` thread non-interference proofs (`0` unexpected counterexamples).
  - **`4/4` Unbounded Z3 Temporal k-Induction Proofs:** Proved `v0.3.3` Ext2 DMA fairness,
    mutual exclusion, conservation, and zero-HOLB—and *caught* two real frozen-RTL edge behaviors
    (`FINDING-1`, `FINDING-2`, documented in `docs/EVIDENCE_LEDGER.md`).
  - **`1,352/1,352` Alive2-Style Z3 QF_BV Timed Translation Validation (`K = 48..64`):** Proved
    compiler scheduling and peephole transformations preserve cycle-exact semantics (with `6/6`
    negative controls caught SAT).

### 3.4 Verification-of-Verification (Mutation Testing & Negative Self-Tests)
- **Why this defeats blind spots:** A passing test suite proves nothing if it cannot detect bugs.
  We inject real bugs into our RTL, compiler, CDC checker, and formal harnesses and require the
  verification suite to fail.
- **Evidence:**
  - **RTL Mutation Testing (`v02/verif/mutation_v02_results.json`):** **`86/86` (`100.0%`)**
    mutants killed across all 8 v0.2/v0.3 RTL modules (`0` survivors).
  - **Compiler Mutation Testing (`v02/verif/mutation_compiler_results.json`):** **`30/30` (`100.0%`)**
    mutants killed across all 5 compiler passes + v2 features (`0` survivors).
  - **Structural CDC Negative Self-Tests (`v02/verif/results/cdc_audit_v034.json`):** **`3/3`**
    injected CDC bugs (`comb_before_s1`, `bypass_from_s1`, `single_ff_only`) caught on top of
    verifying `16/16` data pins pure 2-FF on both RTL and the 91k-inst routed CI GL netlist.
  - **Formal Non-Vacuity Auditing (`v02/verif/results/formal_nonvacuity.json`):** **`10/10`
    (`100.0%`)** planted RTL/compiler/RTC invariants (`M01`–`M10`) caught in an isolated sandbox
    across Yosys MiniSAT, Thread Isolation BMC, `yosys-smtbmc`/Z3 k-induction, Z3 QF_BV timed TV,
    and RTC/CRC-mutex verification (`0` repo RTL edits).

### 3.5 Cryptographic Physical Sign-Off Auditing
- **Why this defeats blind spots:** Prose summaries drift from actual EDA logs.
  `v02/verif/signoff_audit.py` programmatically verifies SHA-256 digests of frozen `5c15dbb` RTL
  files against official Tiny Tapeout Cloud CI deliverables (`52182769925`), checks `49/49`
  strict sign-off thresholds directly from `metrics.csv` / JUnit XML / KLayout DRC XMLs, and
  extracts raw violator pin names from OpenSTA `checks.rpt` and Magic `feedback.txt`.

### 3.6 Real Bugs Discovered & Disclosed (Proof Our Verification Bites)
If our verification were rubber-stamping AI output, it would report clean 100% sweeps on the
first try. Instead, our independent tools repeatedly found real defects that drove concrete fixes
or honest disclosures:
- **26 real compiler bugs** caught and fixed across differential fuzzing (Waves 6–9) and Z3 SMT
  translation validation (Wave 13).
- **Hot-restart pipeline squash & Manchester DPLL window bugs** (`da1cd70`) caught by Wave 11C
  corner-case chaos (`v02/verif/edge_case_chaos_results.json`).
- **Ext2 DMA CH0-vs-CH1 starvation & abort-IRQ edge cases** (`FINDING-1`, `FINDING-2`) caught by
  unbounded Z3 k-induction on frozen `v0.3.3` RTL.
- **5 slow SRAM input slew pins & 1 slow stdcell net (`1.582 ns`)** surfaced by forensic
  inspection of CI Run `52182769925` STA reports—disclosed explicitly in [`docs/EVIDENCE_LEDGER.md`](EVIDENCE_LEDGER.md)
  and [`docs/PHYSICAL_TIMING_AND_PMODS.md`](PHYSICAL_TIMING_AND_PMODS.md) rather than buried.
