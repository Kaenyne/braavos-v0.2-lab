# BRAAVOS — Project History & Release Chronology

> **Document Purpose (`D1` / `D2`):** This document preserves the chronological engineering
> history of BRAAVOS from the `v0.1` baseline through frozen `v0.4.1` silicon and subsequent
> software hardening, so active documentation ([`README.md`](../README.md),
> [`architecture.md`](architecture.md), [`KNOWN_LIMITATIONS.md`](KNOWN_LIMITATIONS.md),
> [`RELEASE_MANIFEST.md`](RELEASE_MANIFEST.md)) stays concise and reviewers can clearly
> distinguish **current `v0.4.1` evidence** from **archived historical milestones**.

---

## 1. Authoritative `v0.4.1` Release Identity & Immutable Tag Policy (`H4`)

Historical Git tags are **never moved or force-pushed** once published. Because software
hardening, compiler/loader fixes, and verification audits continued after the `v0.4.1` silicon
freeze with **zero changes to the 12 frozen silicon paths**, four distinct identifiers exist and
must always be read separately:

| Identifier | Value | Exact Meaning |
|---|---|---|
| **Frozen Silicon Tag & Commit** | `v0.4.1-silicon` → `734b7c45bb6913c10018d6523ed5374cde5020d2` (`734b7c4`) | Immutable RTL, `info.yaml`, `src/config.json`, `test/Makefile`, ISA/CSR defs, and LibreLane PDN/slew-repair scripts frozen for Tiny Tapeout `ttihp27a`. |
| **Original Cloud CI GDS Run** | [`53101752250`](https://github.com/Kaenyne/braavos-v0.2-lab/actions/runs/53101752250) | Authoritative GDS, Precheck (`10/10`), Hosted GL (`8/8`), 3-corner STA (`+1.167 ns` slow / `+0.109 ns` fast hold, `0/0/0` SRAM `.lib` slew, `0/0/0` max-fanout), and **`53/53` strict sign-off PASS** bound to `734b7c4`. |
| **Initial `v0.4.1` Release Tag** | `v0.4.1` → `95842acbd6b976ba2055622b2f130f46b5f7f944` (`95842ac`) | Historical release tag created on 2027-01-01 promoting the `734b7c4` silicon sign-off, 100% full-interconnect SDF, routed `RTL === GL` equivalence, and initial `v0.4.1` verification receipts. Kept immutable for provenance. |
| **Post-Release Software Hardening & GDS Reverification** | Reverification GDS Run [`53217822005`](https://github.com/Kaenyne/braavos-v0.2-lab/actions/runs/53217822005) on `6b52869f3311d8f3429afc97b9c184eb51297693` (`6b52869`, 4/4 workflows green) + subsequent Phase 1/2/3 software hardening on `main` | Zero-RTL-diff software/compiler/loader/manifest/CI hardening after the initial `v0.4.1` tag: confirms all 12 frozen silicon paths remain byte-for-byte identical to `734b7c4` (`git diff 734b7c4 HEAD -- <12 frozen paths>` is empty). |

---

## 2. Chronological Release Milestones (`v0.1` → `v0.4.1`)

| Milestone / Tag | Commit | Date (UTC) | Key Architectural, Physical & Verification Advances | Evidence Status |
|---|---|---|---|---|
| **`v0.1-baseline`** | `a477263` | 2026-12-23 | Original single-SRAM (`512×16`) bit-engine + byte-engine prototype (`src/project.v`, `src/braavos_bit_engine.v`, `src/braavos_store.v`). Established 60 MHz baseline (`38` CMOS / `77` NAND LTP depth) and motivated the v0.2 multi-thread VLIW redesign. | Archived baseline (branch `v0.1-baseline`) |
| **`v0.2.0-alpha.1` → `v0.2.0-rc.2`** | `31fd29c` → `8f177d0` | 2026-12-25 | Introduced the 4-context 32-bit VLIW barrel core, `L ≤ 8` TDM wheel, `60 MHz` pin crossbar + 4× Pin-CLC + 6-rule TCAM, 4× IHP `512×16` SRAM 2-corridor floorplan (`0.000 µm` site/PDN alignment), RLE LA/fuzzer, plain-text assembler, zero Verilator/Icarus lint warnings, and initial 12/12 formal SAT + 40/40 mutation suites. | Historical milestone |
| **`v0.3.0-alpha.1` → `v0.3.0-rc.1`** | `8048af1` → `9c36d82` | 2026-12-26 | Integrated 2× fractional PI-DPLLs (`braavos_v02_dpll.v`), Ext 1 glitch filter, Ext 2 `4×4` event crossbar + dual-ch DMA, Ext 3 TCAM auto-fuzzer, `braavos_pair` lockstep comparator, and the 5-pass `.bproto` v2 compiler. Added architectural `FLOW_RPT` commit-rollback, Dual-Bound `d_max` schedulability frontier, MIT Verilog IP interop (`5/5` RTL + GL), `37/37` formal SAT, `13/13` Yosys `RTL === GL`, `86/86` RTL + `30/30` compiler mutants, and LibreLane 3.1.0 Run 4 green local 4-SRAM sign-off (`9f7c47a`: `+0.893 ns` slow setup, `+0.035 ns` fast hold). | Historical milestone |
| **`v0.3.3` (Frozen `v0.3` Silicon)** | `5c15dbb` | 2026-12-27 | Upgraded Ext 2 DMA to ready-channel `TX+BANK+TURN` arbitration (`+0` LTP). First official Tiny Tapeout Cloud CI green sign-offs (`52161333861`, `52182769925`, and 4/4-green `52387186455` after GitHub Pages viewer enablement): `+1.239 ns` slow setup (`64.82 MHz`), `+0.116 ns` fast hold, `0` DRC/LVS/Antenna, `10/10` precheck, `8/8` hosted GL. Disclosed `5` slow SRAM `.lib` slew violations (`u_be_sram/A_DIN[10]` `0.936 ns`), same-cycle W1C races (`C12`), and raw override CSR OD contract (`C13`). | Superseded silicon baseline (archived on branch `v0.3-frozen`) |
| **`v0.3.4` → `v0.3.14` (Zero-RTL SW & Verif Waves)** | `211fc93` → `fc6e286` | 2026-12-28 to 2026-12-29 | 11 consecutive zero-RTL-change releases on frozen `5c15dbb`: unmodified `sigrok-cli`/`tshark` external decoders (`59/59` + `--spoil` + `249/249` single-bit flips), `drand` round `6766518` blind draw (`5/5`), 16-protocol bidirectional catalog, 100% autonomous on-chip 10BASE-T ARP/ICMP responder, HFT Risk Gate & Bridge, 12-state fault diagnosis, 4 creative zero-RTL demos, `3,415`-case 5-axis adversarial compiler fuzzer (`22` SW bugs fixed), `--superopt` (`63.3% → 99.2%`), `--abs-edge` / `--adv-superopt`, 3-corner SDF GL (`41,231` cells), `10/10` formal non-vacuity, and routed GL 2-FF CDC (`16/16`). | Historical `v0.3` software/verif lineage (tag `v0.3.14`) |
| **`v0.4.0`** | `bfd2169` (tag `e724ba1`) | 2026-12-29 to 2026-12-30 | Hardware upgrade promoting safety & speed into silicon: pipelined 2-cycle Byte-Engine speculative `pc+1` prefetch + DMA-aware holdoff + clean `be_rst_req` pipe drain, transactional DMA `TXN_HOLD/KEEP/UNDO/RESUME` + `1-FF/ch` `addr_sat` + `wrap=0` clamp + conflict guards, consumer-side `txf_flush_i` priority, post-mux hardware OD clamp `CSR_PIN_OD_MASK` (`0x80F9`), sticky W1C `CSR_FIFO_DROP_STAT` (`0x80F8`), `LA_STAT[15]` wrap flag, strict `0x8000–0x81FF` CSR decode, atomic `TMR_LO`/`TCAP_LO` snapshots, and `CSR_HW_REV`. Cloud CI Run `52624177553` closed at `+1.615 ns` slow setup (`66.44 MHz`) with `2` remaining slow SRAM `.lib` slew pins (`0.789 ns`). | Superseded `v0.4.0` silicon |
| **`v0.4.1` Silicon Freeze (`v0.4.1-silicon`)** | `734b7c4` | 2027-01-01 | Added surgical post-GRT SRAM input buffering (`Project.RepairSramSlewPostGRT`, `odb_buffer_sram_inputs.py`, `repair_sram_slew_postgrt.tcl`, `buf_2` + `300 µm` HPWL fanout guard) and `CSR_HW_REV = 0x0401`. Official Cloud CI GDS Run **`53101752250`** achieved **`53/53` strict sign-off PASS**: `+1.167 ns` slow setup (`64.52 MHz`), `+0.109 ns` fast hold, **`0/0/0` SRAM `.lib` slew**, **`0/0/0` max-fanout**, `0` DRC/LVS/Antenna, `0.272 mV` static IR drop, `10/10` precheck, `8/8` hosted GL. **Silicon frozen here.** | **ACTIVE FROZEN SILICON** |
| **`v0.4.1` Initial Release Tag** | `95842ac` | 2027-01-01 | Promoted `734b7c4` (`53101752250`) sign-off, `100%` full-interconnect (`93,446/93,446`) + `64` per-bit SRAM 3-corner SDF, `4,433/4,433` routed PDK `RTL === GL` equivalence, `16/16` routed CDC, `41/41` + `9/9` formal SAT (incl. zero-assumption unbounded `CSR_PIN_OD_MASK`), `AETHER-16` ablation, 18-protocol blind programmer trial (`18/18`), 4-port host-disconnected trial, cumulative fractional PWM, and sparse-sampling waveform classifier. | Historical release tag (immutable) |
| **Post-Release Software Hardening & GDS Reverification** | `6b52869` (CI `53217822005`) → `af7d012` → `HEAD` | 2027-01-01 to 2027-01-02 | **Zero RTL/silicon edits** (all 12 frozen paths bit-identical to `734b7c4`; GDS reverification Run **`53217822005`** on `6b52869` passed 4/4 workflows). Added `540/540` `.bproto`→RTL diff fuzzer, `500/500` `Cat11–Cat16` deep boundary fuzzer (`1,040/1,040` total), `1,200`-flip Software Lockstep Twins, `fastTri` `49 → 84/160`, and comprehensive Engineering Change Register Phase 1/2/3 remediation (`af7d012`: strict `ext_csr_writes` allowlist `H1`/`H2`, realistic `5 MHz`/`7.5 MHz` framed Host SPI RTC `H3`, fail-closed manifest & slew-report auditing `H4`–`H6`, frozen-plugin isolated staging `H7`/`M4`/`M5`, waveform/wheel/twin/loader/DMA safety hardening `H8`–`H12`/`M1`–`M17`/`L1`–`L14`, and documentation/CI hygiene). | **ACTIVE SOFTWARE ON FROZEN `734b7c4` SILICON** |

---

## 3. Where Current vs. Historical Material Lives

- **Current `v0.4.1` authoritative documents:**
  - [`README.md`](../README.md) — entry point, three reproducible claims, 2-minute quickstart, and current evidence map.
  - [`docs/RELEASE_MANIFEST.md`](RELEASE_MANIFEST.md) & [`docs/RELEASE_MANIFEST.json`](RELEASE_MANIFEST.json) — machine-checked `v0.4.1` release identity, 3-corner STA, receipts, and deliverable SHA-256 digests.
  - [`docs/architecture.md`](architecture.md) — canonical `v0.4.1` hardware architecture, ISA, and CSR specification.
  - [`docs/KNOWN_LIMITATIONS.md`](KNOWN_LIMITATIONS.md) — canonical honest engineering limits and software contracts.
  - [`docs/PHYSICAL_TIMING_AND_PMODS.md`](PHYSICAL_TIMING_AND_PMODS.md) — board/pad budgets, RP2350 bring-up/reload, Pmod BOM, and sign-off forensics.
  - [`docs/EVIDENCE_LEDGER.md`](EVIDENCE_LEDGER.md) (Section 3.6) — claim-by-claim provenance ledger for `v0.4.1` (with Sections 2 and 3.1–3.5 explicitly preserving archived `v0.3.x` provenance).
  - [`v02/compiler/README.md`](../v02/compiler/README.md) — `.bproto` language, CLI/Python API, RTC Host SPI modeling, and Lockstep Twins usage.
- **Preserved historical & diagnostic references:**
  - [`CHANGELOG.md`](../CHANGELOG.md) — detailed early `v0.2`/`v0.3` development log.
  - [`v02/verif/ARCHIVED_DIAGNOSTIC_RESULTS.md`](../v02/verif/ARCHIVED_DIAGNOSTIC_RESULTS.md) — empirical cliff/boundary sweeps and diagnostic failure histories.
  - [`v02/docs/physical.md`](../v02/docs/physical.md) & [`v02/docs/verification.md`](../v02/docs/verification.md) — physical floorplan/staging guide and full `v0.2`–`v0.4.1` verification history.
  - [`docs/JANE_STREET_RUBRIC.md`](JANE_STREET_RUBRIC.md) — competition rubric mapping (current `v0.4.1` summary + preserved `v0.3.3`–`v0.3.6` baseline mapping).
