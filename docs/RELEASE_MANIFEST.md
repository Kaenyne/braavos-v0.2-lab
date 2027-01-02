# BRAAVOS v0.4.1 — Authoritative Silicon Release Manifest

> **Single-Release Provenance:** Every physical timing figure, SRAM-pin slew audit, full-interconnect SDF delay, routed equivalence receipt, and deliverable SHA-256 below is bound programmatically to **one single passing Cloud CI GDS build** ([Run 53101752250](https://github.com/Kaenyne/braavos-v0.2-lab/actions/runs/53101752250)) built from frozen silicon commit `734b7c45bb6913c10018d6523ed5374cde5020d2`.

## 1. Release Identity & Hard Sign-Off Verdict

| Field | Value |
|---|---|
| Release Tag | `v0.4.1` |
| Release Tag Commit | `95842acbd6b976ba2055622b2f130f46b5f7f944` |
| Frozen Silicon Commit (`v0.4.1-silicon`) | `734b7c45bb6913c10018d6523ed5374cde5020d2` |
| Software Source Revision (`c70a22b554982e719a064efea91d85d509870a97`) | `c70a22b554982e719a064efea91d85d509870a97` |
| Original Cloud CI GDS Run | [53101752250](https://github.com/Kaenyne/braavos-v0.2-lab/actions/runs/53101752250) |
| Reverification Cloud CI GDS Run | [53217822005](https://github.com/Kaenyne/braavos-v0.2-lab/actions/runs/53217822005) |
| `signoff_audit.py --mode release` Verdict | **PASS** (`53/53` strict metric gates) |
| Frozen RTL + Config + Plugin Diff Empty | `True` |
| `v02/rtl/* == src/*` Byte-for-Byte Parity | `True` |
| Tiny Tapeout Precheck | `10/10` exact names, `0` skips, `0` KLayout DRC items |
| Hosted Gate-Level PDK Sim (`GATES=yes`) | `8/8` exact names, `0` skips |
| SRAM Macro Pin `.lib` Slew Violations (All 3 Corners) | **0** (`0 / 0 / 0` slow / typ / fast — HARD GATE) |
| Routing DRC / LVS / Antenna / Max-Cap / Max-Fanout | `0 / 0 / 0 / 0 / 0` |
| Utilization / Stdcells / Sequential FFs / Typ Power | `69.92%` / `46,294` / `4,334` (`0` latches) / `22.70 mW` |

## 2. Extracted 3-Corner STA & SRAM Slew Sign-Off (`60 MHz` / `16.667 ns`, Unmodified Official `base.sdc`)

| Corner | Setup Worst Slack (ns) | Hold Worst Slack (ns) | Internal Corner Fmax (MHz) | SRAM `.lib` Slew Vios | Stdcell 0.75 ns Target Advisories |
|---|---:|---:|---:|---:|---:|
| `nom_slow_1p08V_125C` | `+1.167` | `+0.611` | `64.52` | **0** | `49` |
| `nom_typ_1p20V_25C` | `+6.742` | `+0.305` | `100.75` | **0** | `3` |
| `nom_fast_1p32V_m40C` | `+9.685` | `+0.109` | `150.34` | **0** | `0` |

*Note: Internal Fmax reflects on-die STA at `60 MHz` constraints and is **not** a board-level external pin speed rating; see [`docs/PHYSICAL_TIMING_AND_PMODS.md`](PHYSICAL_TIMING_AND_PMODS.md) for extracted/modeled/unmeasured pad, RP2350 SPI, and oscillator envelopes.*

## 3. Post-Layout Silicon Verification Receipts (Bound to This Exact GDS Run)

| Campaign | Verdict / Result | Receipt |
|---|---|---|
| **100% Full-Interconnect + True Per-Bit SRAM 3-Corner SDF** | **PASS** — `93,446/93,446` (`100.0%`) interconnects, `0` SDF/VPI errors, `64` per-bit `A_DOUT[0..15]` SDF arcs annotated, 125 MHz overclock negative control `0` pass (`960` X-leaks) | [`gl_sdf_full_interconnect_v041.json`](../v02/verif/results/gl_sdf_full_interconnect_v041.json) |
| **True Routed Netlist `RTL === GL` Formal Equivalence (`equiv_induct`)** | **ROUTED PDK GL EQUIVALENT** (`mode=routed_pdk_gl`, `4,433` `$equiv` proven / `0` unproven, routed `.nl.v` SHA-256 `50dd27728e93e02f...`) | [`equiv_gl_routed_v041.json`](../v02/verif/formal/equiv_gl_routed_v041.json) |
| **Routed Post-Layout Structural 2-FF CDC Audit** | **PASS** (`16/16` pure 2-FF synchronized data inputs, `0` failures, routed `.nl.v` SHA-256 `50dd27728e93e02f...`) | [`cdc_audit_gl_v041.json`](../v02/verif/results/cdc_audit_gl_v041.json) |
| **AETHER-16 Blind Stateful Bidirectional Ablation (`0` Host SPI, 2 Concurrent Background Protocols)** | **PASS** — TCAM reflex `50.0 ns` vs `1666.7 ns` worst without (**33.33× worst-case**); HW CRC+DMA BE turnaround `6.20 µs` vs `28.64 µs` (**4.62×**) | [`blind_stateful_ablation_v041.json`](../v02/verif/results/blind_stateful_ablation_v041.json) |
| **Whole-Chip Hostile + Niche-Edge RTL Fuzzing (`Cat1–Cat10`)** | `380/380` hostile + `160/160` niche-edge = **`540/540` PASS** | [`v04_wholechip_hostile_results.json`](../v02/verif/results/v04_wholechip_hostile_results.json), [`v04_niche_edge_fuzzer.json`](../v02/verif/results/v04_niche_edge_fuzzer.json) |
| **Headline Protocol & Demo Parity (`5/5` Suites on `v0.4.1` RTL)** | `5/5` **PASS** (`59/59` `sigrok-cli --spoil`, `12/12` invented peers, `10/10` HFT, `5/5` 10BASE-T, `4/4` autonomous demos) | [`v041_a073155_suite_parity.json`](../v02/verif/results/v041_a073155_suite_parity.json) |
| **Deterministic Solo-vs-4-Way Concurrent Isolation (`40` Groups)** | Seed `sha256_le32_mod997_deterministic`, solo `16/16`, concurrent `40/40` groups (`160/160` lanes), exact solo==concurrent `40/40` groups | [`solo_vs_4way_isolation_v0312.json`](../v02/verif/results/solo_vs_4way_isolation_v0312.json) |
| **Host-Disconnected 4-Port Stateful + Overload/Recovery Trial** | **PASS** (`0` Host SPI clks across `41,704` clks, `100.0%` 4-port overlap, `0`-clk max solo==concurrent delta across `2,979` wire edges, stage2=PASS) | [`host_disconnected_4port_v041.json`](../v02/verif/results/host_disconnected_4port_v041.json) |
| **Cumulative Fractional PWM/PPM & IMEM-Steal Wheel Certificates** | **PASS** (`40/40` certified fractional schedules with `33.6×` median / `59.1×` max drift reduction; `13`-clk ADMITTED vs `12`-clk REJECTED) | [`v041_compiler_wheel_and_pwm_proof.json`](../v02/verif/results/v041_compiler_wheel_and_pwm_proof.json) |
| **Sparse-Sampling Waveform Classifier & Ambiguity Witness** | **PASS** (`155/256` solved masks + `101/256` fail-closed witnesses; live RTL `25/25` clean, `423/423` shifted+1-bit-flipped corrected, `66/66` ambiguous erased, `0` silent wrong replies) | [`waveform_classifier_v041.json`](../v02/verif/results/waveform_classifier_v041.json) |
| **Zero-Context External Programmer Blind Trial (`18` Protocols)** | **Attempt 1:** `5/18` (`6` static compiler refusals) · **Final:** **`18/18` (`100.0%`)**, `15/18` RTC admitted, **`0` silent wrong accepts** | [`v02/verif/blind_stranger_bench/results.json`](../v02/verif/blind_stranger_bench/results.json) |
| **Compiler Mutation Campaign (Real Sandbox + Live RTL Differential)** | **`30/30` KILLED (`100.0%`)** (`28` stage-1 + `2` stage-2 RTL differential kills, `0` survived) | [`mutation_compiler_v041.json`](../v02/verif/results/mutation_compiler_v041.json) |
| **Turnkey Synthesizable FPGA Physical-Peer Bench (`--sim`)** | **PASS** (`ENVIRONMENT=FPGA_BENCH`, `chip_id=0xC402`, `CSR_HW_REV=0x0401`, SPI CRC neg-control rejected=`True`, hung-I2C `9`-SCL recovery `status=0xCAFE`, `0` contention) | [`fpga_peer_bench_v041.json`](../v02/verif/results/fpga_peer_bench_v041.json) |
| **Deep Hostile SoC & Contract-Boundary Fuzzing (`Cat11–Cat16`)** | **`500/500` PASS** (`7.25M` clks, `0` X/Z, `0` OD violations; combined hostile `1,040/1,040`) | [`v041_deep_hostile_fuzzer.json`](../v02/verif/results/v041_deep_hostile_fuzzer.json) |
| **Independent `.bproto`-to-RTL Differential Fuzzer** | **`540/540` PASS** (`705` live RTL sims incl. `165` `--superopt`, `3/3` negative controls caught) | [`bproto_rtl_diff_fuzzer_v041.json`](../v02/verif/results/bproto_rtl_diff_fuzzer_v041.json) |
| **Software Lockstep Twins & 1200-Bit-Flip Campaign** | **`0` false trips** (`4,600` UART + `4,800` SPI clks); **`228/228` (100.0%)** twin wire faults released Hi-Z in `4–6` clks (`0` silent vs `118/118` unpaired; shared domain `94/125` caught, `38` common-mode blind spots) | [`lockstep_twins_v041.json`](../v02/verif/results/lockstep_twins_v041.json) |
| **Fast 4-Way Parallel Solver (`fastTri` 40-Group / 160-Lane)** | **`84/160` (`52.5%`)** (`+35` lanes / `+71.43%` vs baseline, `100.0%` admission precision, `0` false admits, `2/40` 4/4 groups; `28` DPLL + `13` Pin-CLC + `9` `WAIT_60` wins) | [`fasttri_v041_upgrade.json`](../v02/verif/results/fasttri_v041_upgrade.json) |

## 4. Deliverable SHA-256 Manifest

| Deliverable | SHA-256 |
|---|---|
| `sdf/fast/tt_um_lucasew0_braavos_v02__nom_fast_1p32V_m40C.sdf` | `dbea875159f33cd4d7987fe8ac4746ff3f3f879bd11c04a46ef9100735f32a43` |
| `sdf/slow/tt_um_lucasew0_braavos_v02__nom_slow_1p08V_125C.sdf` | `b3cca50fee3be7fcc3accf36e10a534a06f055f0b7a0d0452ddff37e588ffc1c` |
| `sdf/typ/tt_um_lucasew0_braavos_v02__nom_typ_1p20V_25C.sdf` | `4b97c371f46f7229804984b95685facb4eddb9b80df288c35fe10696df08a8d8` |
| `tt_submission/commit_id.json` | `c59f426433c5eac2cda1271447ebccf3838cbf7658ecab238ea3923466979dd2` |
| `tt_submission/pdk.json` | `971fb275511dff2f0b016e85a2a16ffd582251774f7fd24c9f81f94adf9b02e1` |
| `tt_submission/resolved.json` | `7e9a894478a23926828f7cee750a4648c220ef2a78df9123f096a88fc4ea008a` |
| `tt_submission/stats/metrics.csv` | `6609ea3870a625acd964a56c70238e1543a7d877e274bdae0f0f3c4aadd7be9c` |
| `tt_submission/stats/synthesis-stats.txt` | `ca0c73bf957a3d2e4dfd683b1e7ee9c58d838202917276e5b409ef414422cbfa` |
| `tt_submission/tt_um_lucasew0_braavos_v02.gds` | `725ec34e9f8bfc5816ae27b3ef43447edf78561746afa0a30b76982066d43674` |
| `tt_submission/tt_um_lucasew0_braavos_v02.lef` | `0d30b4fb2f0517d401775a6ec0e33e4fcdaf3ce49bbb09ab23b4e99d689b6eda` |
| `tt_submission/tt_um_lucasew0_braavos_v02.nom.spef` | `8c0520a92d50ba81da040a84a44fbe15eff73b5116859123bcbe7ebfe452c42e` |
| `tt_submission/tt_um_lucasew0_braavos_v02.oas` | `c0a6b6600e2f7c151f26963c689204d9f87dc62bad35aaada56b648b97e51c15` |
| `tt_submission/tt_um_lucasew0_braavos_v02.v` | `50dd27728e93e02fce547de89e0375aa22f56968e1d969aa295949c23ef49fe7` |

## 5. Explicit Verification Scope, Assumptions & Hardware Limits

- **Clock grid & pin I/O:** Single-edge `60 MHz` (`16.667 ns`) latch-free synchronous clock (`0` latches, `0` `negedge clk`, `0` DDR pins). Sub-cycle edge placement `< 16.67 ns` is not supported.
- **Hardware resources:** 4 hardware threads (128 VLIW words/thread in dual `512×16` SRAM), 2 fractional PI-DPLLs (`[-4.0%, +4.25%]`), 4× 4-word TX/RX FIFOs (`push` rejected when full even with simultaneous `pop`, now flagged in sticky W1C `CSR_FIFO_DROP_STAT = 0x80F8`), 16-bit Byte Engine + 512×16 SRAM, 6-rule TCAM, 4× 4-LUT Pin-CLCs.
- **Equivalence & SDF boundaries:** `equiv_induct` black-boxes the 4 IHP SRAM macros (verified separately by behavioral/per-bit-SDF/boundary tests). `test_gl_sdf_full_interconnect.py` annotates 100% of extracted interconnects and per-bit `A_DOUT[0..15]` IOPATHs while OpenSTA (`*-openroad-stapostpnr`) remains authoritative for setup/hold checks.
- **Physical silicon status:** Tapeout submission targeting Tiny Tapeout `ttihp27a` (IHP SG13CMOS5L); no fabricated die has returned yet. Turnkey synthesizable FPGA physical-peer kit lives in [`v02/fpga/`](../v02/fpga/).
