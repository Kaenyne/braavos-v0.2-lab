# BRAAVOS v0.2 VLIW Protocol Compiler (v2)

A standalone, zero-dependency Python compiler that translates declarative, timing-annotated protocol descriptions (`.bproto`) into verified BRAAVOS v0.2 unified load images: 32-bit VLIW instruction streams, exact ordered CSR write tables, synthesized TDM schedule wheels (`L <= 8`), per-thread clock dividers, lane crossbar mappings, Pin-CLC 4-input LUT truth tables, Wildcard TCAM reflex rules, hardware CRC configurations, and full Wave 5 / Wave 7 peripheral blocks (dual DPLLs, Ext 1 Pin Glitch Filter, Ext 2 Event Crossbar and Dual-Channel DMA, Ext 3 Autonomous Fault Fuzzer, and `braavos_pair` lockstep comparator).

## Architecture (Five Compiler Passes)

```
.bproto source
    |
    v
[Frontend: frontend.py]         Lexer + recursive-descent parser -> typed AST (line:col diagnostics)
    |
    +---> [Pass 5: lut_synth.py]      Boolean AST -> 16-bit Pin-CLC LUT4 + 6-rule Wildcard TCAM CSRs
    |
    v
[Pass 1: ir.py]                 Slot-balanced pin-to-lane allocator (L0..L3), open-drain safety,
    |                           Wave 5/7 peripheral CSR lowering, user counter X/Y allocation, Micro-Op IR
    v
[Pass 2: scheduler.py]          Exact L <= 8 arbitrary asymmetric TDM wheel synthesizer & T_DIV solver
    |
    v
[Pass 3: scheduler.py]          Per-block dependence-DAG VLIW packer, RPT vs X/Y lowering,
    |                           and 4-stage cross-bundle peephole optimizer
    v
[Pass 4: timing_verifier.py]    Delay-slot scheduler + static dual-bound timing, safety, and SRAM verifier
    |
    v
[Backend: backend.py]           32-bit VLIW encoding, ordered CSR write table, JSON image, RP2350 loader bundle
```

### Pass 1: Lowering, Slot-Balanced Lane Allocation, and Wave 5/7 Peripherals (`ir.py`)

Each thread is assigned hardware lanes 0 through 3 automatically from its pin usage:

- Lane 0: primary `shift_out`, differential TX+, single-ended `shift_in`, `TX_C0`/`TX_C1`/`TX_TOG`, `OE_L0_*`.
- Lane 1: differential TX-, side-set `SS_L1_*` (clock / open-drain control independent of `TX`), `OE_L1_*`.
- Lane 2: secondary `shift_in` (`RX_SAMP_L2`), differential RX+, `TX_L2_0`/`TX_L2_1`.
- Lane 3: differential RX-, side-set `SS_L3_*` (chip-select / auxiliary output).
- Remaining push-pull driven pins are balanced across `TX` (lanes 0, 2) and `SS` (lanes 1, 3) slots so independent GPIO writes pack into parallel VLIW bundles.
- Virtual read-only DPLL input pins (`<dpll>.bit`, `<dpll>.last`, `<dpll>.eof`, `<dpll>.locked` and `dpll0.*`/`dpll1.*`) map directly onto input crossbar indices 24..31 (`LANE_DPLL0_BIT..LANE_DPLL1_LOCKED`). Consecutive `wait_dpll <ch> [eof]; shift_in <ch>.bit [inv] [crc];` pairs fuse into a single atomic VLIW bundle (`FLOW_WAIT_DPLL` + `RX_SAMP` + optional `CRC_RX`).
- User `counter` declarations allocate hardware registers `X` and `Y` and reserve them in `live_regs` so compiler-generated `repeat` and `delay` loops never clobber user counters.
- Top-level `dpll`, `glitch_filter`, `event`, `dma`, `pair_compare`, and `auto_fuzzer` blocks compile into exact hardware-safe ordered CSR write sequences (`ext_csr_writes` and the complete `csr_writes` table in `CompiledProtocol`).

### Pass 2: Exact Arbitrary Asymmetric TDM Wheel Synthesizer (`scheduler.py`)

Rather than selecting only among fixed presets, `synthesize_tdm_wheel` and `solve_tdm_wheel` perform exact branch-and-bound circular wheel synthesis across all lengths `L in 1..8` (matching `TDM_CFG` / `TDM_WHEEL0` / `TDM_WHEEL1`):

- Respects per-thread `at_rate`, `oversample`, `step_rate`, `pulse`/`delay`, explicit `min_share` / `share` (`w_i / L`), and hard inter-slot gap deadlines `max_gap` / `d_max(i)`.
- Synthesizes minimum-`d_max`, minimum-jitter schedules automatically: for example, `[0, 1, 0, 2]` (50%/25%/25%), `[0, 1, 0, 2, 0, 1, 0, 3]` (50%/25%/12.5%/12.5% with 0 jitter on all four threads), and `[0, 1, 2, 0, 1, 0, 2, 1]` (37.5%/37.5%/25% achieving `d_max = (3, 3, 4)`).
- Zero-bubble uniform wheels (`[0, 1, 2, 3]` and `[0, 1, 2]`) remain preferred whenever feasible. Infeasible share sums (`sum(min_share) > 1`) or reciprocal gap sums (`sum(1/d_max) > 1`) are rejected statically with `TimingError`.

### Pass 3: Dependence-Graph VLIW Packer and Cross-Bundle Peephole Optimizer (`scheduler.py`)

Within each basic block, `build_dep_graph` constructs a directed acyclic graph of micro-op dependencies across all seven VLIW slots (`TX`, `RX`, `OE`, `SS`, `CRC`, `FLOW`, `DLY`), enforcing slot conflicts, architectural RAW/WAW/WAR hazards, verified single-cycle combinational forwarding paths, external-bus causal pin ordering, and stalling-wait safety (`FLOW_WAIT`, `FLOW_WAIT_60`, `FLOW_WAIT_DPLL`, wait-mode `FLOW_EVT`).

After scheduling, `_peephole_optimize_items` applies a 4-stage cycle-preserving optimization pass:

1. Jump-to-jump trampoline threading (outside `at_rate` and `FLOW_RPT` bodies).
2. Unreferenced internal label pruning (preserving entry and trap labels).
3. Unreachable dead-code elimination after unconditional `FLOW_JMP` / `FLOW_HALT`.
4. Cross-bundle multi-slot merging of hazard-free adjacent bundles across control-flow boundaries.

Across the 145-program differential fuzzing suite, slot-balanced lane allocation and cross-bundle peephole optimization reduce total VLIW code size from 1325 words (1.44x) to 1241 words (1.53x, -6.3%) with 145/145 bit-exact RTL matches.

### Pass 4: Exact Delay-Slot Scheduling and Static Verification (`timing_verifier.py`)

Bundle execution cycles follow the hardware barrel-core timing law `cycles(bundle) = wheel_period * (1 + div + bundle.dly)` plus exact `d_min < 3` pipeline flush penalties and circular worst-case slot spans (`worst_slots_cycles`). Static checks enforce real-time `at_rate` budgets and `d_max` edge deadlines (`TimingError`), open-drain and input-only electrical safety (`PinSafetyError`), and hardware bounds (`ResourceError`: 128 words/thread SRAM, 4 threads, 4 lanes/thread, 4 Pin-CLCs, 6 TCAM rules, 2 CRCs, 2 DPLLs, 2 DMA channels, 2 counter registers `X`/`Y`).

### Pass 5: Pin-CLC LUT4 and Wildcard TCAM Synthesis (`lut_synth.py`)

- `trigger <name> = <bool_expr> [sustain N] [edge];` compiles arbitrary 4-variable boolean expressions (with `prev(pin)` and CLC0 chaining) into 16-bit `CLC_LUT`, `CLC_IN`, and `CLC_CFG`.
- `reflex <name> on (<conds>) [state S] -> <actions>;` compiles pin, `prev(pin)`, `trigger`, and `state` conditions into 16-bit ternary `TCAM_VAL`, `TCAM_MASK`, and `TCAM_ACT`.

## `.bproto` Language Reference (v2)

```text
protocol <Name> {
    clock <num> <Hz|kHz|MHz>;
    bitrate <num> <bps|kbps|Mbps|Hz|kHz|MHz>;        // optional
    bit_time <num> <ns|us|ms>;                       // optional
    wheel = [<tid>, ...];                            // optional L in 1..8 override

    pins {
        <name>: <uio|uo|ui>[<idx>] <push_pull|open_drain|input|bidir> [init=<0|1|hiz>];
    }

    glitch_filter {                                  // Ext 1 (CSRs 0x110..0x117)
        <pin>: [bypass | maj3] [, deglitch(<2..7>)];
    }

    dpll <name> [unit=<0|1>] {                       // Clock Recovery DPLL (CSRs 0x140..0x14E)
        pin_p = <pin>; [pin_n = <pin>;] [rate = <qty>; | step = <int>;]
        [mode = nrz|manchester;] [diff = true|false;] [start = free|any|fall|carrier;]
        [kp = <0..3>;] [ki = <0..3>;] [eof_thresh = <1..15>;] [window = <0..3>;]
    }

    event <src_thread> -> <dst_thread> [action=wake|start|trap|wake_dma];   // Ext 2 (0x120..0x121)

    dma <name> [ch=<0|1>] {                          // Ext 2 Burst DMA (0x123..0x12A)
        thread = <thr>; dir = sram_to_tx|rx_to_sram; base = <0..511>; len = <1..512>;
        [sram = be|la;] [wrap = true|false;] [trigger = immediate|xbar;]
    }

    pair_compare {                                   // braavos_pair (CSR 0x150)
        [enable = true|false;] [window = <0..255 | qty>;] [threads = (<t0>, <t1>);]
    }

    auto_fuzzer {                                    // Ext 3 Auto-Fuzzer (0x130..0x134)
        triggers = <trig_or_reflex>, ...; pins = <uio_pin>, ...;
        mode = bitflip|stuck0|stuck1|clk_stretch|pulse_shorten|force_z;
        [delay = <qty>;] [width = <qty>;] [holdoff = <qty>;] [max_shots = <0..255>;]
        [match = any|all;] [la_trigger = off|on_cond|on_fault|both;] [arm = true|false;]
    }

    crc <name> = <ieee802_3|crc32|crc16_usb|crc15_can> on <tx|rx>(<thread>);
    trigger <name> = <bool_expr> [sustain <N>] [edge];
    reflex <name> on (...) [state <0..3>] -> ...;

    thread <name> [mode=<tx|rx|txrx>, bits=<N>, tx_bits=<N>, rx_bits=<N>,
                   order=<lsb|msb>, autopull, autopush, oversample=<N>,
                   step_rate=<qty>, div=<N>, min_share=<pct|frac>, max_gap=<1..8>,
                   on_trap=<trig> -> <label>] {
        <statements...>
        trap <label> { <statements...> }
    }
}
```

Thread statements include all v1 primitives plus v2 additions: `wait_dpll <ch|name> [eof];`, `emit_event;`, `wait_event;`, `counter <name> [[X|Y]] [= <0..1023>];`, `set <name> = <0..1023>;` (or `<name> = <0..1023>;`), `dec_nz(<counter>)`, `dec_jz(<counter>)`, and dynamic `repeat <counter> { ... }`.

## Live RTL Verified Protocol Suite (10 `.bproto` Specifications)

All ten example specifications in `v02/compiler/examples/` are compiled and verified live against `tt_um_lucasew0_braavos_v02` and behavioral IHP SRAM macros in `iverilog` + `cocotb` (plus an inline Ext 3 `auto_fuzzer` live RTL test):

| Protocol | SLOC | Micro-ops -> VLIW Words | Packing Ratio | Auto Wheel | Ext CSRs | Timing Error |
| --- | ---: | ---: | ---: | --- | ---: | ---: |
| `uart_fd.bproto` (115200) | 35 | 11 -> 14 | 0.79x | `[0, 1, 2, 3]` | 0 | -13.89 ns (-0.16%) |
| `uart_fd.bproto` (1.5 Mbps) | 35 | 11 -> 13 | 0.85x | `[0, 1, 2, 3]` | 0 | 0.00 ns (0.00%) |
| `spi_mode0.bproto` | 28 | 11 -> 6 | 1.83x | `[0, 1, 2, 3]` | 0 | 0.00 ns (0.00%) |
| `eth_10baset_fd.bproto` | 34 | 16 -> 8 | 2.00x | `[0, 1, 2]` | 0 | 0.00 ns (0.00%) |
| `ws2812b.bproto` | 21 | 8 -> 8 | 1.00x | `[0, 1, 2]` | 0 | 0.00 ns (0.00%) |
| `arm_swd.bproto` | 25 | 37 -> 21 | 1.76x | `[0, 1, 2, 3]` | 0 | n/a |
| `i2c_tcam_clc.bproto` | 38 | 41 -> 29 | 1.41x | `[0, 1, 2, 3]` | 0 | 0.00 ns (0.00%) |
| `dpll_eth_rx.bproto` | 34 | 6 -> 5 | 1.20x | `[0, 1, 2]` | 11 | n/a |
| `xbar_dma_bridge.bproto` | 49 | 15 -> 15 | 1.00x | `[0, 1, 2, 3]` | 8 | n/a |
| `pair_lockstep_rx.bproto` | 55 | 8 -> 8 | 1.00x | `[0, 1, 2]` | 7 | n/a |
| `asym_4thr_wheel.bproto` | 50 | 16 -> 15 | 1.07x | `[0, 1, 0, 2, 0, 1, 0, 3]` | 0 | 0.00 ns (0.00%) |

## Usage

### Command Line (`--hw-rev v0.4`, `--rtc`, and `--host-spi-hz 5000000` Enabled by Default)

```bash
# 1. Successful default v0.4 compilation + RTC resource admission + checked-properties report
python3 -m v02.compiler.cli v02/compiler/examples/arm_swd.bproto --report
python3 -m v02.compiler.cli v02/compiler/examples/uart_fd.bproto --report --json /tmp/uart_fd.json

# 2. Bounded adversarial superoptimizer & atomic validated JSON output
python3 -m v02.compiler.cli v02/compiler/examples/asym_4thr_wheel.bproto --superopt --json /tmp/asym.json

# 3. Hardware-monitored Lockstep Twins (eligible 1-thread, 1- or 2-wire uio[0..5] protocol)
#    Schedules natively on [0, 1, 0, 1], re-validates timing/pin-safety/RTC on the final twin
#    image, and encodes metadata["launch_strategy"] = "lockstep_twins_phase_locked".
python3 -m v02.compiler.cli v02/compiler/examples/ws2812b.bproto --lockstep-twins --no-rtc --report --json /tmp/ws2812b_twins.json

# 4. Optional flags:
#    --host-spi-hz HZ (default 5000000, board max 7500000), --hw-rev {v0.3,v0.4}, --no-rtc,
#    --strict-rate-tol PCT, --superopt, --adv-superopt, --abs-edge, --uart-abs-edge, --uart-4rx-dpll
```

#### Honest RTC Rejection Under RP2350 Host SPI Limits (`--host-spi-hz`)

By default, RTC admission (`--rtc`) evaluates DMA-less streaming protocols against the RP2350
Demo Board's real framed Host SPI Mode 0 service curve (`--host-spi-hz 5000000`, documented
board maximum `7500000` Hz; values above `7.5 MHz` are rejected statically). Modeling command,
2-byte address, dummy turnaround, CS framing, and bus contention overhead (`604` clocks/word at
`5 MHz`, `404` clocks/word at `7.5 MHz`), Host SPI sustains:

- **`5.0 MHz` default (`--host-spi-hz 5000000`):** **`~99.3 kw/s`** (`99,337.7` words/s)
- **`7.5 MHz` board cap (`--host-spi-hz 7500000`):** **`~148.5 kw/s`** (`148,514.9` words/s)

Consequently, DMA-less high-rate examples such as `dpll_eth_rx.bproto` (arrival `1.250 Mw/s` >
`0.099 Mw/s` framed host service) and `spi_mode0.bproto` (bidirectional `0.469 Mw/s` per FIFO
direction) are **honestly rejected** under default `--rtc` (exit code `1`, no JSON emitted):

```bash
# Expected fail-closed RTC rejection under default 5 MHz RP2350 Host SPI service:
python3 -m v02.compiler.cli v02/compiler/examples/dpll_eth_rx.bproto --report
# -> error: RTC admission rejected (v0.4): T0 (eth_rx_rx): REJECT: unstable rate (arrival 1.250 Mw/s > residual service 0.099 Mw/s, ...)

# For finite pre-filled bursts or on-chip DMA/Byte-Engine integration without sustained Host SPI:
python3 -m v02.compiler.cli v02/compiler/examples/dpll_eth_rx.bproto --no-rtc --report
```

Every emitted JSON image records its `host_service` assumptions, `release_profile`,
`checked_properties` (bound to `execution_image_sha256` after all transformations), and
`launch_strategy`. `rp2350_loader.py` verifies `release_profile`, `host_service`, initialized
PC/trap bounds, and strict `ext_csr_writes` allowlists **before** issuing the first SPI bus write.

#### Hardware Lockstep Twins (`--lockstep-twins` & `launch_strategy`)

When `--lockstep-twins` is passed for an eligible single-thread (`1`- or `2`-wire `uio[0..5]`)
protocol:

1. The compiler enforces single-thread eligibility upfront and **schedules natively on the final
   twin wheel `[0, 1, 0, 1]`** (2-clock issue interval per twin, exact `+1`-clock stagger) rather
   than copying instructions from a different source wheel.
2. `build_twin_bundle()` constructs the duplicated `T0` + `T1` program, `60 MHz` `Pin-CLC 0` XOR
   comparator, `TCAM` 1-clock Hi-Z release rules, and `LA` trigger, then re-validates timing
   reports, `wheel_period`/`step_clks`, pin safety, and RTC constraints on the final twin image.
3. The serialized JSON image records **`metadata["launch_strategy"] = "lockstep_twins_phase_locked"`**.
   When loaded through `BraavosV02Loader.load_protocol()` + `commit_staged_protocol()`, the loader
   automatically executes the exact phase-locked commit sequence (disable wheel `wheel_en=0` →
   simultaneous `T0`+`T1` start → arm Pin-CLC/TCAM/LA → enable wheel resetting `wheel_idx=0`),
   and refuses generic out-of-phase launch paths.

### Python API and RP2350 Loader Integration

```python
from v02.compiler import (
    compile_file,
    compile_waveform_classifier,
    solve_fast_parallel_group,
    synthesize_minimal_sample_mask,
    synthesize_tdm_wheel,
)
from v02.sw.rp2350_loader import BraavosV02Loader

# 1. Multi-thread DMA bridge (2 threads -> standard launch_strategy)
wheel = synthesize_tdm_wheel([0, 1, 2, 3], min_shares={0: 0.5, 1: 0.25, 2: 0.125, 3: 0.125})
bridge = compile_file("v02/compiler/examples/xbar_dma_bridge.bproto")
print(bridge.format_report())

loader = BraavosV02Loader()
loader.load_protocol(bridge, start=True)

# 2. Hardware Lockstep Twins requires an eligible single-thread 1-/2-wire protocol (e.g. ws2812b.bproto)
#    scheduled on the twin wheel [0, 1, 0, 1] and launched phase-locked:
ws_single = compile_file("v02/compiler/examples/ws2812b.bproto", wheel_override=[0, 1, 0, 1])
loader.load_lockstep_twins(ws_single, start=True)
```

#### Bring-Up Verified-Byte Semantics & Physical Summary `INCOMPLETE` Behavior

- **Verified-byte bring-up (`v02/examples/rp2350_bringup_minimal.py`):** `load_verify_and_execute_image()`
  reads the JSON image **once into a single in-memory byte buffer**, verifies its SHA-256 digest
  against that exact buffer (eliminating TOCTOU path-swap races), decodes `CompiledProtocol` from
  the same verified bytes, validates `verify_profile()`, stages inertly (`start=False`, OD-safe
  hot-reload ordering), verifies bit-exact VLIW/BE SRAM readback, clears `CSR_FIFO_DROP_STAT`,
  commits execution according to `launch_strategy`, and confirms `running_mask` and zero drops.
- **Physical summary `INCOMPLETE` reporting (`v02/physical/parse_librelane_summary.py`):**
  When summarizing LibreLane runs, missing, empty, or null mandatory schema fields (expected
  3-corner STA setup/hold, IR-drop, DRC, LVS, or antenna metrics) evaluate to **`INCOMPLETE`**
  rather than silently coercing absent fields to `0` and reporting `PASS`.

Additional `v0.4.1` compiler modules exported from `v02.compiler`:
- `waveform_classifier.py`: Exact branch-and-bound sparse-sampling mask solver (`min_distance >= 3`,
  general radius `(d-1)//2` error enumeration), fail-closed `AmbiguityWitness` generation, and
  ROBDD VLIW compilation with independent CSR/timing decoding checks.
- `fast_parallel_solver.py`: Software-only fast concurrent solver combining cumulative fractional
  TX, `L <= 8` asymmetric wheels + `FLOW_WAIT_60` phase alignment, 2x PI-DPLL offload, and 60 MHz
  Pin-CLC sustain-counter RX offload. Explicitly honors `max_wheels` budgets and reports
  `termination_reason` and `optimality_status` (`bounded_feasible` vs `exhaustive_optimal`).
- `v02/sw/lockstep_twins.py`: Zero-RTL-edit hardware Lockstep Twins wrapper (`build_twin_bundle`,
  `LockstepTwinBundle.to_compiled_protocol`, `start_twins_phase_locked`, `read_twin_fault_report`).

### Running Tests

```bash
# Compiler, loader, hardening, and assembler unit tests
pytest -v v02/compiler/ v02/sw/ v02/test/ v02/verif/test_repo_hygiene_guard.py

# Live RTL cocotb verification (all 10 .bproto examples + Ext3 auto-fuzzer + regressions)
make -C v02/compiler WAVES=0

# End-to-end .bproto -> live-RTL differential fuzzer (540 randomized cases + 3/3 negative controls)
python3 v02/verif/test_bproto_rtl_diff_fuzzer.py
```
