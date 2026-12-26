# BRAAVOS v0.2 VLIW Protocol Compiler

A standalone, zero-dependency Python compiler that translates declarative, timing-annotated protocol descriptions (`.bproto`) into verified BRAAVOS v0.2 unified load images: 32-bit VLIW instruction streams, TDM schedule wheel CSRs, per-thread clock dividers, lane crossbar mappings, Pin-CLC 4-input LUT truth tables, Wildcard TCAM reflex rules, and hardware CRC configurations.

## Motivation

Hand-programming a 32-bit barrel-threaded VLIW protocol processor requires simultaneously managing seven parallel instruction slots (`TX`, `RX`, `OE`, `SS`, `CRC`, `FLOW`, `DLY`), per-lane hardware constraints, TDM wheel periods, pipeline branch-flush latencies, open-drain electrical invariants, 16-bit Pin-CLC truth tables, and 16-bit ternary TCAM bitmasks. The `.bproto` compiler automates these steps through five deterministic passes while preserving cycle-exact real-time timing.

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
[Pass 1: ir.py]                 Pin-to-lane allocator (L0..L3), open-drain safety check, Micro-Op IR
    |
    v
[Pass 2: scheduler.py]          TDM wheel & per-thread T_DIV solver ([0,1,2,3], [0,1,2], [0,1,0,2], [0,0,0,0])
    |
    v
[Pass 3: scheduler.py]          Per-block dependence-DAG VLIW bundle packer + automatic RPT vs X/Y lowering
    |
    v
[Pass 4: timing_verifier.py]    Delay-slot scheduler + static timing, open-drain, and SRAM bound verifier
    |
    v
[Backend: backend.py]           32-bit VLIW encoding, JSON image, RP2350 loader bundle, schedule report
```

### Pass 1: Lowering and Pin-to-Lane Allocation (`ir.py`)

Each thread is assigned hardware lanes 0 through 3 automatically from its pin usage:

- Lane 0: primary `shift_out`, differential TX+, single-ended `shift_in`, `TX_C0`/`TX_C1`/`TX_TOG`, `OE_L0_*`.
- Lane 1: differential TX-, side-set `SS_L1_*` (clock / open-drain control independent of `TX`), `OE_L1_*`.
- Lane 2: secondary `shift_in` (`RX_SAMP_L2`), differential RX+, `TX_L2_0`/`TX_L2_1`.
- Lane 3: differential RX-, side-set `SS_L3_*` (chip-select / auxiliary output).

Output crossbar entries (`PINSEL`) are emitted only for pins a thread drives, allowing shared-bus multi-thread configurations such as I2C Controller + Target. Idle pin levels (`init=0`, `init=1`, `init=hiz`) and hardware open-drain masks (`od_mask`) are packed into `T_LANECFG` so outputs initialize glitch-free before `PINSEL` is enabled.

### Pass 2: TDM Wheel and Divider Solver (`scheduler.py`)

Given the system clock and each thread's `at_rate`, `oversample`, `step_rate`, and explicit `pulse`/`delay` durations, the solver evaluates candidate TDM schedule wheels covering all active threads (`[0,1,2,3]`, `[0,1,2]`, `[0,1,0,2]`, `[0,0,0,0]`) and selects the wheel and per-thread `T_DIV` minimizing total timing error while satisfying all `at_rate` cycle budgets.

- For 10BASE-T full-duplex Ethernet (`10 Mbps`, 6 clocks/bit, 2 bundles/bit), the solver selects `[0, 1, 2]` (`d = 3`, `div = 0`, 0.00 ns error).
- For WS2812B (`1250 ns` bit time with 400 ns / 400 ns / 450 ns sub-bit pulses), the solver selects `[0, 1, 2]` (`d = 3`, 50 ns/slot, 0.00 ns error).
- For full-duplex UART with `oversample=10` on RX, TX and RX dividers are locked as exact integer multiples (`tx_div = 10 * (rx_div + 1) - 1`), eliminating relative TX/RX baud drift.

### Pass 3: Dependence-Graph VLIW Bundle Packer (`scheduler.py`)

Within each basic block, `build_dep_graph` constructs a directed acyclic graph of micro-op dependencies across all seven VLIW slots:

- Hardware slot conflicts (`TX`, `RX`, `OE`, `SS`, `CRC`, `FLOW`, `DLY`): latency 1.
- Architectural RAW, WAW, and WAR hazards on `TSR`, `RSR`, `TX_FIFO`, `RX_FIFO`, `X`, `Y`, `FLAG_EOF`, `FLAG_ARB`, `CRC`, `PIN_OUT`, and `PIN_OE`: latency 1, except for verified single-cycle combinational forwarding paths in `braavos_v02_barrel_core.v` (`OE` -> `TX`/`SS`, `TX` -> `CRC_TX`, `RX_SAMP_*` -> `CRC_RX`, `RX_SAMP_DIFF` -> `JFLAG EOF`, `RX_ARB_CHK` -> `JFLAG ARB`, and `TX_TSR`/`TX_DIFF_SHIFT` -> `JFLAG TSR_HAS`).
- Causal external-bus I/O ordering: pin samples cannot hoist before a preceding pin drive, and subsequent pin drives cannot move into or before a sample cycle.
- Wait-stall safety: because `FLOW_WAIT` suppresses `ex_commit` while stalled, pin outputs before a `FLOW_WAIT` are strictly ordered on an earlier cycle (latency 1) to prevent bus deadlocks.
- Repeat lowering: `repeat N` lowers to zero-overhead hardware `FLOW_RPT` whenever `1 <= N <= 127`, the body is branch-free and non-nested, and the packed body is 1 to 8 bundles; otherwise it allocates `Y` or `X` counter loops automatically.

### Pass 4: Exact Delay-Slot Scheduling and Static Verification (`timing_verifier.py`)

Bundle execution cycles follow the hardware barrel-core timing law:

```
cycles(bundle) = wheel_period * (1 + div + bundle.dly)
```

For fast wheels where `wheel_period * (1 + div) < 3`, taken branches and non-zero `dly` incur the exact hardware IF/ID pipeline flush penalty (`ceil((3 - fetch_gap) / wheel_period) * wheel_period` cycles).

Pass 4 verifies and enforces the following static guarantees at compile time:

| Check | Diagnostic Class | Condition Enforced |
| --- | --- | --- |
| Real-time bit budget | `TimingError` | Every path inside `at_rate` must fit within target cycle budget; reports exact overshoot in cycles and ns. |
| Open-drain electrical safety | `PinSafetyError` | Rejects push-pull `drive pin=1`, `pulse pin=1`, `toggle pin`, and TCAM `drive pin=1` on `open_drain` pins; requires `release pin`. |
| Input-only pin protection | `PinSafetyError` | Rejects driving or shifting out on `input` or `ui[0..4]` pins. |
| Per-thread code SRAM | `ResourceError` | Rejects threads exceeding 128 32-bit VLIW words. |
| Pin-CLC LUT4 limits | `ResourceError` | Rejects more than 4 triggers, more than 4 distinct variables per trigger, or `prev()` on `uio[6..7]`. |
| Wildcard TCAM limits | `ResourceError` | Rejects more than 6 reflex rules, states outside `0..3`, or triggers outside CLC0..1. |
| Thread, lane, and register bounds | `ResourceError` | Rejects more than 4 threads, more than 4 lanes per thread, crossbar conflicts, or counter register (`X`/`Y`) exhaustion. |

### Pass 5: Pin-CLC LUT4 and Wildcard TCAM Synthesis (`lut_synth.py`)

- `trigger <name> = <bool_expr> [sustain N] [edge];` supports `!`/`~`, `&`, `|`, `^`, parentheses, `0`/`1`, pin names, `prev(pin)`, and CLC0 chaining. The compiler extracts up to four unique inputs, assigns the 16-bit `CLC_IN` mux word, and evaluates all 16 minterms to emit `CLC_LUT` and `CLC_CFG`.
- `reflex <name> on (<conds>) [state S] -> <actions>;` compiles pin, `prev(pin)`, `trigger`, and `state` conditions into the 16-bit ternary key `{clc_out[1:0], tcam_state[1:0], prev_uio[5:0], uio_s2[5:0]}` (`TCAM_VAL` and `TCAM_MASK`) and compiles `drive [hold]`, `release`, `tristate`, `next_state`, `trap`, and `capture_ts` into `TCAM_ACT`.

## `.bproto` Language Reference

```text
protocol <Name> {
    clock <num> <Hz|kHz|MHz>;
    bitrate <num> <bps|kbps|Mbps|Hz|kHz|MHz>;   // optional
    bit_time <num> <ns|us|ms>;                  // optional

    pins {
        <name>: <uio|uo|ui>[<idx>] <push_pull|open_drain|input|bidir> [init=<0|1|hiz>];
    }

    crc <name> = <ieee802_3|crc32|crc16_usb|crc15_can> on <tx|rx>(<thread>);
    crc <name> { width=<N>; poly=<int>; init=<int>; [reflect;] tap=<tx|rx>(<thread>); }

    trigger <name> = <bool_expr> [sustain <N>] [edge];

    reflex <name> on (<pin>=<0|1>, prev(<pin>)=<0|1>, trigger=<trig>) [state <0..3>]
        -> [drive <pin>=<0|1> [hold]] [tristate <pin> [hold]] [release <pin>]
           [next_state <0..3>] [trap <thread>] [capture_ts];

    thread <name> [mode=<tx|rx|txrx>, bits=<N>, tx_bits=<N>, rx_bits=<N>,
                   order=<lsb|msb>, autopull, autopush, oversample=<N>,
                   step_rate=<qty>, on_trap=<trig> -> <label>] {
        <statements...>
        trap <label> { <statements...> }
    }
}
```

Supported thread statements: `drive`, `toggle`, `release`, `drive_diff`, `drive_se0`, `idle_diff`, `tristate`, `enable_oe`, `shift_out [inv] [peek] [crc] [for <dur>]`, `shift_out_manchester [crc]`, `shift_in [inv] [crc]`, `shift_in_diff [crc]`, `rx_clear`, `arb_check`, `pull`, `pull_wait`, `push`, `crc_init`, `irq [host]`, `halt`, `restart`, `break`, `wait_high`, `wait_low`, `wait_rise`, `wait_fall`, `wait_diff_active`, `wait_diff_idle`, `wait_tx`, `wait_trigger`, `pulse <pin>=<0|1> for <dur>`, `delay <dur>`, `repeat <N> { ... }`, `loop { ... }`, `do { ... } while <cond>;`, `while <cond> { ... }`, `if <cond> { ... } [else { ... }]`, and `at_rate <rate|period|bitrate> { ... }`.

## Benchmark Comparison Against Hand-Written VLIW Assembly

All six example `.bproto` specifications in `v02/compiler/examples/` are compiled and verified live against `tt_um_lucasew0_braavos_v02` and behavioral IHP SRAM macros in `iverilog` + `cocotb`. Hand-written baselines come from `v02/examples/protocols.py` and `v02/examples/novel_protocols.py`.

| Protocol | `.bproto` SLOC | Hand Python+Asm SLOC | Source Reduction | Micro-ops -> VLIW Words | Hand VLIW Words | Packing Ratio | Auto Wheel | Timing Error |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- | ---: |
| `uart_fd.bproto` (115200) | 35 | 60 | 1.71x | 11 -> 14 | 14 | 0.79x | `[0, 1, 2, 3]` | -13.89 ns (-0.16%) |
| `uart_fd.bproto` (1.5 Mbps) | 35 | 60 | 1.71x | 11 -> 13 | 14 | 0.85x | `[0, 1, 2, 3]` | 0.00 ns (0.00%) |
| `spi_mode0.bproto` | 28 | 65 | 2.32x | 11 -> 6 | 6 | 1.83x | `[0, 1, 2, 3]` | 0.00 ns (0.00%) |
| `eth_10baset_fd.bproto` | 34 | 51 | 1.50x | 16 -> 8 | 8 | 2.00x | `[0, 1, 2]` | 0.00 ns (0.00%) |
| `ws2812b.bproto` | 21 | 46 | 2.19x | 8 -> 8 | 8 | 1.00x | `[0, 1, 2]` | 0.00 ns (0.00%) |
| `arm_swd.bproto` | 25 | 53 | 2.12x | 37 -> 21 | 27 | 1.76x | `[0, 1, 2, 3]` | n/a |
| `i2c_tcam_clc.bproto` | 38 | 162 | 4.26x | 41 -> 30 | 32 | 1.37x | `[0, 1, 2, 3]` | 0.00 ns (0.00%) |
| **Total (6 base specs)** | **181** | **437** | **2.41x** | **124 -> 87** | **95** | **1.43x** | -- | -- |

Notes:
- On `uart_fd.bproto`, `uart_rx` expands high-level `delay 13 ticks` and `at_rate` padding into `X`/`Y` delay loops (or `RPT` + `dly` at 1.5 Mbps), producing more VLIW words than raw unexpanded micro-ops while matching or beating hand-written code size.
- `arm_swd.bproto` reduces emitted code SRAM from 27 to 21 words (22.2% reduction) by nesting `repeat 2` (`Y` register) around `repeat 16` (hardware `RPT`) and packing loop control with `RX_PUSH` and `SS_L1_0`.
- `i2c_tcam_clc.bproto` synthesizes Pin-CLC0 (`0x0800`, STOP), Pin-CLC1 (`0x0080`, START), and three Wildcard TCAM ACK/release/STOP-clear rules directly from declarative expressions.

## Usage

### Command Line

```bash
python3 -m v02.compiler.cli v02/compiler/examples/eth_10baset_fd.bproto --report
python3 -m v02.compiler.cli v02/compiler/examples/uart_fd.bproto --bitrate 1500000 --json uart_1500k.json
```

### Python API and RP2350 Loader Integration

```python
from v02.compiler import compile_file
from v02.sw.rp2350_loader import BraavosV02Loader

compiled = compile_file("v02/compiler/examples/spi_mode0.bproto")
print(compiled.format_report())

loader = BraavosV02Loader()
loader.load_protocol(compiled, start=True)
```

### Running Tests

```bash
# Compiler unit tests and negative static-verification tests
pytest -v v02/compiler/test_compiler_unit.py

# Live RTL cocotb verification of all 6 compiled .bproto binaries
make -C v02/compiler WAVES=0
```
