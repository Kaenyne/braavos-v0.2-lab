# BRAAVOS v0.4.1 Worked Tutorial: From `.bproto` Source to Wire

This one-page walkthrough traces **one concrete bidirectional protocol** (`BIDIR_SYNC8`: 8-bit TX → Hi-Z turnaround → 8-bit RX at `7.5 Mbps` on `60 MHz`) from `.bproto` source through its exact **32-bit VLIW words**, **TDM schedule wheel**, **cycle-by-cycle pin & OE timeline (`0` Host SPI clocks)**, **fail-closed static rejection**, and **zero-shift multi-protocol concurrency**. Every hex word, CSR value, CLI refusal, and cycle timestamp below is produced directly by `python3 -m v02.compiler.cli` (`--hw-rev v0.4 --rtc`) and verified on the frozen `v02/rtl/` core in `iverilog`.

> Want to run a full compile → SHA-256 JSON → live RTL → `sigrok-cli` positive & `--spoil` flow in ~3 seconds? Execute `bash v02/examples/quickstart_unfamiliar_proto.sh` (which compiles [`arm_swd.bproto`](../v02/compiler/examples/arm_swd.bproto)).

---

## 1. The `.bproto` Source (15 Lines, Bidirectional Frame Exchange)

```text
protocol BIDIR_SYNC8 {
    clock 60 MHz;
    pins {
        sdio: uio[0] push_pull init=hiz;
        sclk: uio[1] push_pull init=0;
        cs_n: uio[3] push_pull init=1;
    }
    thread host [mode=txrx, tx_bits=8, rx_bits=8, order=msb] {
        pull; drive cs_n=0; enable_oe sdio;
        repeat 8 { at_rate 7.5 Mbps { drive sclk=0; shift_out sdio; drive sclk=1; } }
        tristate sdio; drive sclk=0;                     // 1-slot Hi-Z turnaround
        repeat 8 { at_rate 7.5 Mbps { drive sclk=0; drive sclk=1; shift_in sdio; } }
        drive sclk=0; drive cs_n=1; push; halt;
    }
}
```

Compile with static timing + v0.4 Real-Time Calculus (RTC) admission:

```bash
python3 -m v02.compiler.cli bidir_sync8.bproto --hw-rev v0.4 --rtc --json bidir_sync8.json --report
```

Key compiler output:
- **Schedule & Packing:** `TDM Wheel: [0, 1, 2, 3]`, `T0 div = 0` (`step = 4 clks = 66.7 ns`), **`15` micro-ops → `8` 32-bit VLIW words** (`1.88×` packing, `8/512` SRAM words), lanes `[L0=sdio, L1=sclk, L3=cs_n]`, `T0_SHIFT = 0x0077`, `T0_LANECFG = 0x0A80`.
- **Static Timing (`at_rate`):** Both TX and RX loops hit **`8 clks` (`133.33 ns`, `7500.000 kHz`, skew `+0.00 ns / +0.000%`)**.
- **v0.4 RTC Admission:** **`[ADMITTED]`** (`rate_checked_regions = 2`, `unchecked_wait_delay_loops = 0`, `pin_safety_checked = True`, `B_max = 1/4 <= 3`).

---

## 2. Exact 32-Bit VLIW Instruction Word Decoded Field-by-Field

Per [`v02/spec/isa_spec.py`](../v02/spec/isa_spec.py) (single source of truth for Verilog and Python), every 32-bit instruction packs **eight orthogonal hardware fields** executed in parallel on one `60 MHz` thread slot:

```text
 31    28 27  25 24  22 21  19 18 17 16    13 12  10 9             0
+--------+------+------+------+-----+--------+------+---------------+
| TX(4b) |RX(3b)|OE(3b)|SS(3b)|CRC2b|FLOW(4b)|DLY(3)|   IMM (10b)   |
+--------+------+------+------+-----+--------+------+---------------+
```

**Bit-by-bit decode of `PC = 0`: `0xC060C088`** (`1100_000_001_100_00_0110_000_0010001000`) — **4 simultaneous actions in 1 word**:

| Bit Range | Bits | Hex | Field / Opcode (`isa_spec.py`) | Hardware Effect in One Slot |
|---|---:|---:|---|---|
| `[31:28]` | `1100` | `0xC` | `TX = TX_PULL` | Pull next 8-bit TX word from Thread 0 TX FIFO into `TSR` |
| `[27:25]` | `000` | `0x0` | `RX = RX_NOP` | No RX shift/push |
| `[24:22]` | `001` | `0x1` | `OE = OE_L0_DRV` | Enable push-pull output driver on `lane0` (`sdio`, `uio_oe[0] <= 1`) |
| `[21:19]` | `100` | `0x4` | `SS = SS_L3_0` | Drive side-set `lane3` (`cs_n`) `<= 0` (`oe3 <= 1`) |
| `[18:17]` | `00` | `0x0` | `CRC = CRC_NONE` | No CRC strobe |
| `[16:13]` | `0110` | `0x6` | `FLOW = FLOW_RPT` | Arm zero-overhead hardware repeat loop in `IF` |
| `[12:10]` | `000` | `0x0` | `DLY = 0` | `0` extra slot ticks after commit |
| `[9:0]` | `001_0001000` | `0x088` | `IMM` (`len_m1=1`, `cnt=8`) | Loop `PC [1..2]` (`2` words) for `8` iterations (`0` branch bubbles) |

**Complete compiled 8-word program (`T0`, SRAM `0x4000..0x400F`):**

| PC | 32-Bit Hex | TX | RX | OE | SS | FLOW | DLY | IMM | Wire / Core Action |
|---:|---|---|---|---|---|---:|---:|---:|---|
| `0` | `0xC060C088` | `TX_PULL` | `NOP` | `OE_L0_DRV` | `SS_L3_0` | `FLOW_RPT` | `0` | `0x088` | Pull TX byte, assert `cs_n=0`, drive `sdio`, arm `8×` loop `PC 1..2` |
| `1` | `0x10080000` | `TX_TSR` | `NOP` | `KEEP` | `SS_L1_0` | `NEXT` | `0` | `0x000` | Drive `sclk=0` + shift MSB of `TSR` onto `sdio` |
| `2` | `0x00100000` | `NOP` | `NOP` | `KEEP` | `SS_L1_1` | `NEXT` | `0` | `0x000` | Rising edge `sclk=1` (peer latches bit); `RPT` loops back to `PC 1` |
| `3` | `0x0088C088` | `NOP` | `NOP` | `OE_L0_HIZ` | `SS_L1_0` | `FLOW_RPT` | `0` | `0x088` | **Turnaround:** release `sdio` Hi-Z (`oe=0`), `sclk=0`, arm `8×` loop `PC 4..5` |
| `4` | `0x00080000` | `NOP` | `NOP` | `KEEP` | `SS_L1_0` | `NEXT` | `0` | `0x000` | Hold `sclk=0` (peer drives reply bit onto `sdio`) |
| `5` | `0x02100000` | `NOP` | `RX_SAMP_L0` | `KEEP` | `SS_L1_1` | `NEXT` | `0` | `0x000` | Rising edge `sclk=1` + sample `sdio` into `RSR`; `RPT` loops to `PC 4` |
| `6` | `0x08080000` | `NOP` | `RX_PUSH` | `KEEP` | `SS_L1_0` | `NEXT` | `0` | `0x000` | Drop `sclk=0` + push 8-bit `RSR` into Thread 0 RX FIFO |
| `7` | `0x00298000` | `NOP` | `NOP` | `KEEP` | `SS_L3_1` | `FLOW_HALT` | `0` | `0x000` | Deassert `cs_n=1` + halt Thread 0 cleanly |

---

## 3. Exact TDM Wheel & Cycle-by-Cycle Pin/OE Timeline (`0` Host SPI)

The 4-stage barrel pipeline (`IF -> ID -> EX -> WB`) steps through a programmable `L ≤ 8` schedule wheel (`TDM_CFG 0x80B4`, `TDM_WHEEL0 0x80B5`, `TDM_WHEEL1 0x80B6`):

| TDM Wheel | CSR Encoding (`CFG / W0 / W1`) | Per-Thread Slot Gaps | `d_min` / Hazards | Why Choose It |
|---|---|---|---|---|
| **`[0, 1, 2, 3]`** *(default)* | `0x000B` / `0x7654` / `0x0000` | Uniform `4` clks (`66.7 ns`, `15.0 MHz`) | `d_min = 4 ≥ 3` (`0` hazards, `0 ns` jitter) | Default 4-way equal share; every instruction step is an exact `4`-clk (`66.7 ns`) grid |
| **`[0, 1, 2, 3, 1, 0, 3, 2]`** *(interference-safe `L=8`)* | `0x000F` / `0x7654` / `0x6745` | Alternating `(5, 3)` on T0/T2, `(3, 5)` on T1/T3 (mean `4` clks = `66.7 ns`) | `d_min = 3 ≥ 3` (`0` EX-to-IF flushes, `0` interference) | Preserves 25% share + zero branch flush bubbles on all 4 threads while exposing `3`-clk (`50.0 ns`) sub-steps (`5+3 = 8` clks still hits exact `7.500 Mbps`) |

**Live `v02/rtl/` cycle-by-cycle pin & OE timeline** (`60 MHz`, wheel `[0, 1, 2, 3]`, Host preloads `T0_TXDATA = 0xA5`, starts via `G_CTRL = 0x0001`, then **`0` Host SPI clocks** until halt; external peer captures `0xA5` and replies `0x5C` only while `sdio_oe = 0`):

| 60 MHz Cycle `t` | Time (`ns`) | PC | `cs_n` (`uio[3]`) | `sclk` (`uio[1]`) | `sdio_oe` (`uio_oe[0]`) | `sdio` Wire | Hardware Event / Boundary |
|---:|---:|---:|:---:|:---:|:---:|:---:|---|
| **`0`** | **`0.0`** | `0` | **`1→0`** | `0` | **`0→1`** | `0` | **Start boundary:** `cs_n` falls, `sdio` enabled, `TX_PULL` (`0xA5`), `RPT 8×` armed |
| `4` | `66.7` | `1` | `0` | `0` | `1` | `1` | TX bit 7 (MSB of `0xA5`) driven onto `sdio` while `sclk = 0` |
| `8` | `133.3` | `2` | `0` | `0→1` | `1` | `1` | TX bit 7 rising `sclk` edge (peer latches `1`; `8 clks/bit = 133.33 ns`) |
| `12..64` | `200.0–1066.7` | `1,2` | `0` | `0↔1` | `1` | `0,1,0,0,1,0,1` | Remaining 7 TX bits (`0xA5`); final TX rising `sclk` at `t = 64` (`1066.7 ns`) |
| **`68`** | **`1133.3`** | `3` | `0` | `1→0` | **`1→0`** | `Hi-Z` | **Turnaround:** `sdio` released Hi-Z (`0` contention cycles); peer drives reply bit 7 after `t = 68` |
| `72` | `1200.0` | `4` | `0` | `0` | `0` | `0` | RX bit 7 (`0` of `0x5C`) setup window (`sclk = 0`, `sdio_oe = 0`) |
| `76` | `1266.7` | `5` | `0` | `0→1` | `0` | `0` | RX bit 7 rising `sclk` + `RX_SAMP_L0` in one VLIW cycle |
| `80..132` | `1333.3–2200.0` | `4,5` | `0` | `0↔1` | `0` | `1,0,1,1,1,0,0` | Remaining 7 RX bits (`0x5C`) sampled at exact `8 clks/bit`; final sample at `t = 132` |
| `136` | `2266.7` | `6` | `0` | `1→0` | `0` | `0` | `RX_PUSH` commits `0x005C` into Thread 0 RX FIFO |
| **`140`** | **`2333.3`** | `7` | **`0→1`** | `0` | `0` | `Hi-Z` | **Stop boundary:** `cs_n` rises, `t_halted[0] = 1` (`35` slots × `4` clks = `140` clks) |

Live RTL check: `peer_tx_cap = 0xA5`, `T0_RXDATA = 0x005C`, `contention = 0`, **`host_spi_active = 0` clocks** across `[t = 0, t = 140]`.

---

## 4. Fail-Closed Static Rejection Before Any Pin Toggles

BRAAVOS refuses infeasible timing and FIFO/DMA overloads **at compile time** (exit code `1`, no JSON image emitted):

### 4A. 1-Clock-Too-Tight `at_rate` Timing Refusal
Tighten the TX bit rate by **1 single clock** on `[0, 1, 2, 3]` (`at_rate 7.5 Mbps` = `8` clks → `at_rate 8.571 Mbps` = `7.00` clks):

```text
$ python3 -m v02.compiler.cli bidir_too_tight.bproto --hw-rev v0.4 --rtc --json out.json --report
error: bidir_too_tight.bproto:11:20: [timing] thread 'host': at_rate 8.571 Mbps budget is 7.00 cycles (116.7 ns), but scheduled path requires 8 cycles (133.3 ns) — overshoot of +1.00 cycles (+16.7 ns, +14.3%)
          repeat 8 { at_rate 8.571 Mbps { drive sclk=0; shift_out sdio; drive sclk=1; } }
                     ^
# Exit code: 1 — out.json is NOT created
```

### 4B. v0.4 RTC Admission Refusal (FIFO Backlog Overflow)
Wrap the single-shot exchange in an unbounded `do { ... } while tx_not_empty;` streaming loop at `7.5 Mbps` without DMA (`arr = 0.938 Mw/s` on both TX and RX simultaneously, saturating the Host SPI service curve and exceeding the `braavos_fifo.v` `B_max <= 3` drop-free limit):

```text
$ python3 -m v02.compiler.cli bidir_rtc_8b.bproto --hw-rev v0.4 --rtc --json out.json --report
BRAAVOS v0.4 Real-Time Calculus Admission Report: BIDIR_RTC_8B [REJECTED]
Clock: 60.000 MHz | Horizon: 2048 clks | FIFO Safe Limit: B_max <= 3 (braavos_fifo.v full&&pop drop at 4)
Flows:
  [FAIL] T0 host_rx (RX, host, SRAM#3): B_max=32/3 @t=1985, D_max=UNBOUNDED, arr=0.938 Mw/s, srv=0.000 Mw/s
  [FAIL] T0 host_tx (TX, host, SRAM#3): B_max=32/4 @t=1985, D_max=UNBOUNDED, arr=0.938 Mw/s, srv=0.000 Mw/s
error: RTC admission rejected (v0.4): T0 (host_rx): REJECT: unstable rate (arrival 0.938 Mw/s > residual service 0.000 Mw/s, B_max=32 over H=2048); ...
# Exit code: 1 — Output image 'out.json' was NOT written or modified
```

---

## 5. Adding a 2nd Concurrent Protocol on Thread 1 — Zero Thread 0 Wire Shift

Add a `1.5 Mbps` 8N1 UART TX beacon on `uio[4]` inside the same `.bproto` file (6 lines added; `host` untouched):

```text
    // Add pin:  tx_u1: uio[4] push_pull init=1;
    thread uart_beacon [mode=tx, bits=8, order=lsb] {
        pull;
        at_rate 1.5 Mbps { drive tx_u1=0; }              // start bit (40 clks = 666.7 ns)
        repeat 8 { at_rate 1.5 Mbps { shift_out tx_u1; } }
        at_rate 1.5 Mbps { drive tx_u1=1; }              // stop bit  (40 clks = 666.7 ns)
        halt;
    }
```

Why Thread 0 does not move by even a single `16.67 ns` clock edge:
1. **Unchanged TDM Wheel:** The compiler keeps `wheel = [0, 1, 2, 3]` (`mask = 0b0011`); Thread 1 simply fills wheel slot `1` (which was previously idle) with its own independent divider `T1_DIV = 9` (`step = 40 clks = 666.7 ns`, `+0.00 ns` skew) and `5/128` private SRAM words (`0xC0000000, 0x6000C008, 0x10000000, 0x70000000, 0x00018000`).
2. **Bit-Identical Thread 0 Binary:** Thread 0's `8/8` VLIW words (`0xC060C088`..`0x00298000`), `T0_DIV = 0`, `T0_SHIFT = 0x0077`, and `T0_LANECFG = 0x0A80` are **100% unchanged**.
3. **Live RTL Proof (`solo` vs `dual`):** Starting both threads simultaneously via `G_CTRL = 0x0003` (`T0_TXDATA = 0xA5`, `T1_TXDATA = 0x3A`, **`0` Host SPI clocks** during execution), Thread 1 drives its full 10-bit UART frame (`0x3A`) across `t = 41..441` clks — directly overlapping Thread 0's TX, Hi-Z turnaround, and RX — while cycle-by-cycle comparison of Thread 0's `cs_n`, `sclk`, `sdio_oe`, `sdio`, and `t_halted[0]` over `602` cycles yields **`0` mismatches (`0`-clock delta)**.

---

## 6. Four `.bproto` Idioms (From the 18-Protocol Blind Trial)

In the [18-Protocol Zero-Context External Programmer Blind Trial](../v02/verif/blind_stranger_bench/REPORT.md), three isolated programmers with zero access to existing examples solved `18/18` unseen protocols (`100%` live `v0.4.1` RTL pass after one diagnostic pass, `0` silent wrong accepts). Four concrete idioms eliminated nearly every first-draft mistake:

1. **Nest `at_rate` inside `repeat` (`repeat N { at_rate R { ... } }`), not outside:** `at_rate` sets the budget for one iteration's body; wrapping `repeat N` inside `at_rate` asks the compiler to squeeze all `N` iterations into a single bit time (triggering static `TimingError` or bit-compression).
2. **Use `2 * bitrate` for `shift_out_manchester`:** Manchester emits two half-bits per data bit, so setting the step rate to `2 * bitrate` gives exact 50/50 half-bit symmetry.
3. **Separate `push;` and `pull_wait;` with `delay 1 slot;` when sequencing RX→TX:** Without a 1-slot barrier, the VLIW packer may fuse `push` and `pull_wait` into one bundle that stalls on an empty TX FIFO before committing the RX push.
4. **Separate `shift_in_diff` and `if eof` with `delay 1 slot;`:** The packer can fuse a differential shift and EOF branch into the same bundle before the updated EOF latch settles; a 1-slot barrier guarantees deterministic EOF branching.

---

**Next Steps:** [Full Architecture & CSR Reference](architecture.md) · [2-Minute Quickstart Script](../v02/examples/quickstart_unfamiliar_proto.sh) · [18-Protocol Blind Trial Report](../v02/verif/blind_stranger_bench/REPORT.md) · [Repository Overview & Verification Summary](../README.md)
