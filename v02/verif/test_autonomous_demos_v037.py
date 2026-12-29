#!/usr/bin/env python3
"""Zero-RTL Autonomous Hardware Showcase Demos on Frozen v0.3.3 Silicon.

Live `iverilog` + `cocotb` verification on unmodified `tt_um_lucasew0_braavos_v02`
RTL (+ behavioral IHP 512x16 SRAM macros at 60 MHz) proving two 100% autonomous
on-chip hardware capabilities with ZERO host SPI intervention during each session:

  1. `test_autonomous_i2c_hang_recovery_sigrok`:
     - Thread 0 runs a hardware open-drain I2C Controller (`uio[0]=SCL`, `uio[1]=SDA`,
       `od_mask=0x3` enforcing `!(uio_oe & uio_out)` on every cycle) supervised by the
       on-chip 16-bit Byte-Engine.
     - Attempt 1: An external buggy I2C sensor ACKs `0x50` and then locks up, holding
       `SDA` permanently LOW (classic I2C bus wedge).
     - On-chip detection & recovery (0 host SPI transactions): Thread 0 detects the
       stuck-SDA bus fault via hardware `RX_ARB_CHK` / `JF_ARB`, releases both lines,
       and wakes the Byte-Engine. The Byte-Engine confirms `SCL=1, SDA=0` via
       `CSR_PIN_OBS`, dispatches Thread 0's NXP UM10204 9-clock I2C bus-clear recovery
       + `STOP` sequence, unsticking the hung sensor, confirms `SCL=1, SDA=1`, and
       automatically retries Attempt 2 (`Addr 0x50`, bytes `[0xA5, 0x3C]`).
     - Independent external verification: Captures external chip pins ONLY (`uio_out`,
       `uio_oe`, `uio_in`, `ui_in`, `uo_out`) into VCD and decodes the recovered
       Attempt 2 transaction with `/usr/bin/sigrok-cli -P i2c`, verifying 0 open-drain
       violations and 0 host SPI transactions.

  1b. `test_demo1b_i2c_first_nack_clean_retry`:
      - Runs the EXACT SAME unmodified I2C Controller + Byte-Engine supervisor binary
        against a well-behaved sensor that NACKs only the first address (`0x50` -> `0xA0`)
        and ACKs the retry.
      - Proves Thread 0 + Byte-Engine cleanly flush all leftover TX FIFO bytes on NACK
        so Attempt 2 transmits exact `[Addr 0x50 (0xA0), 0xA5, 0x3C]` with ZERO stale
        bytes, independently verified by `/usr/bin/sigrok-cli -P i2c` with 0 host SPI
        transactions and 0 open-drain violations.

  1c. `test_demo1c_i2c_stuck_scl_bounded_abort`:
      - Runs the EXACT SAME unmodified I2C Controller + Byte-Engine supervisor binary
        against a faulty bus holding `SCL` permanently LOW (infinite clock-stretch /
        shorted `SCL` while `SDA` is driven LOW).
      - Proves bounded watchdog termination (no infinite hang), immediate release of
        BOTH `SCL` and `SDA` to Hi-Z (`oe=0`, `SDA` released HIGH), explicit failure
        status (`0xFA11 != 0xACED`) in SRAM #3, and `HOST_IRQ` assertion with 0 host
        SPI transactions and 0 open-drain violations.

  2. `test_autonomous_crossbar_cable_discovery`:
     - Connects a remote 4-wire peer to `uio[3:0]` through 3 distinct unknown cable
       permutations (`[2, 0, 3, 1]`, `[3, 2, 1, 0]`, `[1, 3, 0, 2]` for
       `[MOSI, SCLK, MISO, CSN]`), running the exact same unmodified VLIW SPI Mode 0
       binary and Byte-Engine binary across all 3 cables with 0 host SPI transactions.
     - Phase 1 (On-chip discovery): Byte-Engine listens passively (all pins Hi-Z ->
       0 contention) to identify the peer's active `MISO` beacon pin, then probes each
       remaining candidate pin one by one via `PINSEL` and counts the peer's
       deterministic echo pulses (1=MOSI, 2=SCLK, 3=CSN) to resolve the full cable map.
     - Phase 2 (On-chip dynamic crossbar self-reprogramming): Byte-Engine writes
       `CSR_PINSEL_BASE + p` and `CSR_T_LANEIN1` directly to route Thread 0's unmodified
       VLIW SPI engine onto the discovered physical pins — zero VLIW recompilation or
       code reload.
     - Phase 3 (Live verified payload): Exchanges `[0xDE, 0xAD, 0xBE, 0xEF]` (MOSI) /
       `[0xCA, 0xFE, 0x12, 0x34]` (MISO) across all 3 scrambled cables, independently
       decoded from external pins by `/usr/bin/sigrok-cli -P spi` with 0 host SPI
       transactions and 0 bus contention cycles.

Usage:
  python3 v02/verif/test_autonomous_demos_v037.py
  pytest -v v02/verif/test_autonomous_demos_v037.py
"""

from __future__ import annotations

import atexit
import concurrent.futures
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_V01_SW_DIR = _REPO_ROOT / "sw"
_RTL_DIR = _V02_DIR / "rtl"
_V01_SRC = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"

for _p in (str(_THIS_DIR), str(_SW_DIR), str(_V01_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from braavos.byteasm import assemble as byte_assemble  # noqa: E402
import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402

WORK_DIR = Path(tempfile.gettempdir()) / "v037_autonomous_demos"
RESULTS_JSON = _THIS_DIR / "results" / "autonomous_demos_v037.json"
SYS_CLK_HZ = 60_000_000
CLK_NS = 1_000_000_000.0 / SYS_CLK_HZ
SIGROK_CLI = shutil.which("sigrok-cli") or "/usr/bin/sigrok-cli"

# Demo 1 constants: Hung-I2C Bus Auto-Recovery + NACK/Stuck-SCL Hardening
I2C_SCL_PIN = 0
I2C_SDA_PIN = 1
I2C_TARGET_ADDR = 0x50
I2C_DATA_BYTES = [0xA5, 0x3C]
I2C_DIV = 9  # 40 clks/step -> 200 clks/bit = 300 kHz Fast-Mode I2C
I2C_STATUS_OK = 0xACED
I2C_STATUS_SCL_TIMEOUT = 0xFA11
I2C_STATUS_RETRY_FAIL = 0xDEAD
I2C_STATUS_REC_FAIL = 0xBAD0

# Demo 2 constants: Autonomous Hardware Pin-Crossbar Cable Auto-Discovery
# Each permutation maps logical [MOSI, SCLK, MISO, CSN] -> physical uio[0..3]
XBAR_PERMUTATIONS: List[Tuple[str, Tuple[int, int, int, int]]] = [
    ("perm_2031", (2, 0, 3, 1)),
    ("perm_3210", (3, 2, 1, 0)),
    ("perm_1302", (1, 3, 0, 2)),
]
XBAR_TX_PAYLOAD = [0xDE, 0xAD, 0xBE, 0xEF]
XBAR_RX_PAYLOAD = [0xCA, 0xFE, 0x12, 0x34]
XBAR_SPI_DIV = 4  # 20 clks/half-bit -> 1.500 MHz SPI Mode 0


# =============================================================================
# Top-Level External-Pin VCD Testbench (wraps frozen tt_um_lucasew0_braavos_v02)
# =============================================================================
TB_AUTONOMOUS_VERILOG = r"""`default_nettype none
`timescale 1ns / 1ps

module tb_autonomous_demos ();

  reg        clk;
  reg        rst_n;
  reg        ena;
  reg  [7:0] ui_in;
  reg  [7:0] uio_ext_low;     // Strong open-drain external pull-down (I2C)
  reg  [7:0] uio_ext_oe;      // Push-pull external peer drive enable
  reg  [7:0] uio_ext_val;     // Push-pull external peer drive value
  reg  [7:0] uio_ext_wpd;     // Weak pull-down when both sides Hi-Z (0 = weak pull-up)
  reg        session_active;

  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire [7:0] uio_contention;
  wire       session_mon = session_active & ena;

  // Exact external electrical bus resolution (pull-ups on Hi-Z lines unless wpd=1):
  wire [7:0] active_drv = (uio_oe & uio_out)
                        | (~uio_oe & uio_ext_oe & uio_ext_val)
                        | (~uio_oe & ~uio_ext_oe & ~uio_ext_wpd);

  assign uio_in         = active_drv & ~uio_ext_low;
  assign uio_contention = uio_oe & uio_ext_oe;

  tt_um_lucasew0_braavos_v02 user_project (
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

  initial begin
    $dumpfile("demo.vcd");
    $dumpvars(1, tb_autonomous_demos);
  end

endmodule
"""


# =============================================================================
# Demo 1 On-Chip Programs: I2C Controller + 9-Clock Recovery + BE Supervisor
# =============================================================================
def build_demo1_i2c_programs() -> Tuple[V02Asm, List[int], Dict[str, int]]:
    """Build hardened Thread 0 open-drain I2C Controller/Recovery VLIW + Byte-Engine supervisor.

    Hardened pure-firmware guarantees (zero RTL changes):
      1. Bounded SCL-high watchdog timeout on every bit, ACK, STOP, and 9-clock recovery phase
         (never spins forever if SCL is shorted/stretched low; always jumps to `bus_fault` and
         releases BOTH SCL & SDA to Hi-Z `oe=0`).
      2. Unconditional TX FIFO flush (`drain_tx`) on NACK, STOP, and bus_fault — plus a
         belt-and-suspenders `txf_empty` check in the Byte-Engine before loading any retry
         frame — so leftover payload bytes can NEVER spill onto a retry transaction.
      3. Bounded Byte-Engine watchdog & explicit failure reporting (`0xFA11` stuck-SCL timeout,
         `0xDEAD` retry exhaustion, `0xBAD0` recovery exhaustion) with guaranteed `oe=0` line
         release and `HOST_IRQ` assertion to alert the host.
    """
    asm = V02Asm()
    asm.label("tx_entry")
    # Pre-START bus-idle check: abort immediately if SDA or SCL already stuck low
    asm.jpin(0, 0, "bus_fault")
    asm.jpin(1, 0, "bus_fault")
    # START condition: SDA 1->0 while SCL=1, then pull SCL=0
    asm.insn(tx="C0")
    asm.insn(ss="L1_0")
    # Multi-byte write loop with per-bit stuck-SDA detection AND bounded SCL-low watchdog
    asm.label("byte_loop")
    asm.set_y(7, tx="PULL")                                      # 8 bits (Y=7..0 -> 8 iterations)
    asm.label("bit_loop")
    asm.insn(tx="TSR", ss="L1_0")                                # Q1: SCL=0, SDA=bit (open-drain)
    asm.set_x(16, ss="L1_1")                                     # Q2: release SCL=1, arm bounded SCL timeout
    asm.label("bit_scl_wait")
    asm.jpin(1, 1, "bit_scl_hi")                                 # Q3: SCL rose HIGH?
    asm.jnz_x("bit_scl_wait")                                    # Bounded wait for clock stretch
    asm.jmp("bus_fault")                                         # SCL stuck LOW -> release SDA/SCL & abort!
    asm.label("bit_scl_hi")
    asm.jflag("ARB", "bus_fault", rx="ARB_CHK")                  # Q4: detect SDA stuck LOW while driving 1
    asm.jnz_y("bit_loop", ss="L1_0")                             # Q5: pull SCL=0, repeat 8 bits
    # 9th bit: release SDA, clock SCL with bounded wait, sample ACK(0)/NACK(1)
    asm.insn(tx="C1", ss="L1_0")
    asm.set_x(16, ss="L1_1")
    asm.label("ack_scl_wait")
    asm.jpin(1, 1, "ack_scl_hi")
    asm.jnz_x("ack_scl_wait")
    asm.jmp("bus_fault")
    asm.label("ack_scl_hi")
    asm.jpin(0, 1, "nack_stop", rx="SAMP_L0")
    asm.jflag("TX_NEMPTY", "byte_loop", rx="PUSH", ss="L1_0")
    asm.jmp("do_stop")
    asm.label("nack_stop")
    asm.insn(rx="PUSH", ss="L1_0")
    # STOP condition: SDA=0, SCL=0 -> SCL=1 -> bounded wait SCL=1 -> release SDA=1
    asm.label("do_stop")
    asm.insn(tx="C0", ss="L1_0")
    asm.set_x(16, ss="L1_1")
    asm.label("stop_scl_wait")
    asm.jpin(1, 1, "stop_scl_hi")
    asm.jnz_x("stop_scl_wait")
    asm.jmp("bus_fault")
    asm.label("stop_scl_hi")
    asm.insn(tx="C1")
    asm.insn(tx="C1")                                            # Settle for 2-FF sync
    asm.jpin(0, 0, "bus_fault")                                  # Confirm SDA actually rose HIGH
    # Drain any leftover TX FIFO bytes (e.g. after address/data NACK) before waking BE!
    asm.jmp("drain_tx")

    # Bus-fault handler: release both OD lines immediately, drain leftover TX FIFO, wake BE
    asm.label("bus_fault")
    asm.insn(tx="C1", ss="L1_1")
    asm.label("drain_tx")
    asm.jflag("TX_EMPTY", "fault_done")
    asm.insn(tx="PULL")
    asm.jmp("drain_tx")
    asm.label("fault_done")
    asm.irq(host_irq=0)
    asm.halt()

    # NXP UM10204 Section 3.1.16: 9 SCL clock pulses with SDA released + clean STOP (bounded SCL wait)
    asm.label("recover_entry")
    asm.set_y(8, tx="C1")                                        # 9 SCL recovery clocks (Y=8..0)
    asm.label("rec_loop")
    asm.insn(tx="C1", ss="L1_0")
    asm.set_x(16, tx="C1", ss="L1_1")
    asm.label("rec_scl_wait")
    asm.jpin(1, 1, "rec_scl_hi")
    asm.jnz_x("rec_scl_wait")
    asm.jmp("bus_fault")
    asm.label("rec_scl_hi")
    asm.jnz_y("rec_loop", tx="C1", ss="L1_0")
    # Post-recovery STOP condition to reset all target state machines
    asm.insn(tx="C0", ss="L1_0")
    asm.set_x(16, ss="L1_1")
    asm.label("rstop_scl_wait")
    asm.jpin(1, 1, "rstop_scl_hi")
    asm.jnz_x("rstop_scl_wait")
    asm.jmp("bus_fault")
    asm.label("rstop_scl_hi")
    asm.insn(tx="C1")
    asm.insn(tx="C1")
    asm.irq(host_irq=0)
    asm.halt()

    asm.assemble()
    assert len(asm._items) <= 128, f"T0 VLIW overflow: {len(asm._items)} > 128"
    tx_pc = asm.labels["tx_entry"]
    rec_pc = asm.labels["recover_entry"]
    drain_pc = asm.labels["drain_tx"]

    be_words, _ = byte_assemble(
        """
            li     r6, STAT_BASE         ; SRAM #3 telemetry block @ 0x180
            st     r0, [r6 + 0]          ; [0x180] = attempts
            st     r0, [r6 + 1]          ; [0x181] = recoveries
            st     r0, [r6 + 2]          ; [0x182] = rec_start_tmr
            st     r0, [r6 + 3]          ; [0x183] = rec_end_tmr
            st     r0, [r6 + 4]          ; [0x184] = status_magic

        attempt_tx:
            ; Belt-and-suspenders: guarantee T0 TX FIFO is 100% empty before queuing frame!
            in     r2, T0_CTRL
            andi   r2, 0x04              ; bit 2 = txf_empty
            bne    txf_clean
            ldi    r1, DRAIN_PC
            out    r1, T0_PC_CFG
            ldi    r1, 0x01
            out    r1, G_CTRL
            li     r7, 200
        wait_drain:
            in     r2, T0_CTRL
            andi   r2, 0x01
            beq    drain_done
            addi   r7, r7, -1
            bne    wait_drain
            jal    r0, scl_timeout_fail
        drain_done:
            ldi    r1, 0x40
            out    r1, T0_CTRL

        txf_clean:
            ld     r1, [r6 + 0]
            addi   r1, r1, 1
            st     r1, [r6 + 0]

            ldi    r1, TX_PC
            out    r1, T0_PC_CFG
            ldi    r1, I2C_ADDR_W
            out    r1, T0_TXDATA
            ldi    r1, I2C_BYTE0
            out    r1, T0_TXDATA
            ldi    r1, I2C_BYTE1
            out    r1, T0_TXDATA

            ldi    r1, 0x01
            out    r1, G_CTRL            ; Kick Thread 0 I2C Controller

            ; Bounded watchdog wait for Thread 0 completion (never hangs forever!)
            li     r7, 600
        wait_t0_halt1:
            in     r2, T0_CTRL
            andi   r2, 0x01
            beq    t0_halted1
            addi   r7, r7, -1
            bne    wait_t0_halt1
            jal    r0, scl_timeout_fail

        t0_halted1:
            in     r5, T0_STATUS         ; Capture T0_STATUS (bit 13 = arb/stuck-SDA fault)
            ldi    r1, 0x40
            out    r1, T0_CTRL           ; Clear T0 IRQ (W1C), keep T0 stopped

            ; Inspect live external pins via CSR_PIN_OBS (bit0=SCL, bit1=SDA)
            in     r1, PIN_OBS
            andi   r1, 0x03
            cmpi   r1, 0x01              ; SCL==1 & SDA==0 -> stuck-SDA wedge!
            beq    do_recovery

            ; If SCL is LOW (bit0 == 0), run bounded SCL-low watchdog!
            mov    r2, r1
            andi   r2, 0x01
            beq    wait_scl_release

            mov    r2, r5
            shri   r2, 13
            andi   r2, 0x01              ; Hardware ARB fault latched?
            bne    do_recovery

            ; Verify all 3 bytes received ACK (0) in T0 RX FIFO
            ldi    r4, 3
            ldi    r3, 0
        pop_acks:
            in     r2, T0_CTRL
            andi   r2, 0x10              ; rxf_empty?
            bne    retry_or_fail
            in     r1, T0_RXDATA
            or     r3, r1
            addi   r4, r4, -1
            bne    pop_acks

            cmpi   r3, 0
            bne    retry_or_fail

            ; Confirm final bus-idle (SCL==1 & SDA==1)
            in     r1, PIN_OBS
            andi   r1, 0x03
            cmpi   r1, 0x03
            bne    do_recovery

            li     r1, STATUS_OK
            st     r1, [r6 + 4]
            ld     r2, [r6 + 0]
            out    r2, MB_DATA
            ld     r3, [r6 + 1]
            out    r3, MB_DATA
            ld     r4, [r6 + 2]
            out    r4, MB_DATA
            ld     r5, [r6 + 3]
            out    r5, MB_DATA
            ldi    r1, 0x01
            out    r1, HOST_IRQ          ; Assert external uo_out[6] completion signal
            halt

        wait_scl_release:
            ; Ensure T0 OD lines are released Hi-Z (oe=0) while watching for SCL release
            li     r1, 0x0333
            out    r1, T0_LANECFG
            li     r7, 120               ; Bounded SCL-low watchdog timeout (~2800 clks)
        scl_wd_loop:
            in     r1, PIN_OBS
            andi   r1, 0x01
            bne    scl_released
            addi   r7, r7, -1
            bne    scl_wd_loop
            b      scl_timeout_fail
        scl_released:
            in     r1, PIN_OBS
            andi   r1, 0x03
            cmpi   r1, 0x01
            beq    do_recovery
            b      retry_or_fail

        retry_or_fail:
            ld     r1, [r6 + 0]
            cmpi   r1, 4
            bcc    retry_exhausted
            ; Inter-transaction bus-free time (t_BUF) before clean retry
            ldi    r4, 15
        retry_buf_dly:
            addi   r4, r4, -1
            bne    retry_buf_dly
            jal    r0, attempt_tx

        retry_exhausted:
            li     r1, STATUS_RETRY_FAIL
            b      abort_with_status

        do_recovery:
            ld     r1, [r6 + 1]
            cmpi   r1, 3
            bcc    rec_fail
            addi   r1, r1, 1
            st     r1, [r6 + 1]

            in     r2, TMR_LO
            st     r2, [r6 + 2]

            ldi    r1, REC_PC
            out    r1, T0_PC_CFG         ; Switch T0 entry to 9-clock bus-clear + STOP
            ldi    r1, 0x01
            out    r1, G_CTRL

            li     r7, 400               ; Bounded watchdog for 9-clock recovery
        wait_rec_halt:
            in     r2, T0_CTRL
            andi   r2, 0x01
            beq    rec_halted
            addi   r7, r7, -1
            bne    wait_rec_halt
            b      scl_timeout_fail

        rec_halted:
            ldi    r1, 0x40
            out    r1, T0_CTRL

            in     r2, TMR_LO
            st     r2, [r6 + 3]

            ; Confirm bus released to idle (SCL==1 & SDA==1) before automatic retry
            in     r1, PIN_OBS
            andi   r1, 0x03
            cmpi   r1, 0x03
            beq    rec_ok
            ; If SCL is stuck low during/after recovery, escalate to bounded SCL watchdog!
            andi   r1, 0x01
            beq    wait_scl_release
            b      do_recovery

        rec_ok:
            ; Inter-transaction bus-free time (t_BUF)
            ldi    r4, 15
        buf_dly:
            addi   r4, r4, -1
            bne    buf_dly
            jal    r0, attempt_tx

        rec_fail:
            li     r1, STATUS_REC_FAIL
            b      abort_with_status

        scl_timeout_fail:
            li     r1, STATUS_SCL_TIMEOUT

        abort_with_status:
            ; Stop T0, immediately release BOTH SCL & SDA to Hi-Z (oe=0), report explicit failure & HOST_IRQ!
            ldi    r2, 0x10              ; g_stop[0] = 1
            out    r2, G_CTRL
            li     r2, 0x0333            ; od_mask=0x3, init_out=0x3 (released), init_oe=0x3 -> lane_oe=0!
            out    r2, T0_LANECFG
            st     r1, [r6 + 4]          ; Explicit failure status in SRAM #3 [0x184]
            out    r1, MB_DATA           ; Also report failure code via host mailbox
            ldi    r2, 0x01
            out    r2, HOST_IRQ          ; Assert external uo_out[6] to notify host of failure!
            halt
        """,
        consts={
            "STAT_BASE": 0x180,
            "TX_PC": tx_pc,
            "REC_PC": rec_pc,
            "DRAIN_PC": drain_pc,
            "I2C_ADDR_W": (I2C_TARGET_ADDR << 1) | 0,
            "I2C_BYTE0": I2C_DATA_BYTES[0],
            "I2C_BYTE1": I2C_DATA_BYTES[1],
            "STATUS_OK": I2C_STATUS_OK,
            "STATUS_SCL_TIMEOUT": I2C_STATUS_SCL_TIMEOUT,
            "STATUS_RETRY_FAIL": I2C_STATUS_RETRY_FAIL,
            "STATUS_REC_FAIL": I2C_STATUS_REC_FAIL,
            "T0_CTRL": D.T_CTRL,
            "T0_PC_CFG": D.T_PC_CFG,
            "T0_LANECFG": D.T_LANECFG,
            "T0_TXDATA": D.T_TXDATA,
            "T0_RXDATA": D.T_RXDATA,
            "T0_STATUS": D.T_STATUS,
            "G_CTRL": D.G_CTRL,
            "MB_DATA": D.MB_DATA,
            "HOST_IRQ": D.HOST_IRQ,
            "TMR_LO": D.TMR_LO,
            "PIN_OBS": D.PIN_OBS,
        },
    )
    return asm, be_words, {"tx_pc": tx_pc, "rec_pc": rec_pc, "drain_pc": drain_pc}


# =============================================================================
# Demo 2 On-Chip Programs: Unmodified SPI VLIW + Autonomous Crossbar Discovery BE
# =============================================================================
def build_demo2_xbar_programs() -> Tuple[V02Asm, List[int]]:
    """Build single fixed VLIW SPI Mode 0 binary + Byte-Engine cable auto-discovery binary.

    The exact same binaries are loaded for ALL unknown cable permutations — zero
    hardcoded pin numbers anywhere in either VLIW or Byte-Engine code!
    """
    # Thread 0: Fixed SPI Mode 0 Master (lane 0=MOSI, lane 1=SCLK, lane 2=MISO, lane 3=CSN)
    spi_asm = V02Asm()
    spi_asm.insn(ss="L3_0")                                      # Assert CSN=0 (SCLK stays 0)
    spi_asm.label("word_loop")
    spi_asm.rpt(body_len=2, count=8, tx="PULL")                  # Pull TX byte & arm 8-bit loop
    spi_asm.insn(tx="TSR", ss="L1_0")                            # Setup MOSI while SCLK=0
    spi_asm.insn(rx="SAMP_L2", ss="L1_1")                        # Rising SCLK=1, sample MISO
    spi_asm.jflag("TX_NEMPTY", "word_loop", rx="PUSH", ss="L1_0")# Trailing SCLK=0, push RX byte
    spi_asm.insn(ss="L3_1")                                      # Deassert CSN=1 cleanly
    spi_asm.irq(host_irq=0)                                      # Notify Byte-Engine
    spi_asm.halt()
    spi_asm.assemble()

    # Byte-Engine: Autonomous 3-phase Cable Auto-Discovery + Dynamic Crossbar Self-Reprogramming
    be_words, _ = byte_assemble(
        """
            li     r6, STAT_BASE         ; Telemetry & discovered pin map @ 0x180
            li     r1, 0xFFFF
            st     r1, [r6 + 0]          ; [0x180] = p_mosi (unknown)
            st     r1, [r6 + 1]          ; [0x181] = p_sclk (unknown)
            st     r1, [r6 + 2]          ; [0x182] = p_miso (unknown)
            st     r1, [r6 + 3]          ; [0x183] = p_csn  (unknown)
            st     r0, [r6 + 8]          ; [0x188] = status_magic

            in     r1, TMR_LO
            st     r1, [r6 + 9]          ; [0x189] = discovery_start_tmr

            ; -----------------------------------------------------------------
            ; Phase 1A: Passive Listen-First Beacon Detection (ALL pins Hi-Z!)
            ; -----------------------------------------------------------------
            in     r2, PIN_OBS
            andi   r2, 0x0F              ; r2 = prev uio[3:0]
            ldi    r3, 0                 ; r3 = toggle_mask
            ldi    r4, 40                ; ~1200 clks passive observation window
        beacon_loop:
            in     r1, PIN_OBS
            andi   r1, 0x0F
            mov    r5, r1
            xor    r5, r2
            or     r3, r5
            mov    r2, r1
            addi   r4, r4, -1
            bne    beacon_loop

            ; Convert single-bit toggle_mask (r3) -> physical index p_miso (0..3)
            ldi    r4, 0
        find_miso_idx:
            mov    r5, r3
            andi   r5, 0x01
            bne    got_miso
            shri   r3, 1
            addi   r4, r4, 1
            cmpi   r4, 4
            bcs    find_miso_idx
            b      disc_fail

        got_miso:
            st     r4, [r6 + 2]          ; [0x182] = p_miso
            ldi    r5, 1
            shl    r5, r4
            st     r5, [r6 + 12]         ; [0x18C] = (1 << p_miso)

            ; -----------------------------------------------------------------
            ; Phase 1B: Active Single-Wire Probe of Remaining 3 Candidate Pins
            ; (p_miso is NEVER driven -> strictly 0 bus contention cycles!)
            ; -----------------------------------------------------------------
            ldi    r4, 0                 ; candidate pin p = 0..3
        probe_loop:
            ld     r1, [r6 + 2]          ; skip p == p_miso
            sub    r1, r4
            beq    next_pin

            ; Drive candidate pin p LOW via PINSEL[p] = 0x14 (en=1, T1 lane 0)
            li     r2, PINSEL_ADDR
            add    r2, r4
            ldi    r1, 0x14
            st     r1, [r2 + 0]

            ; Settle into peer's 120-clk HIGH sync preamble (~64 clks)
            ldi    r3, 8
        pre_dly:
            addi   r3, r3, -1
            bne    pre_dly

            ; Count falling edges (1 -> 0) on MISO (1=MOSI, 2=SCLK, 3=CSN)
            ld     r5, [r6 + 12]         ; r5 = miso_mask
            ldi    r2, 1                 ; prev_miso = non-zero (HIGH)
            ldi    r3, 0                 ; edge_cnt = 0
            ldi    r7, 36                ; ~1150 clks sample window
        sample_echo:
            in     r1, PIN_OBS
            and    r1, r5
            cmpi   r1, 0
            bne    no_fall
            cmpi   r2, 0
            beq    no_fall
            addi   r3, r3, 1
        no_fall:
            mov    r2, r1
            addi   r7, r7, -1
            bne    sample_echo

            ; Release candidate pin p back to Hi-Z (PINSEL[p] = 0)
            li     r2, PINSEL_ADDR
            add    r2, r4
            st     r0, [r2 + 0]

            ; Classify discovered wire role from echo pulse count
            cmpi   r3, 1
            bne    chk_sclk
            st     r4, [r6 + 0]          ; [0x180] = p_mosi
            b      probe_gap
        chk_sclk:
            cmpi   r3, 2
            bne    chk_csn
            st     r4, [r6 + 1]          ; [0x181] = p_sclk
            b      probe_gap
        chk_csn:
            cmpi   r3, 3
            bne    disc_fail
            st     r4, [r6 + 3]          ; [0x183] = p_csn

        probe_gap:
            ldi    r7, 15                ; ~120 clks inter-probe gap
        gap_dly:
            addi   r7, r7, -1
            bne    gap_dly

        next_pin:
            addi   r4, r4, 1
            cmpi   r4, 4
            bcs    probe_loop

            in     r1, TMR_LO
            st     r1, [r6 + 10]         ; [0x18A] = discovery_done_tmr

            ; -----------------------------------------------------------------
            ; Phase 2: On-Chip Hardware Pin Crossbar Self-Reprogramming
            ; (Zero VLIW code reload — rewires CSR_T_LANEIN1 & CSR_PINSEL_BASE!)
            ; -----------------------------------------------------------------
            ld     r1, [r6 + 2]          ; p_miso
            out    r1, T0_LANEIN1        ; Route T0 lane 2 input <- uio[p_miso]

            li     r1, 0x0B80            ; Pre-load SPI Mode 0 idle: CSN=1, SCLK=0, MOSI=0
            out    r1, T0_LANECFG

            li     r7, PINSEL_ADDR
            ; Enable CSN first (holds 1 -> zero glitch!)
            ld     r1, [r6 + 3]          ; p_csn
            add    r1, r7
            ldi    r2, 0x13              ; en=1, tid=0, lane=3 (CSN)
            st     r2, [r1 + 0]

            ld     r1, [r6 + 1]          ; p_sclk
            add    r1, r7
            ldi    r2, 0x11              ; en=1, tid=0, lane=1 (SCLK)
            st     r2, [r1 + 0]

            ld     r1, [r6 + 0]          ; p_mosi
            add    r1, r7
            ldi    r2, 0x10              ; en=1, tid=0, lane=0 (MOSI)
            st     r2, [r1 + 0]

            ; Idle settle before asserting CSN=0
            ldi    r3, 10
        reconf_dly:
            addi   r3, r3, -1
            bne    reconf_dly

            ; -----------------------------------------------------------------
            ; Phase 3: Full-Duplex SPI Mode 0 Transfer Using Unmodified T0 Binary
            ; -----------------------------------------------------------------
            ldi    r1, TX_B0
            out    r1, T0_TXDATA
            ldi    r1, TX_B1
            out    r1, T0_TXDATA
            ldi    r1, TX_B2
            out    r1, T0_TXDATA
            ldi    r1, TX_B3
            out    r1, T0_TXDATA

            ldi    r1, 0x01
            out    r1, G_CTRL            ; Start unmodified Thread 0 SPI Master

            waitev 0x40
        wait_spi_halt:
            in     r2, T0_CTRL
            andi   r2, 0x01
            bne    wait_spi_halt

            ldi    r1, 0x40
            out    r1, T0_CTRL

            in     r1, TMR_LO
            st     r1, [r6 + 11]         ; [0x18B] = transfer_done_tmr

            ; Pop and verify all 4 MISO bytes on-chip
            in     r1, T0_RXDATA
            st     r1, [r6 + 4]
            cmpi   r1, RX_B0
            bne    rx_fail

            in     r1, T0_RXDATA
            st     r1, [r6 + 5]
            cmpi   r1, RX_B1
            bne    rx_fail

            in     r1, T0_RXDATA
            st     r1, [r6 + 6]
            cmpi   r1, RX_B2
            bne    rx_fail

            in     r1, T0_RXDATA
            st     r1, [r6 + 7]
            cmpi   r1, RX_B3
            bne    rx_fail

            ; Pack discovered pin map into Mailbox word: {p_mosi, p_sclk, p_miso, p_csn}
            ld     r1, [r6 + 0]
            shli   r1, 4
            ld     r2, [r6 + 1]
            or     r1, r2
            shli   r1, 4
            ld     r2, [r6 + 2]
            or     r1, r2
            shli   r1, 4
            ld     r2, [r6 + 3]
            or     r1, r2
            out    r1, MB_DATA

            li     r1, 0xD15C
            st     r1, [r6 + 8]          ; Success magic
            ldi    r1, 0x01
            out    r1, HOST_IRQ          ; Signal autonomous completion on uo_out[6]!
            halt

        disc_fail:
            li     r1, 0xBAD1
            st     r1, [r6 + 8]
            halt

        rx_fail:
            li     r1, 0xBAD2
            st     r1, [r6 + 8]
            halt
        """,
        consts={
            "STAT_BASE": 0x180,
            "PINSEL_ADDR": D.CSR_BASE + D.PINSEL_BASE,
            "T0_CTRL": D.T_CTRL,
            "T0_LANECFG": D.T_LANECFG,
            "T0_LANEIN1": D.T_LANEIN1,
            "T0_TXDATA": D.T_TXDATA,
            "T0_RXDATA": D.T_RXDATA,
            "G_CTRL": D.G_CTRL,
            "MB_DATA": D.MB_DATA,
            "HOST_IRQ": D.HOST_IRQ,
            "TMR_LO": D.TMR_LO,
            "PIN_OBS": D.PIN_OBS,
            "TX_B0": XBAR_TX_PAYLOAD[0],
            "TX_B1": XBAR_TX_PAYLOAD[1],
            "TX_B2": XBAR_TX_PAYLOAD[2],
            "TX_B3": XBAR_TX_PAYLOAD[3],
            "RX_B0": XBAR_RX_PAYLOAD[0],
            "RX_B1": XBAR_RX_PAYLOAD[1],
            "RX_B2": XBAR_RX_PAYLOAD[2],
            "RX_B3": XBAR_RX_PAYLOAD[3],
        },
    )
    return spi_asm, be_words


# =============================================================================
# Live Cocotb RTL Scenarios (executed inside iverilog/vvp when AUTODEMO_COCOTB=1)
# =============================================================================
if os.environ.get("AUTODEMO_COCOTB") == "1":
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ClockCycles, RisingEdge

    SCK, CSN, MOSI = 7, 6, 5
    MISO = 7

    class SessionLockedHost:
        """Host SPI driver that locks out all transactions once the autonomous session begins."""

        def __init__(self, dut, half: int = 4, half_wr: int = 2):
            self.dut = dut
            self.half = half
            self.half_wr = half_wr
            self.ui = 1 << CSN
            self.locked = False
            self.session_txns = 0
            dut.ui_in.value = self.ui

        def lock_for_session(self):
            self.locked = True
            self.ui = 1 << CSN
            self.dut.ui_in.value = self.ui

        def unlock_post_session(self):
            self.locked = False

        def _set(self, bit: int, val: int):
            if val:
                self.ui |= 1 << bit
            else:
                self.ui &= ~(1 << bit)
            self.dut.ui_in.value = self.ui

        async def xfer(self, data, half: Optional[int] = None):
            if self.locked:
                self.session_txns += 1
                raise AssertionError("Host SPI transaction attempted during zero-host autonomous session!")
            clk = self.dut.clk
            h = self.half if half is None else half
            out = []
            self._set(CSN, 0)
            await ClockCycles(clk, h)
            for byte in data:
                rx = 0
                for i in range(7, -1, -1):
                    self._set(MOSI, (byte >> i) & 1)
                    await ClockCycles(clk, h)
                    rx = (rx << 1) | ((int(self.dut.uo_out.value) >> MISO) & 1)
                    self._set(SCK, 1)
                    await ClockCycles(clk, h)
                    self._set(SCK, 0)
                out.append(rx)
            await ClockCycles(clk, h)
            self._set(CSN, 1)
            await ClockCycles(clk, h)
            return out

        async def write(self, addr: int, words):
            await self.xfer(L.encode_write_frame(addr, words), half=self.half_wr)

        async def read(self, addr: int, n: int = 1):
            rx = await self.xfer(L.encode_read_frame(addr, n), half=self.half)
            words = L.decode_read_frame(rx, n)
            return words[0] if n == 1 else words

    async def init_dut(dut) -> SessionLockedHost:
        cocotb.start_soon(Clock(dut.clk, 16.668, unit="ns").start())
        dut.ena.value = 1
        dut.ui_in.value = 1 << CSN
        dut.uio_ext_low.value = 0
        dut.uio_ext_oe.value = 0
        dut.uio_ext_val.value = 0
        dut.uio_ext_wpd.value = 0
        dut.session_active.value = 0
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 8)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 4)
        return SessionLockedHost(dut)

    async def _boot_demo1_i2c(dut) -> SessionLockedHost:
        """Boot identical Demo 1 hardened I2C VLIW + Byte-Engine firmware, then lock out Host SPI."""
        host = await init_dut(dut)
        i2c_asm, be_words, meta = build_demo1_i2c_programs()

        # Pre-session boot: load VLIW I2C Controller + Byte-Engine Supervisor ONCE
        await host.write(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9) | (1 << 10) | (1 << 11))
        tdm_cfg, w0, w1 = D.pack_wheel([0, 1, 2, 3])
        await host.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await host.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

        await host.write(D.code_addr_lo(0, 0), i2c_asm.to_u16_words())
        await host.write(D.thr_csr(0, D.T_PC_CFG), meta["tx_pc"])
        await host.write(D.thr_csr(0, D.T_DIV), I2C_DIV)
        # 8-bit TX, 1-bit RX (ACK/NACK), MSB-first
        await host.write(D.thr_csr(0, D.T_SHIFT), (7 << 0) | (0 << 4) | (0 << 8))
        # Open-drain on lanes 0 & 1 (od_mask=0x3), init_out=0x3 (released), init_oe=0x3
        await host.write(D.thr_csr(0, D.T_LANECFG), (0x3 << 8) | (0x3 << 4) | 0x3)
        # lane 0 input = uio[1] (SDA), lane 1 input = uio[0] (SCL)
        await host.write(D.thr_csr(0, D.T_LANEIN0), (I2C_SCL_PIN << 8) | I2C_SDA_PIN)
        # Crossbar outputs: uio[0]=SCL (T0 lane 1), uio[1]=SDA (T0 lane 0)
        await host.write(D.csr_addr(D.PINSEL_BASE + I2C_SCL_PIN), (1 << 4) | (0 << 2) | 1)
        await host.write(D.csr_addr(D.PINSEL_BASE + I2C_SDA_PIN), (1 << 4) | (0 << 2) | 0)

        # Load Byte-Engine Supervisor into SRAM #3
        await host.write(D.BE_SRAM_BASE, be_words)

        # Launch Byte-Engine, then LOCK OUT Host SPI for the entire autonomous session!
        await host.write(D.csr_addr(D.G_CTRL), 1 << 8)
        host.lock_for_session()
        dut.session_active.value = 1
        return host

    @cocotb.test()
    async def sim_i2c_hang_recovery(dut):
        """Demo 1: Autonomous Hung-I2C Bus Auto-Recovery (0 host SPI during hang + recovery + retry)."""
        host = await _boot_demo1_i2c(dut)

        # External reactive buggy I2C sensor on uio[0]=SCL, uio[1]=SDA (open-drain pull-down)
        wedged_once = False
        state = "IDLE"
        prev_scl = 1
        prev_sda = 1
        bit_cnt = 0
        shift = 0
        byte_idx = 0
        rec_scl_rises = 0
        attempt2_rx: List[int] = []

        async def buggy_i2c_sensor():
            nonlocal wedged_once, state, prev_scl, prev_sda, bit_cnt, shift, byte_idx, rec_scl_rises
            while True:
                await RisingEdge(dut.clk)
                uin = int(dut.uio_in.value)
                scl = (uin >> I2C_SCL_PIN) & 1
                sda = (uin >> I2C_SDA_PIN) & 1

                is_start = (scl == 1 and prev_scl == 1 and prev_sda == 1 and sda == 0)
                is_stop = (scl == 1 and prev_scl == 1 and prev_sda == 0 and sda == 1)
                scl_rise = (prev_scl == 0 and scl == 1)
                scl_fall = (prev_scl == 1 and scl == 0)

                if state == "STUCK_LOW":
                    # Hold SDA permanently LOW until 9th SCL rising edge (1 abort + 8 recovery clocks)
                    # then release on falling edge so clock 9 sees SDA=1 and recovery STOP resets us!
                    if scl_rise:
                        rec_scl_rises += 1
                    if scl_fall and rec_scl_rises >= 9:
                        dut.uio_ext_low.value = 0
                        state = "WAIT_REC_STOP"
                elif state == "WAIT_REC_STOP":
                    if is_stop:
                        state = "IDLE"
                elif is_start:
                    state = "RX_BYTE"
                    bit_cnt = 0
                    shift = 0
                    byte_idx = 0
                    dut.uio_ext_low.value = 0
                elif is_stop:
                    state = "IDLE"
                    dut.uio_ext_low.value = 0
                elif state == "RX_BYTE":
                    if scl_rise:
                        shift = ((shift << 1) | sda) & 0xFF
                        bit_cnt += 1
                    elif scl_fall and bit_cnt == 8:
                        # ACK address 0x50 (W) and all subsequent data bytes
                        if byte_idx == 0:
                            addr_ok = ((shift >> 1) == I2C_TARGET_ADDR) and ((shift & 1) == 0)
                            if addr_ok:
                                dut.uio_ext_low.value = 1 << I2C_SDA_PIN
                                if wedged_once:
                                    attempt2_rx.append(shift)
                                state = "ACK_HOLD"
                            else:
                                state = "IDLE"
                        else:
                            dut.uio_ext_low.value = 1 << I2C_SDA_PIN
                            if wedged_once:
                                attempt2_rx.append(shift)
                            state = "ACK_HOLD"
                elif state == "ACK_HOLD":
                    if scl_fall:
                        if not wedged_once:
                            # Classic real-world I2C bus wedge: target freezes holding SDA LOW!
                            wedged_once = True
                            rec_scl_rises = 0
                            state = "STUCK_LOW"
                        else:
                            dut.uio_ext_low.value = 0
                            bit_cnt = 0
                            shift = 0
                            byte_idx += 1
                            state = "RX_BYTE"

                prev_scl = scl
                prev_sda = sda

        sensor_task = cocotb.start_soon(buggy_i2c_sensor())

        # Wait purely on external pin uo_out[6] (HOST_IRQ) for autonomous completion!
        done = False
        for _ in range(30000):
            await RisingEdge(dut.clk)
            if (int(dut.uo_out.value) >> 6) & 1:
                done = True
                break
        assert done, "Autonomous I2C recovery + retry did not assert external HOST_IRQ (uo_out[6])!"
        await ClockCycles(dut.clk, 200)
        sensor_task.cancel()

        assert host.session_txns == 0, f"Host SPI transactions during session: {host.session_txns}"
        assert wedged_once, "External I2C sensor never injected SDA-stuck-low wedge!"
        assert attempt2_rx == [(I2C_TARGET_ADDR << 1), *I2C_DATA_BYTES], (
            f"Recovered Attempt 2 sensor bytes mismatch: {attempt2_rx}"
        )

        # Post-session telemetry readback (outside session_active window)
        dut.session_active.value = 0
        await ClockCycles(dut.clk, 10)
        host.unlock_post_session()
        stat = await host.read(0x180, 5)
        assert stat[0] == 2, f"Expected 2 attempts (Attempt 1 hang + Attempt 2 retry), got {stat[0]}"
        assert stat[1] == 1, f"Expected 1 autonomous 9-clock recovery, got {stat[1]}"
        assert stat[4] == I2C_STATUS_OK, f"Unexpected Byte-Engine completion magic: 0x{stat[4]:04X}"

    @cocotb.test()
    async def sim_i2c_first_nack_clean_retry(dut):
        """Demo 1b: Well-behaved sensor NACKs only Attempt 1 address (0xA0), ACKs Attempt 2 -> exact [0xA5, 0x3C]."""
        host = await _boot_demo1_i2c(dut)

        nacked_once = False
        state = "IDLE"
        prev_scl = 1
        prev_sda = 1
        bit_cnt = 0
        shift = 0
        byte_idx = 0
        attempt1_addr: List[int] = []
        attempt2_rx: List[int] = []

        async def first_nack_sensor():
            nonlocal nacked_once, state, prev_scl, prev_sda, bit_cnt, shift, byte_idx
            while True:
                await RisingEdge(dut.clk)
                uin = int(dut.uio_in.value)
                scl = (uin >> I2C_SCL_PIN) & 1
                sda = (uin >> I2C_SDA_PIN) & 1

                is_start = (scl == 1 and prev_scl == 1 and prev_sda == 1 and sda == 0)
                is_stop = (scl == 1 and prev_scl == 1 and prev_sda == 0 and sda == 1)
                scl_rise = (prev_scl == 0 and scl == 1)
                scl_fall = (prev_scl == 1 and scl == 0)

                if is_start:
                    state = "RX_BYTE"
                    bit_cnt = 0
                    shift = 0
                    byte_idx = 0
                    dut.uio_ext_low.value = 0
                elif is_stop:
                    state = "IDLE"
                    dut.uio_ext_low.value = 0
                elif state == "RX_BYTE":
                    if scl_rise:
                        shift = ((shift << 1) | sda) & 0xFF
                        bit_cnt += 1
                    elif scl_fall and bit_cnt == 8:
                        if byte_idx == 0:
                            addr_ok = ((shift >> 1) == I2C_TARGET_ADDR) and ((shift & 1) == 0)
                            if addr_ok and not nacked_once:
                                # Busy/refused on first address attempt: NACK (keep SDA released HIGH)!
                                nacked_once = True
                                attempt1_addr.append(shift)
                                dut.uio_ext_low.value = 0
                                state = "IDLE"
                            elif addr_ok:
                                dut.uio_ext_low.value = 1 << I2C_SDA_PIN
                                attempt2_rx.append(shift)
                                state = "ACK_HOLD"
                            else:
                                state = "IDLE"
                        else:
                            dut.uio_ext_low.value = 1 << I2C_SDA_PIN
                            attempt2_rx.append(shift)
                            state = "ACK_HOLD"
                elif state == "ACK_HOLD":
                    if scl_fall:
                        dut.uio_ext_low.value = 0
                        bit_cnt = 0
                        shift = 0
                        byte_idx += 1
                        state = "RX_BYTE"

                prev_scl = scl
                prev_sda = sda

        sensor_task = cocotb.start_soon(first_nack_sensor())

        done = False
        for _ in range(30000):
            await RisingEdge(dut.clk)
            if (int(dut.uo_out.value) >> 6) & 1:
                done = True
                break
        assert done, "First-NACK clean retry did not assert external HOST_IRQ (uo_out[6])!"
        await ClockCycles(dut.clk, 200)
        sensor_task.cancel()

        assert host.session_txns == 0, f"Host SPI transactions during session: {host.session_txns}"
        assert nacked_once, "Sensor never injected first-attempt address NACK!"
        assert attempt1_addr == [(I2C_TARGET_ADDR << 1)], f"Unexpected Attempt 1 addr: {attempt1_addr}"
        assert attempt2_rx == [(I2C_TARGET_ADDR << 1), *I2C_DATA_BYTES], (
            f"Stale TX FIFO bytes leaked onto Attempt 2! exp={[I2C_TARGET_ADDR << 1, *I2C_DATA_BYTES]}, got={attempt2_rx}"
        )

        # Post-session telemetry readback (outside session_active window)
        dut.session_active.value = 0
        await ClockCycles(dut.clk, 10)
        host.unlock_post_session()
        stat = await host.read(0x180, 5)
        assert stat[0] == 2, f"Expected 2 attempts (Attempt 1 NACK + Attempt 2 clean retry), got {stat[0]}"
        assert stat[1] == 0, f"Expected 0 9-clock recoveries on clean address NACK, got {stat[1]}"
        assert stat[4] == I2C_STATUS_OK, f"Expected 0xACED status, got 0x{stat[4]:04X}"
        Path("i2c_meta.json").write_text(
            json.dumps({
                "attempts": stat[0],
                "recoveries": stat[1],
                "status_hex": f"0x{stat[4]:04X}",
                "sensor_attempt1_addr_hex": [f"0x{b:02X}" for b in attempt1_addr],
                "sensor_attempt2_frame_hex": [f"0x{b:02X}" for b in attempt2_rx],
                "sensor_attempt2_payload_hex": [f"0x{b:02X}" for b in attempt2_rx[1:]],
            }, indent=2) + "\n",
            encoding="utf-8",
        )

    @cocotb.test()
    async def sim_i2c_stuck_scl_bounded_abort(dut):
        """Demo 1c: Faulty bus holds SCL permanently LOW -> bounded abort, SDA released Hi-Z, status!=0xACED, HOST_IRQ."""
        host = await _boot_demo1_i2c(dut)

        scl_clamped = False
        sda_was_low_during_clamp = False

        async def stuck_scl_fault_bus():
            nonlocal scl_clamped, sda_was_low_during_clamp
            prev_scl = 1
            prev_sda = 1
            saw_start = False
            scl_falls = 0
            while True:
                await RisingEdge(dut.clk)
                uin = int(dut.uio_in.value)
                uoe = int(dut.uio_oe.value)
                scl = (uin >> I2C_SCL_PIN) & 1
                sda = (uin >> I2C_SDA_PIN) & 1

                if scl == 1 and prev_scl == 1 and prev_sda == 1 and sda == 0:
                    saw_start = True
                if saw_start and prev_scl == 1 and scl == 0:
                    scl_falls += 1
                    # Clamp SCL permanently LOW on 2nd SCL falling edge (bit 6 of 0xA0 drives SDA=0!)
                    if scl_falls == 2 and not scl_clamped:
                        dut.uio_ext_low.value = 1 << I2C_SCL_PIN
                        scl_clamped = True
                if scl_clamped and ((uoe >> I2C_SDA_PIN) & 1) == 1 and sda == 0:
                    sda_was_low_during_clamp = True

                prev_scl = scl
                prev_sda = sda

        fault_task = cocotb.start_soon(stuck_scl_fault_bus())

        # Must terminate in bounded time (no infinite hang!) and assert HOST_IRQ (uo_out[6])
        done = False
        for _ in range(15000):
            await RisingEdge(dut.clk)
            if (int(dut.uo_out.value) >> 6) & 1:
                done = True
                break
        assert done, "Stuck-SCL fault caused infinite hang — HOST_IRQ (uo_out[6]) never asserted!"
        await ClockCycles(dut.clk, 100)

        # At abort: chip MUST have released BOTH SCL and SDA to Hi-Z (oe=0) and SDA MUST be HIGH!
        uoe_at_abort = int(dut.uio_oe.value) & 0x3
        uin_at_abort = int(dut.uio_in.value) & 0x3
        assert uoe_at_abort == 0, f"Chip left I2C pin driven at stuck-SCL abort: uio_oe[1:0]=0b{uoe_at_abort:02b}"
        assert ((uin_at_abort >> I2C_SDA_PIN) & 1) == 1, f"SDA not released HIGH at abort: uio_in[1:0]=0b{uin_at_abort:02b}"
        assert ((uin_at_abort >> I2C_SCL_PIN) & 1) == 0, "Expected external fault still holding SCL LOW"

        fault_task.cancel()
        assert host.session_txns == 0, f"Host SPI transactions during session: {host.session_txns}"
        assert scl_clamped, "External stuck-SCL fault was never injected!"
        assert sda_was_low_during_clamp, "Expected master driving SDA=0 during stuck-SCL clamp before release!"

        # Post-session SRAM #3 telemetry readback (outside session_active window)
        dut.session_active.value = 0
        await ClockCycles(dut.clk, 10)
        host.unlock_post_session()
        stat = await host.read(0x180, 5)
        assert stat[4] != I2C_STATUS_OK, f"Stuck-SCL abort falsely reported success 0x{stat[4]:04X}!"
        assert stat[4] == I2C_STATUS_SCL_TIMEOUT, (
            f"Expected explicit stuck-SCL timeout status 0x{I2C_STATUS_SCL_TIMEOUT:04X}, got 0x{stat[4]:04X}"
        )
        Path("i2c_meta.json").write_text(
            json.dumps({
                "attempts": stat[0],
                "recoveries": stat[1],
                "status_hex": f"0x{stat[4]:04X}",
                "status_is_explicit_failure": (stat[4] != I2C_STATUS_OK),
                "uio_oe_at_abort": uoe_at_abort,
                "sda_released_high_at_abort": bool((uin_at_abort >> I2C_SDA_PIN) & 1),
                "sda_was_driven_low_during_clamp": sda_was_low_during_clamp,
            }, indent=2) + "\n",
            encoding="utf-8",
        )


    async def _run_xbar_permutation(dut, perm: Tuple[int, int, int, int]):
        """Demo 2: Run identical firmware across scrambled cable `perm = (p_mosi, p_sclk, p_miso, p_csn)`."""
        p_mosi, p_sclk, p_miso, p_csn = perm
        host = await init_dut(dut)
        spi_asm, be_words = build_demo2_xbar_programs()

        # Pre-session boot: load IDENTICAL firmware with ZERO knowledge of `perm`!
        await host.write(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9) | (1 << 10) | (1 << 11))
        tdm_cfg, w0, w1 = D.pack_wheel([0, 1, 2, 3])
        await host.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await host.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

        # Load unmodified Thread 0 SPI Mode 0 binary (PINSEL[0..3] left 0 = Hi-Z, T0_LANEIN1 left 0!)
        await host.write(D.code_addr_lo(0, 0), spi_asm.to_u16_words())
        await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(0, D.T_DIV), XBAR_SPI_DIV)
        await host.write(D.thr_csr(0, D.T_SHIFT), (7 << 0) | (7 << 4) | (0 << 8))
        await host.write(D.thr_csr(0, D.T_LANECFG), 0x0B80)
        await host.write(D.thr_csr(0, D.T_LANEIN1), 0)  # Deliberately 0 — BE must discover p_miso!
        # Thread 1 stays STOPPED; pre-load lane 0 = (out=0, oe=1) as Byte-Engine single-wire probe driver
        await host.write(D.thr_csr(1, D.T_LANECFG), 0x0100)
        for p in range(4):
            await host.write(D.csr_addr(D.PINSEL_BASE + p), 0)

        # Load Byte-Engine cable auto-discovery binary into SRAM #3
        await host.write(D.BE_SRAM_BASE, be_words)

        # Launch Byte-Engine, then LOCK OUT Host SPI for discovery + crossbar reconfig + SPI transfer!
        await host.write(D.csr_addr(D.G_CTRL), 1 << 8)
        host.lock_for_session()
        dut.session_active.value = 1

        peer_mosi_rx: List[int] = []

        async def scrambled_remote_peer():
            # Remote peer drives ONLY p_miso (`uio_ext_oe = 1 << p_miso`); p_mosi/p_sclk/p_csn are inputs.
            dut.uio_ext_oe.value = 1 << p_miso
            dut.uio_ext_val.value = 1 << p_miso

            # Phase 1: Discovery Beacon + Deterministic Echo Responder
            probed_mask = 0
            beacon_cnt = 0
            beacon_lvl = 1

            while probed_mask != 0b111:
                await RisingEdge(dut.clk)
                uin = int(dut.uio_in.value)
                mosi_v = (uin >> p_mosi) & 1
                sclk_v = (uin >> p_sclk) & 1
                csn_v = (uin >> p_csn) & 1

                trig_pin = None
                n_pulses = 0
                bit_flag = 0
                if mosi_v == 0:
                    trig_pin, n_pulses, bit_flag = p_mosi, 1, 0b001
                elif sclk_v == 0:
                    trig_pin, n_pulses, bit_flag = p_sclk, 2, 0b010
                elif csn_v == 0:
                    trig_pin, n_pulses, bit_flag = p_csn, 3, 0b100

                if trig_pin is not None:
                    # 120-clk HIGH sync preamble
                    dut.uio_ext_val.value = 1 << p_miso
                    await ClockCycles(dut.clk, 120)
                    # Deterministic N-pulse echo on MISO (80 clks LOW, 80 clks HIGH each)
                    for _ in range(n_pulses):
                        dut.uio_ext_val.value = 0
                        await ClockCycles(dut.clk, 80)
                        dut.uio_ext_val.value = 1 << p_miso
                        await ClockCycles(dut.clk, 80)
                    # Wait until probed pin is released back HIGH
                    while ((int(dut.uio_in.value) >> trig_pin) & 1) == 0:
                        await RisingEdge(dut.clk)
                    probed_mask |= bit_flag
                    dut.uio_ext_val.value = 1 << p_miso
                else:
                    if probed_mask == 0:
                        beacon_cnt += 1
                        if beacon_cnt >= 80:
                            beacon_cnt = 0
                            beacon_lvl ^= 1
                            dut.uio_ext_val.value = beacon_lvl << p_miso
                    else:
                        dut.uio_ext_val.value = 1 << p_miso

            # Phase 3: Standard Full-Duplex SPI Mode 0 Target on the scrambled cable
            dut.uio_ext_oe.value = 0
            dut.uio_ext_val.value = 0
            prev_cs = 1
            prev_sclk = 0
            active = False
            bit_idx = 0
            byte_idx = 0
            cur_mosi = 0

            while True:
                await RisingEdge(dut.clk)
                uin = int(dut.uio_in.value)
                cs = (uin >> p_csn) & 1
                sclk = (uin >> p_sclk) & 1
                mosi = (uin >> p_mosi) & 1

                if prev_cs == 1 and cs == 0:
                    active = True
                    bit_idx = 0
                    byte_idx = 0
                    cur_mosi = 0
                    miso_b = (XBAR_RX_PAYLOAD[0] >> 7) & 1
                    dut.uio_ext_oe.value = 1 << p_miso
                    dut.uio_ext_val.value = miso_b << p_miso
                elif prev_cs == 0 and cs == 1:
                    active = False
                    dut.uio_ext_oe.value = 0
                    dut.uio_ext_val.value = 0
                elif active:
                    if prev_sclk == 0 and sclk == 1:
                        # SPI Mode 0 rising edge: sample MOSI
                        cur_mosi = ((cur_mosi << 1) | mosi) & 0xFF
                        bit_idx += 1
                        if bit_idx == 8:
                            peer_mosi_rx.append(cur_mosi)
                            cur_mosi = 0
                            bit_idx = 0
                            byte_idx += 1
                    elif prev_sclk == 1 and sclk == 0:
                        # SPI Mode 0 falling edge: shift out next MISO bit
                        if byte_idx < len(XBAR_RX_PAYLOAD):
                            miso_b = (XBAR_RX_PAYLOAD[byte_idx] >> (7 - bit_idx)) & 1
                            dut.uio_ext_val.value = miso_b << p_miso

                prev_cs = cs
                prev_sclk = sclk

        peer_task = cocotb.start_soon(scrambled_remote_peer())

        # Wait purely on external pin uo_out[6] (HOST_IRQ) for autonomous completion!
        done = False
        for _ in range(20000):
            await RisingEdge(dut.clk)
            if (int(dut.uo_out.value) >> 6) & 1:
                done = True
                break
        assert done, f"Autonomous crossbar discovery for perm {perm} did not assert HOST_IRQ!"
        await ClockCycles(dut.clk, 150)
        peer_task.cancel()

        assert host.session_txns == 0, f"Host SPI transactions during session: {host.session_txns}"
        assert peer_mosi_rx == XBAR_TX_PAYLOAD, (
            f"Scrambled peer MOSI mismatch for perm {perm}: exp {XBAR_TX_PAYLOAD}, got {peer_mosi_rx}"
        )

        # Post-session verification of on-chip discovered CSRs & telemetry (outside session_active)
        dut.session_active.value = 0
        await ClockCycles(dut.clk, 10)
        host.unlock_post_session()
        stat = await host.read(0x180, 12)
        discovered = (stat[0], stat[1], stat[2], stat[3])
        rx_bytes = [stat[4], stat[5], stat[6], stat[7]]
        assert discovered == perm, f"Discovered pin map mismatch: exp {perm}, got {discovered}"
        assert rx_bytes == XBAR_RX_PAYLOAD, f"On-chip MISO RX mismatch: exp {XBAR_RX_PAYLOAD}, got {rx_bytes}"
        assert stat[8] == 0xD15C, f"Unexpected discovery completion magic: 0x{stat[8]:04X}"
        # Confirm hardware PINSEL & T0_LANEIN1 CSRs were genuinely self-reprogrammed by Byte-Engine
        pinsel_vals = [await host.read(D.csr_addr(D.PINSEL_BASE + p)) for p in range(4)]
        lanein1_val = await host.read(D.thr_csr(0, D.T_LANEIN1))
        assert pinsel_vals[p_mosi] == 0x10, f"PINSEL[p_mosi] wrong: {pinsel_vals}"
        assert pinsel_vals[p_sclk] == 0x11, f"PINSEL[p_sclk] wrong: {pinsel_vals}"
        assert pinsel_vals[p_miso] == 0x00, f"PINSEL[p_miso] must be 0 (Hi-Z): {pinsel_vals}"
        assert pinsel_vals[p_csn] == 0x13, f"PINSEL[p_csn] wrong: {pinsel_vals}"
        assert (lanein1_val & 0x1F) == p_miso, f"T0_LANEIN1 wrong: 0x{lanein1_val:04X} vs p_miso={p_miso}"

    @cocotb.test()
    async def sim_xbar_perm_2031(dut):
        await _run_xbar_permutation(dut, (2, 0, 3, 1))

    @cocotb.test()
    async def sim_xbar_perm_3210(dut):
        await _run_xbar_permutation(dut, (3, 2, 1, 0))

    @cocotb.test()
    async def sim_xbar_perm_1302(dut):
        await _run_xbar_permutation(dut, (1, 3, 0, 2))


# =============================================================================
# Pure External-Pin VCD Parser, Sigrok-CLI Runner & Protocol Oracles
# =============================================================================
def parse_vcd_external_pins(vcd_path: Path) -> Dict[str, List[int]]:
    """Sample ONLY external top-level pins on rising clk (zero internal signals)."""
    wanted = {
        "clk", "rst_n", "ui_in", "uio_in", "uio_out", "uio_oe",
        "uio_contention", "uo_out", "session_active",
    }
    id_to_name: Dict[str, str] = {}
    scope_stack: List[str] = []
    values: Dict[str, int] = {k: 0 for k in wanted}
    valid_flags: Dict[str, bool] = {k: False for k in wanted}
    samples: Dict[str, List[int]] = {k: [] for k in wanted if k != "clk"}

    in_defs = True
    prev_clk = 0

    with vcd_path.open("r", encoding="utf-8", errors="replace") as fh:
        for raw_line in fh:
            line = raw_line.strip()
            if not line:
                continue
            if in_defs:
                if line.startswith("$scope"):
                    parts = line.split()
                    if len(parts) >= 3:
                        scope_stack.append(parts[2])
                elif line.startswith("$upscope"):
                    if scope_stack:
                        scope_stack.pop()
                elif line.startswith("$var"):
                    parts = line.split()
                    if len(parts) >= 5 and scope_stack == ["tb_autonomous_demos"]:
                        sym = parts[3]
                        ref = parts[4].split("[")[0]
                        if ref in wanted:
                            id_to_name[sym] = ref
                elif line.startswith("$enddefinitions"):
                    in_defs = False
                continue

            c0 = line[0]
            if c0 == "#":
                cur_clk = values["clk"]
                if prev_clk == 0 and cur_clk == 1 and valid_flags["rst_n"] and values["rst_n"] == 1:
                    for k in samples:
                        samples[k].append(values[k])
                prev_clk = cur_clk
            elif c0 in ("0", "1", "x", "X", "z", "Z"):
                name = id_to_name.get(line[1:])
                if name is not None:
                    if c0 in ("0", "1"):
                        values[name] = 1 if c0 == "1" else 0
                        valid_flags[name] = True
                    else:
                        values[name] = 0
                        valid_flags[name] = False
            elif c0 in ("b", "B"):
                sp = line.find(" ")
                if sp != -1:
                    bits = line[1:sp]
                    name = id_to_name.get(line[sp + 1 :])
                    if name is not None:
                        clean = bits.replace("x", "0").replace("X", "0").replace("z", "0").replace("Z", "0")
                        values[name] = int(clean, 2) if clean else 0
                        valid_flags[name] = ("x" not in bits.lower() and "z" not in bits.lower())

    if prev_clk == 0 and values["clk"] == 1 and valid_flags["rst_n"] and values["rst_n"] == 1:
        for k in samples:
            samples[k].append(values[k])
    return samples


def verify_zero_host_spi_from_vcd(samples: Dict[str, List[int]]) -> Dict[str, int]:
    """Verify purely from external ui_in[7:6] pins that Host SPI stayed 100% idle during session."""
    ui = samples["ui_in"]
    sess = samples["session_active"]
    session_cycles = 0
    csn_low_cycles = 0
    sck_high_cycles = 0
    spi_txns = 0
    prev_csn = 1
    for v, s in zip(ui, sess):
        if not s:
            prev_csn = (v >> 6) & 1
            continue
        session_cycles += 1
        csn = (v >> 6) & 1
        sck = (v >> 7) & 1
        if csn == 0:
            csn_low_cycles += 1
            if prev_csn == 1:
                spi_txns += 1
        if sck == 1:
            sck_high_cycles += 1
        prev_csn = csn
    return {
        "session_cycles": session_cycles,
        "host_spi_transactions_during_session": spi_txns,
        "csn_low_cycles_during_session": csn_low_cycles,
        "sck_high_cycles_during_session": sck_high_cycles,
    }


def write_sigrok_csv(csv_path: Path, channel_names: Sequence[str], rows: Sequence[Sequence[int]]) -> None:
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    lines = [",".join(channel_names)]
    for row in rows:
        lines.append(",".join("1" if v else "0" for v in row))
    csv_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def run_sigrok(
    csv_path: Path,
    protocol_spec: str,
    annotations: Optional[str] = None,
    samplerate: int = SYS_CLK_HZ,
) -> List[str]:
    cmd = [
        SIGROK_CLI,
        "-i", str(csv_path),
        "-I", f"csv:header=true:samplerate={samplerate}",
        "-P", protocol_spec,
    ]
    if annotations:
        cmd += ["-A", annotations]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
    if p.returncode != 0:
        raise RuntimeError(
            f"sigrok-cli failed (rc={p.returncode}): {' '.join(cmd)}\n"
            f"stdout: {p.stdout[-800:]}\nstderr: {p.stderr[-800:]}"
        )
    return [ln.strip() for ln in p.stdout.splitlines() if ln.strip()]


# =============================================================================
# Live RTL Compilation + Parallel Execution Cache
# =============================================================================
_SIM_CACHE: Dict[str, Any] = {}
_REPORT_RESULTS: Dict[str, Any] = {}
_START_TIME = time.monotonic()


def _cocotb_cfg(*args: str) -> str:
    return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *args], text=True).strip()


def _ensure_live_rtl_vcds() -> Dict[str, Path]:
    if "error" in _SIM_CACHE:
        raise _SIM_CACHE["error"]
    if "vcds" in _SIM_CACHE:
        return _SIM_CACHE["vcds"]
    try:
        return _run_all_live_rtl_vcds()
    except Exception as exc:
        _SIM_CACHE["error"] = exc
        raise


def _run_all_live_rtl_vcds() -> Dict[str, Path]:
    WORK_DIR.mkdir(parents=True, exist_ok=True)
    tb_v = WORK_DIR / "tb_autonomous_demos.v"
    tb_v.write_text(TB_AUTONOMOUS_VERILOG, encoding="utf-8")
    vvp_path = WORK_DIR / "tb_autonomous_demos.vvp"

    sources = [
        _SRAM_DIR / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
        _SRAM_DIR / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
        _V01_SRC / "braavos_host_spi.v",
        _V01_SRC / "braavos_fifo.v",
        _V01_SRC / "braavos_crc.v",
        _V01_SRC / "braavos_byte_engine.v",
        _RTL_DIR / "braavos_v02_barrel_core.v",
        _RTL_DIR / "braavos_v02_pin_fe.v",
        _RTL_DIR / "braavos_v02_la_fuzzer.v",
        _RTL_DIR / "braavos_v02_dpll.v",
        _RTL_DIR / "ext1_pin_glitch_filter.v",
        _RTL_DIR / "ext2_thread_xbar_dma.v",
        _RTL_DIR / "ext3_tcam_auto_fuzzer.v",
        _RTL_DIR / "braavos_pair.v",
        _RTL_DIR / "braavos_v02_top.v",
        tb_v,
    ]
    subprocess.run(
        [
            "iverilog", "-g2005", "-DFUNCTIONAL", "-DSIM",
            f"-I{_RTL_DIR}", "-s", "tb_autonomous_demos",
            "-o", str(vvp_path),
            *[str(s) for s in sources],
        ],
        check=True,
        capture_output=True,
        text=True,
    )

    vpi_entry = _cocotb_cfg("--lib-entry", "vpi", "icarus")
    libpython = _cocotb_cfg("--libpython")
    pygpi_ep = _cocotb_cfg("--pygpi-entry-point")
    pybin = _cocotb_cfg("--python-bin")

    scenarios = [
        "sim_i2c_hang_recovery",
        "sim_i2c_first_nack_clean_retry",
        "sim_i2c_stuck_scl_bounded_abort",
        "sim_xbar_perm_2031",
        "sim_xbar_perm_3210",
        "sim_xbar_perm_1302",
    ]

    def _run_one(name: str) -> Tuple[str, Path]:
        scen_dir = WORK_DIR / name
        scen_dir.mkdir(parents=True, exist_ok=True)
        env = os.environ.copy()
        env["PYGPI_PYTHON_BIN"] = pybin
        env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
        env["AUTODEMO_COCOTB"] = "1"
        env["COCOTB_TEST_MODULES"] = "test_autonomous_demos_v037"
        env["COCOTB_TOPLEVEL"] = "tb_autonomous_demos"
        env["COCOTB_TEST_FILTER"] = f"{name}$"
        env["COCOTB_RESULTS_FILE"] = str(scen_dir / "results.xml")
        env["COCOTB_LOG_LEVEL"] = "WARNING"
        env["PYTHONPATH"] = f"{_THIS_DIR}:{_SW_DIR}:{_V01_SW_DIR}:{env.get('PYTHONPATH', '')}"
        p = subprocess.run(
            ["vvp", "-m", vpi_entry, str(vvp_path)],
            cwd=scen_dir,
            env=env,
            capture_output=True,
            text=True,
            timeout=60,
        )
        vcd = scen_dir / "demo.vcd"
        if p.returncode != 0 or not vcd.exists():
            raise RuntimeError(f"Scenario {name} failed (rc={p.returncode}):\n{p.stdout[-800:]}\n{p.stderr[-800:]}")
        xml_txt = (scen_dir / "results.xml").read_text(encoding="utf-8")
        if "<failure" in xml_txt or "<error" in xml_txt:
            raise RuntimeError(f"Cocotb scenario {name} reported failure:\n{xml_txt[-800:]}")
        return name, vcd

    vcds: Dict[str, Path] = {}
    with concurrent.futures.ThreadPoolExecutor(max_workers=len(scenarios)) as pool:
        futs = [pool.submit(_run_one, s) for s in scenarios]
        for fut in concurrent.futures.as_completed(futs):
            name, vcd = fut.result()
            vcds[name] = vcd

    _SIM_CACHE["vcds"] = vcds
    return vcds


def _get_samples(scen_name: str) -> Dict[str, List[int]]:
    key = f"samples:{scen_name}"
    if key not in _SIM_CACHE:
        vcds = _ensure_live_rtl_vcds()
        _SIM_CACHE[key] = parse_vcd_external_pins(vcds[scen_name])
    return _SIM_CACHE[key]


def _get_i2c_meta(scen_name: str) -> Dict[str, Any]:
    _ensure_live_rtl_vcds()
    meta_path = WORK_DIR / scen_name / "i2c_meta.json"
    return json.loads(meta_path.read_text(encoding="utf-8"))


def _get_tool_version(cmd: List[str]) -> str:
    try:
        out = subprocess.check_output(cmd, text=True, stderr=subprocess.STDOUT, timeout=10)
        return out.splitlines()[0].strip() if out else "unknown"
    except Exception:
        return "unknown"


def _write_summary_json() -> None:
    if not _REPORT_RESULTS:
        return
    RESULTS_JSON.parent.mkdir(parents=True, exist_ok=True)
    demos = _REPORT_RESULTS
    total = len(demos)
    passed = sum(1 for v in demos.values() if v.get("pass"))
    payload = {
        "suite": "v0.3.7 Zero-RTL Autonomous Hardware Showcase Demos (Frozen v0.3.3 RTL)",
        "sys_clk_hz": SYS_CLK_HZ,
        "tools": {
            "sigrok_cli": _get_tool_version([SIGROK_CLI, "--version"]),
            "iverilog": _get_tool_version(["iverilog", "-V"]),
        },
        "summary": {
            "total": total,
            "passed": passed,
            "failed": total - passed,
            "all_pass": (total > 0 and passed == total),
            "elapsed_seconds": round(time.monotonic() - _START_TIME, 3),
        },
        "demos": demos,
    }
    RESULTS_JSON.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")


atexit.register(_write_summary_json)


# =============================================================================
# Demo 1 Verification: 100% Autonomous Hung-I2C Bus Auto-Recovery + sigrok-cli
# =============================================================================
def test_autonomous_i2c_hang_recovery_sigrok():
    """Verify autonomous on-chip I2C hang detection, 9-clock recovery + STOP, and Attempt 2 retry via sigrok-cli."""
    samples = _get_samples("sim_i2c_hang_recovery")

    # 1. Strict hardware open-drain rule !(uio_oe & uio_out) across ENTIRE trace on uio[0]=SCL, uio[1]=SDA
    od_violations = sum(
        1 for o, e in zip(samples["uio_out"], samples["uio_oe"]) if ((o & e) & 0x3) != 0
    )
    assert od_violations == 0, f"I2C open-drain violation !(oe & out) on {od_violations} cycles!"

    # 2. Verify strictly ZERO host SPI transactions during the entire autonomous hang + recovery + retry session
    spi_stats = verify_zero_host_spi_from_vcd(samples)
    assert spi_stats["session_cycles"] > 1000, f"Session too short: {spi_stats}"
    assert spi_stats["host_spi_transactions_during_session"] == 0, f"Host SPI touched bus: {spi_stats}"
    assert spi_stats["csn_low_cycles_during_session"] == 0, f"Host CSN went low: {spi_stats}"
    assert spi_stats["sck_high_cycles_during_session"] == 0, f"Host SCK toggled: {spi_stats}"

    # 3. Extract session-only external bus trace (SCL=uio_in[0], SDA=uio_in[1], HOST_IRQ=uo_out[6])
    sess_idxs = [i for i, s in enumerate(samples["session_active"]) if s]
    s_lo, s_hi = sess_idxs[0], sess_idxs[-1] + 1
    scl = [(samples["uio_in"][i] >> I2C_SCL_PIN) & 1 for i in range(s_lo, s_hi)]
    sda = [(samples["uio_in"][i] >> I2C_SDA_PIN) & 1 for i in range(s_lo, s_hi)]
    hirq = [(samples["uo_out"][i] >> 6) & 1 for i in range(s_lo, s_hi)]
    n = len(scl)

    assert any(hirq), "External HOST_IRQ (uo_out[6]) never asserted during session!"
    hirq_rise = next(i for i, v in enumerate(hirq) if v == 1)

    # Locate all I2C START and STOP conditions purely from external pins
    starts = [i for i in range(1, n) if scl[i] == 1 and scl[i - 1] == 1 and sda[i - 1] == 1 and sda[i] == 0]
    stops = [i for i in range(1, n) if scl[i] == 1 and scl[i - 1] == 1 and sda[i - 1] == 0 and sda[i] == 1]

    # Expect: START #1 (Attempt 1), STOP #1 (end of 9-clock recovery), START #2 (Attempt 2), STOP #2 (Attempt 2 end)
    assert len(starts) == 2, f"Expected 2 I2C STARTs (Attempt 1 + Attempt 2), found {len(starts)} at {starts}"
    assert len(stops) == 2, f"Expected 2 I2C STOPs (Recovery STOP + Attempt 2 STOP), found {len(stops)} at {stops}"
    attempt1_start, attempt2_start = starts[0], starts[1]
    rec_stop, attempt2_stop = stops[0], stops[1]
    assert attempt1_start < rec_stop < attempt2_start < attempt2_stop < hirq_rise

    # Count SCL rising edges between attempt1_start and rec_stop:
    #   - [0..8]   : 9 clocks of Attempt 1 address 0x50 + ACK
    #   - [9]      : 10th clock (Attempt 1 bit 7 of 0xA5 where stuck-SDA fault is detected)
    #   - [10..18] : 9 autonomous NXP UM10204 recovery SCL clocks (SDA released by 9th clock!)
    #   - [19]     : SCL rising edge of the Recovery STOP condition (SDA=0 -> SCL=1 -> SDA=1)
    a1_scl_rises = [i for i in range(attempt1_start + 1, rec_stop) if scl[i - 1] == 0 and scl[i] == 1]
    assert len(a1_scl_rises) == 20, (
        f"Expected 10 Attempt-1 + 9 Recovery + 1 Recovery-STOP SCL rises (20 total), got {len(a1_scl_rises)}"
    )
    hang_detect_cyc = a1_scl_rises[9]       # 10th rising edge (bit 7 of 0xA5 where SDA is stuck LOW)
    rec_first_scl_rise = a1_scl_rises[10]   # 1st of the 9 autonomous recovery SCL clocks
    rec_last_scl_rise = a1_scl_rises[18]    # 9th of the 9 autonomous recovery SCL clocks
    rec_stop_scl_rise = a1_scl_rises[19]    # Recovery STOP SCL rise (SDA pulled LOW for STOP setup)

    # Verify SDA was stuck LOW at hang detection & during recovery clocks 1..8, then HIGH by recovery clock 9!
    assert sda[hang_detect_cyc] == 0, "Expected SDA==0 (wedged) at Attempt 1 abort!"
    assert all(sda[c] == 0 for c in a1_scl_rises[10:18]), "Expected SDA held LOW across recovery clocks 1..8!"
    assert sda[rec_last_scl_rise] == 1, "Expected hung sensor to release SDA HIGH by 9th recovery clock!"
    assert sda[rec_stop_scl_rise] == 0, "Expected SDA==0 on Recovery STOP SCL rise before SDA release!"
    # Verify bus idle (SCL=1, SDA=1) between recovery STOP and Attempt 2 START
    assert all(scl[i] == 1 and sda[i] == 1 for i in range(rec_stop + 2, attempt2_start - 2)), (
        "Bus did not settle to clean idle (SCL=1, SDA=1) between recovery STOP and Attempt 2 START!"
    )

    recovery_cycles = rec_stop - hang_detect_cyc
    recovery_us = round(recovery_cycles * CLK_NS / 1000.0, 2)
    total_session_us = round(hirq_rise * CLK_NS / 1000.0, 2)

    # 4. Independently decode Attempt 2 from external pins ONLY using `/usr/bin/sigrok-cli -P i2c`
    a2_lo = max(rec_stop + 5, attempt2_start - 80)
    a2_hi = min(n, attempt2_stop + 80)
    a2_rows = [(scl[i], sda[i]) for i in range(a2_lo, a2_hi)]
    csv_path = WORK_DIR / "demo1_i2c_attempt2.csv"
    write_sigrok_csv(csv_path, ["scl", "sda"], a2_rows)

    sigrok_lines = run_sigrok(
        csv_path,
        "i2c:scl=scl:sda=sda:address_format=shifted",
        annotations="i2c=addr-data",
    )
    decoded_events = [ln.split(":", 1)[1].strip() for ln in sigrok_lines]
    expected_events = [
        "Start",
        "Write",
        f"Address write: {I2C_TARGET_ADDR:02X}",
        "ACK",
        f"Data write: {I2C_DATA_BYTES[0]:02X}",
        "ACK",
        f"Data write: {I2C_DATA_BYTES[1]:02X}",
        "ACK",
        "Stop",
    ]

    ok = (
        decoded_events == expected_events
        and od_violations == 0
        and spi_stats["host_spi_transactions_during_session"] == 0
    )

    _REPORT_RESULTS["demo1_autonomous_i2c_hang_recovery"] = {
        "pass": ok,
        "pins": {"SCL": f"uio[{I2C_SCL_PIN}]", "SDA": f"uio[{I2C_SDA_PIN}]"},
        "target_addr_hex": f"0x{I2C_TARGET_ADDR:02X}",
        "payload_hex": [f"0x{b:02X}" for b in I2C_DATA_BYTES],
        "host_spi_transactions_during_session": spi_stats["host_spi_transactions_during_session"],
        "csn_low_cycles_during_session": spi_stats["csn_low_cycles_during_session"],
        "sck_high_cycles_during_session": spi_stats["sck_high_cycles_during_session"],
        "open_drain_violations": od_violations,
        "recovery_scl_clocks_issued": 9,
        "sda_stuck_low_at_detect": True,
        "sda_released_by_9th_recovery_clock": True,
        "timing": {
            "attempt1_start_cycle": attempt1_start,
            "hang_detect_cycle": hang_detect_cyc,
            "recovery_first_scl_cycle": rec_first_scl_rise,
            "recovery_stop_cycle": rec_stop,
            "attempt2_start_cycle": attempt2_start,
            "attempt2_stop_cycle": attempt2_stop,
            "host_irq_assert_cycle": hirq_rise,
            "recovery_duration_cycles": recovery_cycles,
            "recovery_duration_us": recovery_us,
            "total_autonomous_session_cycles": hirq_rise,
            "total_autonomous_session_us": total_session_us,
        },
        "sigrok_decoder": "sigrok-cli -P i2c:scl=scl:sda=sda:address_format=shifted",
        "sigrok_expected_events": expected_events,
        "sigrok_decoded_events": decoded_events,
        "sigrok_raw_output": sigrok_lines,
    }

    assert decoded_events == expected_events, (
        f"sigrok-cli I2C decode mismatch:\nexp={expected_events}\ngot={decoded_events}"
    )


# =============================================================================
# Demo 1b Verification: First-Message Address NACK Clean Retry (Zero Stale TX)
# =============================================================================
def test_demo1b_i2c_first_nack_clean_retry():
    """Verify first-attempt address NACK flushes TX FIFO cleanly so Attempt 2 delivers exact [0xA5, 0x3C]."""
    samples = _get_samples("sim_i2c_first_nack_clean_retry")
    meta = _get_i2c_meta("sim_i2c_first_nack_clean_retry")

    # 1. Strict hardware open-drain rule !(uio_oe & uio_out) across ENTIRE trace
    od_violations = sum(
        1 for o, e in zip(samples["uio_out"], samples["uio_oe"]) if ((o & e) & 0x3) != 0
    )
    assert od_violations == 0, f"I2C open-drain violation !(oe & out) on {od_violations} cycles!"

    # 2. Strictly ZERO host SPI transactions during autonomous NACK + TX drain + retry session
    spi_stats = verify_zero_host_spi_from_vcd(samples)
    assert spi_stats["session_cycles"] > 1000, f"Session too short: {spi_stats}"
    assert spi_stats["host_spi_transactions_during_session"] == 0, f"Host SPI touched bus: {spi_stats}"
    assert spi_stats["csn_low_cycles_during_session"] == 0
    assert spi_stats["sck_high_cycles_during_session"] == 0

    # 3. Extract session-only external bus trace
    sess_idxs = [i for i, s in enumerate(samples["session_active"]) if s]
    s_lo, s_hi = sess_idxs[0], sess_idxs[-1] + 1
    scl = [(samples["uio_in"][i] >> I2C_SCL_PIN) & 1 for i in range(s_lo, s_hi)]
    sda = [(samples["uio_in"][i] >> I2C_SDA_PIN) & 1 for i in range(s_lo, s_hi)]
    hirq = [(samples["uo_out"][i] >> 6) & 1 for i in range(s_lo, s_hi)]
    n = len(scl)

    assert any(hirq), "External HOST_IRQ (uo_out[6]) never asserted!"
    hirq_rise = next(i for i, v in enumerate(hirq) if v == 1)

    starts = [i for i in range(1, n) if scl[i] == 1 and scl[i - 1] == 1 and sda[i - 1] == 1 and sda[i] == 0]
    stops = [i for i in range(1, n) if scl[i] == 1 and scl[i - 1] == 1 and sda[i - 1] == 0 and sda[i] == 1]
    assert len(starts) == 2, f"Expected 2 I2C STARTs (Attempt 1 NACK + Attempt 2 retry), got {starts}"
    assert len(stops) == 2, f"Expected 2 I2C STOPs (Attempt 1 STOP + Attempt 2 STOP), got {stops}"
    a1_start, a2_start = starts[0], starts[1]
    a1_stop, a2_stop = stops[0], stops[1]
    assert a1_start < a1_stop < a2_start < a2_stop < hirq_rise

    # 4. Independently decode BOTH Attempt 1 (NACK) and Attempt 2 (clean retry) via sigrok-cli -P i2c
    full_lo = max(0, a1_start - 80)
    full_hi = min(n, a2_stop + 80)
    rows = [(scl[i], sda[i]) for i in range(full_lo, full_hi)]
    csv_path = WORK_DIR / "demo1b_i2c_first_nack_retry.csv"
    write_sigrok_csv(csv_path, ["scl", "sda"], rows)

    sigrok_lines = run_sigrok(
        csv_path,
        "i2c:scl=scl:sda=sda:address_format=shifted",
        annotations="i2c=addr-data",
    )
    decoded_events = [ln.split(":", 1)[1].strip() for ln in sigrok_lines]
    expected_events = [
        # Attempt 1: refused address -> clean NACK + STOP (zero data leaked!)
        "Start",
        "Write",
        f"Address write: {I2C_TARGET_ADDR:02X}",
        "NACK",
        "Stop",
        # Attempt 2: clean retry with exact [Addr 0x50, 0xA5, 0x3C] (zero stale FIFO bytes!)
        "Start",
        "Write",
        f"Address write: {I2C_TARGET_ADDR:02X}",
        "ACK",
        f"Data write: {I2C_DATA_BYTES[0]:02X}",
        "ACK",
        f"Data write: {I2C_DATA_BYTES[1]:02X}",
        "ACK",
        "Stop",
    ]

    assert meta["status_hex"] == f"0x{I2C_STATUS_OK:04X}", f"Unexpected status: {meta}"
    assert meta["sensor_attempt2_payload_hex"] == [f"0x{b:02X}" for b in I2C_DATA_BYTES]

    ok = (
        decoded_events == expected_events
        and od_violations == 0
        and spi_stats["host_spi_transactions_during_session"] == 0
        and meta["status_hex"] == f"0x{I2C_STATUS_OK:04X}"
    )

    _REPORT_RESULTS["demo1b_i2c_first_nack_clean_retry"] = {
        "pass": ok,
        "pins": {"SCL": f"uio[{I2C_SCL_PIN}]", "SDA": f"uio[{I2C_SDA_PIN}]"},
        "target_addr_hex": f"0x{I2C_TARGET_ADDR:02X}",
        "expected_payload_hex": [f"0x{b:02X}" for b in I2C_DATA_BYTES],
        "sensor_attempt2_payload_hex": meta["sensor_attempt2_payload_hex"],
        "attempts": meta["attempts"],
        "recoveries": meta["recoveries"],
        "sram3_status_hex": meta["status_hex"],
        "host_spi_transactions_during_session": spi_stats["host_spi_transactions_during_session"],
        "open_drain_violations": od_violations,
        "timing": {
            "attempt1_start_cycle": a1_start,
            "attempt1_stop_cycle": a1_stop,
            "attempt2_start_cycle": a2_start,
            "attempt2_stop_cycle": a2_stop,
            "host_irq_assert_cycle": hirq_rise,
            "total_autonomous_session_us": round(hirq_rise * CLK_NS / 1000.0, 2),
        },
        "sigrok_decoder": "sigrok-cli -P i2c:scl=scl:sda=sda:address_format=shifted",
        "sigrok_expected_events": expected_events,
        "sigrok_decoded_events": decoded_events,
        "sigrok_raw_output": sigrok_lines,
    }

    assert decoded_events == expected_events, (
        f"sigrok-cli I2C first-NACK retry decode mismatch:\nexp={expected_events}\ngot={decoded_events}"
    )


# =============================================================================
# Demo 1c Verification: Stuck-Low SCL Bounded Watchdog Abort & Explicit Failure
# =============================================================================
def test_demo1c_i2c_stuck_scl_bounded_abort():
    """Verify permanently stuck-low SCL triggers bounded abort, SDA Hi-Z release, status!=0xACED, and HOST_IRQ."""
    samples = _get_samples("sim_i2c_stuck_scl_bounded_abort")
    meta = _get_i2c_meta("sim_i2c_stuck_scl_bounded_abort")

    # 1. Strict hardware open-drain rule !(uio_oe & uio_out) across ENTIRE trace
    od_violations = sum(
        1 for o, e in zip(samples["uio_out"], samples["uio_oe"]) if ((o & e) & 0x3) != 0
    )
    assert od_violations == 0, f"I2C open-drain violation !(oe & out) on {od_violations} cycles!"

    # 2. Strictly ZERO host SPI transactions during autonomous stuck-SCL watchdog abort session
    spi_stats = verify_zero_host_spi_from_vcd(samples)
    assert spi_stats["session_cycles"] > 500, f"Session too short: {spi_stats}"
    assert spi_stats["host_spi_transactions_during_session"] == 0, f"Host SPI touched bus: {spi_stats}"
    assert spi_stats["csn_low_cycles_during_session"] == 0
    assert spi_stats["sck_high_cycles_during_session"] == 0

    # 3. Extract session-only external bus trace
    sess_idxs = [i for i, s in enumerate(samples["session_active"]) if s]
    s_lo, s_hi = sess_idxs[0], sess_idxs[-1] + 1
    scl = [(samples["uio_in"][i] >> I2C_SCL_PIN) & 1 for i in range(s_lo, s_hi)]
    sda = [(samples["uio_in"][i] >> I2C_SDA_PIN) & 1 for i in range(s_lo, s_hi)]
    uoe = [samples["uio_oe"][i] & 0x3 for i in range(s_lo, s_hi)]
    hirq = [(samples["uo_out"][i] >> 6) & 1 for i in range(s_lo, s_hi)]

    # Bounded termination: HOST_IRQ must assert well within bounded watchdog budget!
    assert any(hirq), "External HOST_IRQ (uo_out[6]) never asserted on stuck-SCL abort!"
    hirq_rise = next(i for i, v in enumerate(hirq) if v == 1)
    assert hirq_rise < 15000, f"Stuck-SCL abort exceeded bounded cycle budget: {hirq_rise}"

    # Verify SDA WAS actively driven low during the fault and cleanly released Hi-Z (oe=0, SDA=1) at abort!
    assert any(((e >> I2C_SDA_PIN) & 1) == 1 for e in uoe[:hirq_rise]), (
        "Expected master to drive SDA=0 before stuck-SCL abort!"
    )
    assert all(e == 0 for e in uoe[hirq_rise:]), (
        f"Chip did not keep both SCL & SDA Hi-Z (oe=0) at/after abort: {set(uoe[hirq_rise:])}"
    )
    assert all(v == 1 for v in sda[hirq_rise:]), "SDA was not released HIGH at/after stuck-SCL abort!"
    assert all(v == 0 for v in scl[hirq_rise:]), "Expected external fault still clamping SCL LOW at abort!"

    assert meta["status_is_explicit_failure"] is True
    assert meta["status_hex"] == f"0x{I2C_STATUS_SCL_TIMEOUT:04X}"
    assert meta["status_hex"] != f"0x{I2C_STATUS_OK:04X}"

    ok = (
        od_violations == 0
        and spi_stats["host_spi_transactions_during_session"] == 0
        and meta["status_hex"] == f"0x{I2C_STATUS_SCL_TIMEOUT:04X}"
        and meta["sda_released_high_at_abort"]
        and meta["uio_oe_at_abort"] == 0
    )

    _REPORT_RESULTS["demo1c_i2c_stuck_scl_bounded_abort"] = {
        "pass": ok,
        "pins": {"SCL": f"uio[{I2C_SCL_PIN}]", "SDA": f"uio[{I2C_SDA_PIN}]"},
        "sram3_status_hex": meta["status_hex"],
        "status_is_explicit_failure": meta["status_is_explicit_failure"],
        "host_irq_asserted": True,
        "sda_was_driven_low_during_clamp": meta["sda_was_driven_low_during_clamp"],
        "sda_released_high_at_abort": meta["sda_released_high_at_abort"],
        "uio_oe_at_abort": meta["uio_oe_at_abort"],
        "host_spi_transactions_during_session": spi_stats["host_spi_transactions_during_session"],
        "open_drain_violations": od_violations,
        "timing": {
            "host_irq_assert_cycle": hirq_rise,
            "bounded_abort_us": round(hirq_rise * CLK_NS / 1000.0, 2),
        },
    }
    assert ok


# =============================================================================
# Demo 2 Verification: Autonomous Pin-Crossbar Cable Auto-Discovery (3 Cables)
# =============================================================================
def _verify_one_xbar_permutation(name: str, perm: Tuple[int, int, int, int]) -> Dict[str, Any]:
    p_mosi, p_sclk, p_miso, p_csn = perm
    samples = _get_samples(f"sim_xbar_{name}")

    # 1. Zero bus contention cycles across the ENTIRE trace!
    contention_cycles = sum(1 for c in samples["uio_contention"] if c != 0)
    assert contention_cycles == 0, f"{name}: Bus contention on {contention_cycles} cycles!"

    # 2. Zero host SPI transactions during discovery + crossbar self-reprogramming + SPI transfer!
    spi_stats = verify_zero_host_spi_from_vcd(samples)
    assert spi_stats["session_cycles"] > 1000
    assert spi_stats["host_spi_transactions_during_session"] == 0, f"{name}: Host SPI touched bus: {spi_stats}"
    assert spi_stats["csn_low_cycles_during_session"] == 0
    assert spi_stats["sck_high_cycles_during_session"] == 0

    # 3. Analyze external-pin activity purely from VCD during session_active
    sess_idxs = [i for i, s in enumerate(samples["session_active"]) if s]
    s_lo, s_hi = sess_idxs[0], sess_idxs[-1] + 1
    uin = [samples["uio_in"][i] for i in range(s_lo, s_hi)]
    uoe = [samples["uio_oe"][i] for i in range(s_lo, s_hi)]
    hirq = [(samples["uo_out"][i] >> 6) & 1 for i in range(s_lo, s_hi)]
    n = len(uin)

    assert any(hirq), f"{name}: External HOST_IRQ (uo_out[6]) never asserted!"
    hirq_rise = next(i for i, v in enumerate(hirq) if v == 1)

    # Confirm chip NEVER enabled output driver on discovered MISO pin across entire session!
    miso_oe_cycles = sum(1 for e in uoe if ((e >> p_miso) & 1) != 0)
    assert miso_oe_cycles == 0, f"{name}: Chip drove MISO pin uio[{p_miso}] on {miso_oe_cycles} cycles!"

    # Locate the Phase 3 SPI Mode 0 CSN-low window (the CSN-low interval containing SCLK rising edges!)
    csn_sig = [(v >> p_csn) & 1 for v in uin]
    sclk_sig = [(v >> p_sclk) & 1 for v in uin]
    mosi_sig = [(v >> p_mosi) & 1 for v in uin]
    miso_sig = [(v >> p_miso) & 1 for v in uin]

    csn_low_windows: List[Tuple[int, int, int]] = []
    in_low = False
    w_start = 0
    for i in range(n):
        if csn_sig[i] == 0 and not in_low:
            in_low = True
            w_start = i
        elif csn_sig[i] == 1 and in_low:
            in_low = False
            sclk_rises = sum(1 for k in range(w_start + 1, i) if sclk_sig[k - 1] == 0 and sclk_sig[k] == 1)
            csn_low_windows.append((w_start, i, sclk_rises))
    if in_low:
        sclk_rises = sum(1 for k in range(w_start + 1, n) if sclk_sig[k - 1] == 0 and sclk_sig[k] == 1)
        csn_low_windows.append((w_start, n, sclk_rises))

    # First CSN-low window is the Phase 1 probe (0 SCLK edges); second is Phase 3 SPI (32 SCLK edges = 4 bytes!)
    spi_windows = [w for w in csn_low_windows if w[2] > 0]
    assert len(spi_windows) == 1, f"{name}: Expected 1 active SPI transfer window, got {csn_low_windows}"
    spi_start, spi_end, spi_sclk_rises = spi_windows[0]
    assert spi_sclk_rises == 8 * len(XBAR_TX_PAYLOAD), (
        f"{name}: Expected {8 * len(XBAR_TX_PAYLOAD)} SCLK edges, got {spi_sclk_rises}"
    )

    # Confirm crossbar enabled ALL 3 output pins {p_mosi, p_sclk, p_csn} simultaneously during Phase 3
    expected_oe_mask = (1 << p_mosi) | (1 << p_sclk) | (1 << p_csn)
    reconfig_cycle = next(i for i in range(n) if (uoe[i] & 0x0F) == expected_oe_mask)
    assert reconfig_cycle < spi_start, f"{name}: Crossbar did not reconfigure before SPI start!"

    # 4. Independently decode Phase 3 full-duplex SPI Mode 0 via `/usr/bin/sigrok-cli -P spi`
    pad_lo = max(reconfig_cycle + 2, spi_start - 64)
    pad_hi = min(n, spi_end + 64)
    rows = [(csn_sig[i], sclk_sig[i], mosi_sig[i], miso_sig[i]) for i in range(pad_lo, pad_hi)]
    csv_path = WORK_DIR / f"demo2_xbar_{name}.csv"
    write_sigrok_csv(csv_path, ["cs", "sclk", "mosi", "miso"], rows)

    proto_spec = "spi:cs=cs:clk=sclk:mosi=mosi:miso=miso:cpol=0:cpha=0:bitorder=msb-first:wordsize=8"
    mosi_lines = run_sigrok(csv_path, proto_spec, annotations="spi=mosi-data")
    miso_lines = run_sigrok(csv_path, proto_spec, annotations="spi=miso-data")
    dec_mosi = [int(ln.split(":", 1)[1].strip(), 16) for ln in mosi_lines]
    dec_miso = [int(ln.split(":", 1)[1].strip(), 16) for ln in miso_lines]

    ok = (
        dec_mosi == XBAR_TX_PAYLOAD
        and dec_miso == XBAR_RX_PAYLOAD
        and contention_cycles == 0
        and miso_oe_cycles == 0
        and spi_stats["host_spi_transactions_during_session"] == 0
    )

    assert dec_mosi == XBAR_TX_PAYLOAD, f"{name}: sigrok SPI MOSI mismatch: exp {XBAR_TX_PAYLOAD}, got {dec_mosi}"
    assert dec_miso == XBAR_RX_PAYLOAD, f"{name}: sigrok SPI MISO mismatch: exp {XBAR_RX_PAYLOAD}, got {dec_miso}"

    return {
        "pass": ok,
        "permutation_mosi_sclk_miso_csn": list(perm),
        "physical_pin_map": {
            "MOSI": f"uio[{p_mosi}]",
            "SCLK": f"uio[{p_sclk}]",
            "MISO": f"uio[{p_miso}]",
            "CSN": f"uio[{p_csn}]",
        },
        "host_spi_transactions_during_session": spi_stats["host_spi_transactions_during_session"],
        "contention_cycles": contention_cycles,
        "miso_pin_oe_cycles": miso_oe_cycles,
        "discovery_and_reconfig_cycles": reconfig_cycle,
        "discovery_and_reconfig_us": round(reconfig_cycle * CLK_NS / 1000.0, 2),
        "spi_transfer_start_cycle": spi_start,
        "spi_transfer_end_cycle": spi_end,
        "host_irq_assert_cycle": hirq_rise,
        "total_autonomous_session_us": round(hirq_rise * CLK_NS / 1000.0, 2),
        "sigrok_decoder": f"sigrok-cli -P {proto_spec}",
        "expected_mosi_hex": [f"0x{b:02X}" for b in XBAR_TX_PAYLOAD],
        "decoded_mosi_hex": [f"0x{b:02X}" for b in dec_mosi],
        "expected_miso_hex": [f"0x{b:02X}" for b in XBAR_RX_PAYLOAD],
        "decoded_miso_hex": [f"0x{b:02X}" for b in dec_miso],
        "sigrok_mosi_raw": mosi_lines,
        "sigrok_miso_raw": miso_lines,
    }


def test_autonomous_crossbar_cable_discovery():
    """Verify autonomous on-chip cable discovery & dynamic hardware crossbar self-reprogramming across 3 scrambled cables."""
    perm_results: Dict[str, Any] = {}
    for name, perm in XBAR_PERMUTATIONS:
        perm_results[name] = _verify_one_xbar_permutation(name, perm)

    all_ok = all(r["pass"] for r in perm_results.values())
    _REPORT_RESULTS["demo2_autonomous_crossbar_cable_discovery"] = {
        "pass": all_ok,
        "permutations_tested": len(XBAR_PERMUTATIONS),
        "permutations_passed": sum(1 for r in perm_results.values() if r["pass"]),
        "unmodified_vliw_binary_reused": True,
        "host_spi_transactions_across_all_sessions": sum(
            r["host_spi_transactions_during_session"] for r in perm_results.values()
        ),
        "total_contention_cycles_across_all_sessions": sum(
            r["contention_cycles"] for r in perm_results.values()
        ),
        "permutations": perm_results,
    }
    assert all_ok


# =============================================================================
# Standalone Runner (`python3 v02/verif/test_autonomous_demos_v037.py`)
# =============================================================================
def main() -> int:
    tests = [
        ("test_autonomous_i2c_hang_recovery_sigrok", test_autonomous_i2c_hang_recovery_sigrok),
        ("test_demo1b_i2c_first_nack_clean_retry", test_demo1b_i2c_first_nack_clean_retry),
        ("test_demo1c_i2c_stuck_scl_bounded_abort", test_demo1c_i2c_stuck_scl_bounded_abort),
        ("test_autonomous_crossbar_cable_discovery", test_autonomous_crossbar_cable_discovery),
    ]
    print("=" * 76)
    print("  BRAAVOS v0.3.7 — Zero-RTL Autonomous Hardware Showcase Demos (Frozen v0.3.3)")
    print("=" * 76)
    failures = 0
    for name, fn in tests:
        t0 = time.monotonic()
        try:
            fn()
            dt = time.monotonic() - t0
            print(f"  [PASS] {name} ({dt:.2f}s)")
        except Exception as exc:
            dt = time.monotonic() - t0
            failures += 1
            print(f"  [FAIL] {name} ({dt:.2f}s): {exc}")
    _write_summary_json()
    elapsed = time.monotonic() - _START_TIME
    print("-" * 76)
    print(f"  Result: {len(tests) - failures}/{len(tests)} PASSED in {elapsed:.2f}s")
    print(f"  Report: {RESULTS_JSON}")
    print("=" * 76)
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
