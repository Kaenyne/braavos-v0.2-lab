#!/usr/bin/env python3
"""BRAAVOS v0.2/v0.4 Turnkey FPGA Physical-Peer Bench Runner.

Supports two execution modes sharing the same `BraavosV02Loader` host protocol:
  1. `--sim`: Live `iverilog -g2005 -Wall` + `vvp` + `cocotb` simulation against
     `v02/fpga/top_fpga_bench.v`, `v02/fpga/fpga_sram_512x16.v`, and unmodified
     BRAAVOS RTL with realistic external tristate/open-drain peer models.
  2. `--port <SERIAL_DEV>`: Live physical FPGA bench via an RP2350 / STM32 USB-CDC
     Host SPI bridge wired to `host_sck`/`host_cs_n`/`host_mosi`/`host_miso`/
     `host_irq`/`ext_rst_n`.

Bench Sequence (Zero Power-Cycle Between Protocols):
  Stage 0 — Cold Boot, Chip Identity (`G_ID = 0xC402`), `CSR_HW_REV` (`0x80FA`)
            + v0.4 `EXT2_DMA_TXN_HOLD` Probe, and FPGA BRAM Smoke Test at
            conservative 4–6 MHz Host SPI (default 5.0 MHz).
  Stage 1 — Protocol #1: Bidirectional SPI Mode 0 (1.875 MHz) with external
            CRC-8 peer + Negative Control #1 (1-bit corrupted CRC rejection)
            + 60 MHz on-chip RLE LA capture exported to CSV.
  Stage 2 — Hot Reload (zero `rst_n`, zero power-cycle) -> Protocol #2:
            Autonomous Open-Drain I2C Controller + Byte-Engine Recovery
            + Negative Control #2 (stuck-SDA bus hang -> 9-clock NXP UM10204
            recovery + STOP + automatic retry + `host_irq` assertion)
            + 60 MHz on-chip RLE LA capture exported to CSV.

All exported waveform CSVs and JSON summaries are explicitly labeled:
  `ENVIRONMENT = FPGA_BENCH` (distinct from `ROUTED_ASIC_SDF` and `MEASURED_SILICON`).
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

_THIS_FILE = Path(__file__).resolve()
_FPGA_DIR = _THIS_FILE.parent
_V02_DIR = _FPGA_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_RTL_DIR = _V02_DIR / "rtl"
_V01_SRC_DIR = _REPO_ROOT / "src"
_SW_DIR = _V02_DIR / "sw"
_V01_SW_DIR = _REPO_ROOT / "sw"
_EXAMPLES_DIR = _V02_DIR / "examples"

for _p in (_SW_DIR, _V01_SW_DIR, _EXAMPLES_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from braavos.byteasm import assemble as byte_assemble  # noqa: E402
import protocols as P  # noqa: E402
import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402

# =============================================================================
# Bench Constants & Labeling Policy
# =============================================================================
ENVIRONMENT_LABEL = "FPGA_BENCH"
DISTINCT_FROM_NOTE = "Distinct from ROUTED_ASIC_SDF and MEASURED_SILICON"

CLK_HZ = 60_000_000
DEFAULT_HOST_SPI_HZ = 5_000_000  # Conservative 4-6 MHz bring-up band (<= 7.5 MHz max)
MAX_HOST_SPI_HZ = 7_500_000

CSR_HW_REV_OFF = 0x0FA           # v0.4.1+ explicit HW revision CSR (0x80FA -> 0x0401)
V041_HW_REV = 0x0401
LEGACY_HW_REV = 0x0000


def validate_hw_rev(
    hw_rev_raw: int,
    *,
    expected_hw_rev: Optional[int] = None,
    allow_legacy_rev: bool = False,
) -> Dict[str, Any]:
    """Validate CSR_HW_REV (0x80FA) for v0.4.1 FPGA bench evidence.

    By default, requires exact 0x0401 for v0.4.1 evidence. Legacy 0x0000 is
    accepted only when `allow_legacy_rev=True` (or explicitly requested via
    `expected_hw_rev`) and is separately labeled in the output JSON.
    """
    if expected_hw_rev is not None:
        if hw_rev_raw != expected_hw_rev:
            raise AssertionError(
                f"CSR_HW_REV mismatch: got 0x{hw_rev_raw:04X}, expected 0x{expected_hw_rev:04X}"
            )
        is_legacy = hw_rev_raw != V041_HW_REV
    else:
        if hw_rev_raw == V041_HW_REV:
            is_legacy = False
        elif allow_legacy_rev and hw_rev_raw == LEGACY_HW_REV:
            is_legacy = True
        else:
            hint = (
                " (or legacy 0x0000)"
                if allow_legacy_rev
                else " (pass --allow-legacy-rev to explicitly permit legacy 0x0000)"
            )
            raise AssertionError(
                f"CSR_HW_REV mismatch for v0.4.1 evidence: got 0x{hw_rev_raw:04X}, "
                f"expected 0x{V041_HW_REV:04X}{hint}"
            )

    evidence_class = "LEGACY_COMPAT_PRE_V041" if is_legacy else "V041_EXACT"
    label_policy = (
        f"{DISTINCT_FROM_NOTE}; LEGACY_COMPAT_PRE_V041 (not v0.4.1 evidence)"
        if is_legacy
        else DISTINCT_FROM_NOTE
    )
    return {
        "hw_rev_raw": int(hw_rev_raw),
        "hw_rev_hex": f"0x{hw_rev_raw:04X}",
        "expected_hw_rev": f"0x{expected_hw_rev:04X}" if expected_hw_rev is not None else f"0x{V041_HW_REV:04X}",
        "allow_legacy_rev": bool(allow_legacy_rev),
        "is_legacy_rev": is_legacy,
        "evidence_class": evidence_class,
        "hw_rev_policy": "allow_legacy_0x0000" if allow_legacy_rev else "strict_v041_0x0401",
        "label_policy": label_policy,
    }

# Stage 1 (SPI Mode 0) payload & peer expectations
SPI_TX_PAYLOAD = [0xA5, 0x3C, 0x7E]
SPI_PEER_REPLY = [0x5A, 0xC3, 0x19]

# Stage 2 (Autonomous I2C Recovery) constants
I2C_PIN_SCL = 0
I2C_PIN_SDA = 1
I2C_TARGET_ADDR = 0x50
I2C_DATA_BYTES = [0x42, 0x99]
I2C_STATUS_OK = 0xCAFE
I2C_STATUS_SCL_TIMEOUT = 0xFA11
I2C_STATUS_RETRY_FAIL = 0xDEAD
I2C_STATUS_REC_FAIL = 0xBAD0


def crc8_atm(data: Sequence[int], poly: int = 0x07, init: int = 0x00) -> int:
    """Compute standard CRC-8 (poly 0x07, init 0x00, MSB-first)."""
    crc = init & 0xFF
    for byte in data:
        crc ^= byte & 0xFF
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ poly) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def format_labeled_bench_csv(
    samples: Sequence[int],
    channel_names: Sequence[str],
    stage_name: str,
    host_spi_hz: int,
    sample_rate_hz: int = CLK_HZ,
) -> str:
    """Format decoded 60 MHz RLE LA samples into CSV stamped with ENVIRONMENT = FPGA_BENCH."""
    num_ch = len(channel_names)
    lines = [
        f"# ENVIRONMENT = {ENVIRONMENT_LABEL}",
        f"# LABEL_POLICY = {DISTINCT_FROM_NOTE}",
        f"# STAGE = {stage_name}",
        f"# HOST_SPI_HZ = {int(host_spi_hz)}",
        f"# SAMPLE_RATE_HZ = {int(sample_rate_hz)}",
        ",".join(["sample_idx"] + list(channel_names)),
    ]
    for idx, s in enumerate(samples):
        bits = [str((s >> ch) & 1) for ch in range(num_ch)]
        lines.append(",".join([str(idx)] + bits))
    return "\n".join(lines) + "\n"


# =============================================================================
# Autonomous I2C Stuck-Bus Recovery Bundle (Hot-Reloaded in Stage 2)
# =============================================================================
def build_autonomous_i2c_recovery_bundle(
    div: int = 9,
    scl_pin: int = I2C_PIN_SCL,
    sda_pin: int = I2C_PIN_SDA,
    target_addr: int = I2C_TARGET_ADDR,
    data_bytes: Sequence[int] = I2C_DATA_BYTES,
) -> Tuple[P.ProtocolBundle, Dict[str, int]]:
    """Build open-drain I2C controller + Byte-Engine autonomous 9-clock recovery bundle.

    On a wedged-SDA fault, Thread 0 aborts cleanly via `ARB_CHK` / pre-START check,
    releases both open-drain pads, drains any leftover TX FIFO words, and wakes the
    Byte-Engine. The Byte-Engine observes `PIN_OBS`, executes 9 NXP UM10204 SCL
    recovery clocks + STOP on Thread 0, confirms bus idle (`SCL==1 && SDA==1`),
    automatically retries the I2C write, writes telemetry to SRAM #3 `[0x180..0x184]`
    + Host Mailbox, and raises `HOST_IRQ` (`uo_out[6]`).
    """
    asm = V02Asm()
    asm.label("tx_entry")
    asm.jpin(0, 0, "bus_fault")
    asm.jpin(1, 0, "bus_fault")
    asm.insn(tx="C0")
    asm.insn(ss="L1_0")
    asm.label("byte_loop")
    asm.set_y(7, tx="PULL")
    asm.label("bit_loop")
    asm.insn(tx="TSR", ss="L1_0")
    asm.set_x(16, ss="L1_1")
    asm.label("bit_scl_wait")
    asm.jpin(1, 1, "bit_scl_hi")
    asm.jnz_x("bit_scl_wait")
    asm.jmp("bus_fault")
    asm.label("bit_scl_hi")
    asm.jflag("ARB", "bus_fault", rx="ARB_CHK")
    asm.jnz_y("bit_loop", ss="L1_0")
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
    asm.label("do_stop")
    asm.insn(tx="C0", ss="L1_0")
    asm.set_x(16, ss="L1_1")
    asm.label("stop_scl_wait")
    asm.jpin(1, 1, "stop_scl_hi")
    asm.jnz_x("stop_scl_wait")
    asm.jmp("bus_fault")
    asm.label("stop_scl_hi")
    asm.insn(tx="C1")
    asm.insn(tx="C1")
    asm.jpin(0, 0, "bus_fault")
    asm.jmp("drain_tx")

    asm.label("bus_fault")
    asm.insn(tx="C1", ss="L1_1")
    asm.label("drain_tx")
    asm.jflag("TX_EMPTY", "fault_done")
    asm.insn(tx="PULL")
    asm.jmp("drain_tx")
    asm.label("fault_done")
    asm.irq(host_irq=0)
    asm.halt()

    asm.label("recover_entry")
    asm.set_y(8, tx="C1")
    asm.label("rec_loop")
    asm.insn(tx="C1", ss="L1_0")
    asm.set_x(16, tx="C1", ss="L1_1")
    asm.label("rec_scl_wait")
    asm.jpin(1, 1, "rec_scl_hi")
    asm.jnz_x("rec_scl_wait")
    asm.jmp("bus_fault")
    asm.label("rec_scl_hi")
    asm.jnz_y("rec_loop", tx="C1", ss="L1_0")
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
    tx_pc = asm.labels["tx_entry"]
    rec_pc = asm.labels["recover_entry"]
    drain_pc = asm.labels["drain_tx"]

    be_words, _ = byte_assemble(
        """
            li     r6, STAT_BASE
            st     r0, [r6 + 0]          ; [0x180] = attempts
            st     r0, [r6 + 1]          ; [0x181] = recoveries
            st     r0, [r6 + 2]          ; [0x182] = rec_start_tmr
            st     r0, [r6 + 3]          ; [0x183] = rec_end_tmr
            st     r0, [r6 + 4]          ; [0x184] = status_magic

        attempt_tx:
            in     r2, T0_CTRL
            andi   r2, 0x04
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
            out    r1, G_CTRL

            li     r7, 600
        wait_t0_halt1:
            in     r2, T0_CTRL
            andi   r2, 0x01
            beq    t0_halted1
            addi   r7, r7, -1
            bne    wait_t0_halt1
            jal    r0, scl_timeout_fail

        t0_halted1:
            in     r5, T0_STATUS
            ldi    r1, 0x40
            out    r1, T0_CTRL

            in     r1, PIN_OBS
            andi   r1, 0x03
            cmpi   r1, 0x01              ; SCL==1 & SDA==0 -> stuck-SDA wedge!
            beq    do_recovery

            mov    r2, r1
            andi   r2, 0x01
            beq    wait_scl_release

            mov    r2, r5
            shri   r2, 13
            andi   r2, 0x01              ; Hardware ARB fault latched?
            bne    do_recovery

            ldi    r4, 3
            ldi    r3, 0
        pop_acks:
            in     r2, T0_CTRL
            andi   r2, 0x10
            bne    retry_or_fail
            in     r1, T0_RXDATA
            or     r3, r1
            addi   r4, r4, -1
            bne    pop_acks

            cmpi   r3, 0
            bne    retry_or_fail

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
            out    r1, HOST_IRQ
            halt

        wait_scl_release:
            li     r1, 0x0333
            out    r1, T0_LANECFG
            li     r7, 120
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
            out    r1, T0_PC_CFG
            ldi    r1, 0x01
            out    r1, G_CTRL

            li     r7, 400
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

            in     r1, PIN_OBS
            andi   r1, 0x03
            cmpi   r1, 0x03
            beq    rec_ok
            andi   r1, 0x01
            beq    wait_scl_release
            b      do_recovery

        rec_ok:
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
            ldi    r2, 0x10
            out    r2, G_CTRL
            li     r2, 0x0333
            out    r2, T0_LANECFG
            st     r1, [r6 + 4]
            out    r1, MB_DATA
            ldi    r2, 0x01
            out    r2, HOST_IRQ
            halt
        """,
        consts={
            "STAT_BASE": 0x180,
            "TX_PC": tx_pc,
            "REC_PC": rec_pc,
            "DRAIN_PC": drain_pc,
            "I2C_ADDR_W": ((target_addr & 0x7F) << 1) | 0,
            "I2C_BYTE0": data_bytes[0] & 0xFF,
            "I2C_BYTE1": data_bytes[1] & 0xFF,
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

    # T0: 8-bit TX, 1-bit RX (ACK), MSB-first; open-drain on lanes 0 (SDA) & 1 (SCL)
    t0_shift = (7 << 0) | (0 << 4) | (0 << 8)
    t0_lanecfg = (0x3 << 8) | (0x3 << 4) | 0x3
    t0_lanein0 = ((scl_pin & 0x1F) << 8) | (sda_pin & 0x1F)
    t0 = P.ThreadBundle(
        tid=0,
        role="Autonomous I2C Controller + Recovery",
        asm=asm,
        div=div,
        shift=t0_shift,
        lanecfg=t0_lanecfg,
        lanein0=t0_lanein0,
        start_pc=tx_pc,
    )
    bundle = P.ProtocolBundle(
        name="I2C_AUTONOMOUS_RECOVERY",
        description="Open-drain I2C controller with Byte-Engine 9-clock NXP UM10204 recovery",
        wheel=[0, 1, 2, 3],
        threads={0: t0},
        pinsel=[(sda_pin, 1, 0, 0), (scl_pin, 1, 0, 1)],
        be_words=be_words,
        metadata={"target_addr": target_addr, "scl_pin": scl_pin, "sda_pin": sda_pin},
    )
    return bundle, {"tx_pc": tx_pc, "rec_pc": rec_pc, "drain_pc": drain_pc}


# =============================================================================
# Real Hardware Transport (`--port`): RP2350 USB-CDC Serial-to-SPI Bridge
# =============================================================================
class RP2350SerialBridge:
    """Line-oriented USB-CDC Host SPI bridge driver for RP2350 / STM32 bench setups.

    Companion firmware protocol (documented in `v02/fpga/README.md`):
      Host -> Bridge:
        `CFG <spi_hz>`   -> sets Mode 0 SPI baudrate (default 5000000), replies `OK <actual_hz>`
        `RST <us>`       -> pulses `ext_rst_n` low for `<us>` microseconds, replies `OK`
        `SPI <hex>`      -> asserts CS_N=0, shifts full-duplex hex bytes, releases CS_N=1,
                            replies `RX <hex>`
        `IRQ`            -> reads `host_irq` pin, replies `IRQ <0|1>`
        `PEER <cmd>`     -> optional bench peer mode hook (`SPI_OK`, `SPI_BAD_CRC`, `I2C_HANG`)
    """

    def __init__(self, port: str, baud: int = 115200, spi_hz: int = DEFAULT_HOST_SPI_HZ, timeout: float = 2.0):
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "Hardware `--port` mode requires `pyserial` (`pip install pyserial`). "
                "Use `--sim` to run the full bench on live iverilog without hardware."
            ) from exc
        self.port = port
        self.spi_hz = int(spi_hz)
        self._ser = serial.Serial(port, baudrate=baud, timeout=timeout)
        time.sleep(0.1)
        self._ser.reset_input_buffer()
        self.cmd(f"CFG {self.spi_hz}")

    def close(self) -> None:
        self._ser.close()

    def cmd(self, line: str) -> str:
        self._ser.write((line.strip() + "\n").encode("ascii"))
        self._ser.flush()
        resp = self._ser.readline().decode("ascii", errors="replace").strip()
        if not resp:
            raise TimeoutError(f"RP2350 bridge timed out waiting for reply to `{line}` on {self.port}")
        if resp.startswith("ERR"):
            raise RuntimeError(f"RP2350 bridge error on `{line}`: {resp}")
        return resp

    def pulse_reset(self, low_us: int = 200) -> None:
        self.cmd(f"RST {int(low_us)}")

    def read_irq(self) -> int:
        resp = self.cmd("IRQ")
        parts = resp.split()
        return int(parts[-1])

    def set_peer_mode(self, mode: str) -> None:
        self.cmd(f"PEER {mode}")

    def spi_xfer(self, tx_bytes: bytes) -> bytes:
        resp = self.cmd("SPI " + tx_bytes.hex())
        if not resp.startswith("RX "):
            raise RuntimeError(f"Unexpected SPI response from RP2350 bridge: {resp!r}")
        rx = bytes.fromhex(resp[3:].strip())
        if len(rx) != len(tx_bytes):
            raise RuntimeError(f"SPI length mismatch: tx={len(tx_bytes)}B rx={len(rx)}B")
        return rx


def run_hardware_bench(
    port: str,
    baud: int,
    spi_hz: int,
    out_dir: Path,
    expected_hw_rev: Optional[int],
    allow_legacy_rev: bool = False,
) -> Dict[str, Any]:
    """Execute the full cold-boot + hot-reload bench sequence on physical FPGA hardware."""
    out_dir.mkdir(parents=True, exist_ok=True)
    bridge = RP2350SerialBridge(port=port, baud=baud, spi_hz=spi_hz)
    try:
        spi_adapter = L.SPI(baudrate=spi_hz, handler=bridge.spi_xfer)
        loader = L.BraavosV02Loader(spi=spi_adapter, csn=L.Pin(0, L.Pin.OUT, value=1), baudrate=spi_hz)

        # Stage 0: Cold boot & identity + CSR_HW_REV
        bridge.pulse_reset(low_us=200)
        chip_id = loader.verify_chip_id()
        hw_rev_raw = loader.read_reg(L.CSR_BASE + CSR_HW_REV_OFF)
        rev_meta = validate_hw_rev(
            hw_rev_raw,
            expected_hw_rev=expected_hw_rev,
            allow_legacy_rev=allow_legacy_rev,
        )
        loader.dma_txn_hold(0)
        txn_held = loader.read_dma_status(0)["txn_held"]
        loader.dma_txn_keep(0)
        txn_cleared = not loader.read_dma_status(0)["txn_held"]
        if not (txn_held and txn_cleared):
            raise AssertionError("v0.4 EXT2_DMA_TXN_HOLD capability probe failed")

        # FPGA BRAM smoke test
        smoke = [0x5A5A, 0xA5A5, 0x1234, 0xC0DE]
        loader.load_byte_engine(smoke, origin=0x1F0)
        smoke_rb = loader.read_byte_engine(len(smoke), origin=0x1F0)
        if smoke_rb != smoke:
            raise AssertionError(f"FPGA BRAM readback mismatch: {smoke_rb} != {smoke}")

        # Stage 1: SPI Mode 0 + external CRC-8 peer + corrupted-CRC negative control
        spi_bundle = P.build_spi(mode=0, bits=8, clk_div=3)
        loader.load_protocol(spi_bundle, start=False)
        loader.arm_la(mode_4ch=False, trig_en=False)

        tx_frame = SPI_TX_PAYLOAD + [crc8_atm(SPI_TX_PAYLOAD)]
        bridge.set_peer_mode("SPI_OK")
        loader.push_tx(0, tx_frame)
        loader.start_threads(0x1)
        time.sleep(0.01)
        rx_ok = loader.pop_rx(0, len(tx_frame))
        exp_reply = SPI_PEER_REPLY + [crc8_atm(SPI_PEER_REPLY)]
        if rx_ok != exp_reply:
            raise AssertionError(f"SPI positive reply mismatch: got {rx_ok}, expected {exp_reply}")

        bridge.set_peer_mode("SPI_BAD_CRC")
        loader.push_tx(0, tx_frame)
        loader.start_threads(0x1)
        time.sleep(0.01)
        rx_bad = loader.pop_rx(0, len(tx_frame))
        bad_crc_detected = crc8_atm(rx_bad[:3]) != rx_bad[3]
        if not bad_crc_detected:
            raise AssertionError(f"SPI negative control failed: corrupted CRC was not detected ({rx_bad})")

        loader.stop_la()
        spi_la = loader.dump_la_rle(mode_4ch=False)
        spi_csv_path = out_dir / "fpga_bench_spi_mode0.csv"
        spi_csv_path.write_text(
            format_labeled_bench_csv(
                spi_la["samples"],
                ["mosi_uio0", "sclk_uio1", "miso_uio2", "csn_uio3", "uio4", "uio5", "uio6", "uio7"],
                stage_name="SPI_MODE0_CRC8_PEER_AND_NEG_CTRL",
                host_spi_hz=spi_hz,
            ),
            encoding="utf-8",
        )

        # Stage 2: Hot reload (NO reset!) -> Autonomous I2C Recovery
        i2c_bundle, _ = build_autonomous_i2c_recovery_bundle(div=9)
        loader.load_protocol(i2c_bundle, start=False)
        loader.write_reg(L.CSR_BASE + L.HOST_IRQ, 0)
        loader.arm_la(mode_4ch=False, trig_en=False)
        bridge.set_peer_mode("I2C_HANG")
        loader.start_byte_engine()

        deadline = time.time() + 1.0
        while bridge.read_irq() == 0:
            if time.time() > deadline:
                raise TimeoutError("Timed out waiting for autonomous I2C recovery HOST_IRQ")
            time.sleep(0.005)

        loader.stop_la()
        stat = loader.read_byte_engine(5, origin=0x180)
        if stat[4] != I2C_STATUS_OK or stat[1] < 1:
            raise AssertionError(f"Autonomous I2C recovery failed: telemetry={stat}")

        i2c_la = loader.dump_la_rle(mode_4ch=False)
        i2c_csv_path = out_dir / "fpga_bench_i2c_recovery.csv"
        i2c_csv_path.write_text(
            format_labeled_bench_csv(
                i2c_la["samples"],
                ["scl_uio0", "sda_uio1", "uio2", "uio3", "uio4", "uio5", "uio6", "uio7"],
                stage_name="I2C_HOT_RELOAD_STUCK_SDA_RECOVERY",
                host_spi_hz=spi_hz,
            ),
            encoding="utf-8",
        )

        report = {
            "environment": ENVIRONMENT_LABEL,
            "label_policy": rev_meta["label_policy"],
            "hw_rev_evidence_class": rev_meta["evidence_class"],
            "legacy_compat_mode": rev_meta["is_legacy_rev"],
            "mode": "hardware_rp2350",
            "port": port,
            "host_spi_hz": spi_hz,
            "stage0_cold_boot": {
                "chip_id": f"0x{chip_id:04X}",
                "csr_hw_rev_addr": f"0x{L.CSR_BASE + CSR_HW_REV_OFF:04X}",
                "csr_hw_rev": f"0x{hw_rev_raw:04X}",
                "hw_rev_policy": rev_meta["hw_rev_policy"],
                "hw_rev_evidence_class": rev_meta["evidence_class"],
                "v04_dma_txn_hold_probe": True,
                "fpga_bram_smoke_ok": True,
            },
            "stage1_spi_mode0": {
                "tx_frame": [f"0x{b:02X}" for b in tx_frame],
                "rx_ok": [f"0x{b:02X}" for b in rx_ok],
                "neg_ctrl_corrupted_crc_rejected": bad_crc_detected,
                "la_rle_words": spi_la["wptr"],
                "la_samples": len(spi_la["samples"]),
                "csv_path": str(spi_csv_path),
            },
            "stage2_hot_reload_i2c_recovery": {
                "power_cycle_or_hard_reset": False,
                "attempts": stat[0],
                "recoveries": stat[1],
                "status_magic": f"0x{stat[4]:04X}",
                "host_irq_asserted": True,
                "la_rle_words": i2c_la["wptr"],
                "la_samples": len(i2c_la["samples"]),
                "csv_path": str(i2c_csv_path),
            },
            "overall_pass": True,
        }
        (out_dir / "fpga_bench_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        return report
    finally:
        bridge.close()


# =============================================================================
# Live `iverilog` + `cocotb` Simulation Harness (`--sim` against `top_fpga_bench`)
# =============================================================================
TB_FPGA_BENCH_VERILOG = r"""
`default_nettype none
`timescale 1ns/1ps

module tb_fpga_bench;
  reg        clk_60m    = 1'b0;
  reg        ext_rst_n  = 1'b0;
  reg        pll_locked = 1'b1;

  reg        host_sck   = 1'b0;
  reg        host_cs_n  = 1'b1;
  reg        host_mosi  = 1'b0;
  wire       host_miso;
  wire       host_irq;

  reg  [4:0] pmod_ui    = 5'd0;
  wire [5:0] pmod_uo;
  wire [7:0] pmod_uio;

  // External physical peer tristate drivers (active push-pull or open-drain)
  reg  [7:0] ext_oe     = 8'h00;
  reg  [7:0] ext_val    = 8'h00;

  // External pull-ups (2.2k-4.7k on I2C pins [1:0]) + FPGA IOB weak pull-ups on [7:2]
  // prevent floating inputs from injecting undefined levels into 60 MHz RLE LA captures.
  genvar i;
  generate
    for (i = 0; i < 8; i = i + 1) begin : gen_ext_peer_drv
      pullup u_pu (pmod_uio[i]);
      assign pmod_uio[i] = ext_oe[i] ? ext_val[i] : 1'bz;
    end
  endgenerate

  wire [7:0] la_tap_uio;
  wire [3:0] la_tap_ctrl;
  wire [3:0] led_status;

  // Zero-contention monitor: flags any cycle where DUT and peer actively drive opposite levels
  wire [7:0] bus_contention = u_fpga.uio_oe & ext_oe & (u_fpga.uio_out ^ ext_val);

  top_fpga_bench #(
      .RST_HOLD_CYCLES(16),
      .RST_CNT_W      (16),
      .HEARTBEAT_BIT  (10)
  ) u_fpga (
      .clk_60m    (clk_60m),
      .ext_rst_n  (ext_rst_n),
      .pll_locked (pll_locked),
      .host_sck   (host_sck),
      .host_cs_n  (host_cs_n),
      .host_mosi  (host_mosi),
      .host_miso  (host_miso),
      .host_irq   (host_irq),
      .pmod_ui    (pmod_ui),
      .pmod_uo    (pmod_uo),
      .pmod_uio   (pmod_uio),
      .la_tap_uio (la_tap_uio),
      .la_tap_ctrl(la_tap_ctrl),
      .led_status (led_status)
  );

  // 60.000 MHz system clock (16.667 ns period: 8.333 ns half-period)
  always #8.333 clk_60m = ~clk_60m;

`ifdef DUMP_VCD
  initial begin
    $dumpfile("fpga_bench.vcd");
    $dumpvars(1, tb_fpga_bench);
  end
`endif
endmodule
`default_nettype wire
"""


def _cocotb_cfg(*args: str) -> str:
    return subprocess.check_output(["cocotb-config", *args], text=True).strip()


def run_sim_bench(
    spi_hz: int,
    out_dir: Path,
    expected_hw_rev: Optional[int],
    dump_vcd: bool = False,
    allow_legacy_rev: bool = False,
) -> Dict[str, Any]:
    """Compile `top_fpga_bench.v` + `fpga_sram_512x16.v` with `iverilog -g2005 -Wall` and run."""
    out_dir.mkdir(parents=True, exist_ok=True)
    sim_dir = Path(tempfile.mkdtemp(prefix="braavos_fpga_sim_"))
    try:
        tb_v = sim_dir / "tb_fpga_bench.v"
        tb_v.write_text(TB_FPGA_BENCH_VERILOG, encoding="utf-8")
        vvp_path = sim_dir / "tb_fpga_bench.vvp"

        sources = [
            _FPGA_DIR / "fpga_sram_512x16.v",
            _V01_SRC_DIR / "braavos_host_spi.v",
            _V01_SRC_DIR / "braavos_fifo.v",
            _V01_SRC_DIR / "braavos_crc.v",
            _V01_SRC_DIR / "braavos_byte_engine.v",
            _RTL_DIR / "braavos_v02_barrel_core.v",
            _RTL_DIR / "braavos_v02_pin_fe.v",
            _RTL_DIR / "braavos_v02_la_fuzzer.v",
            _RTL_DIR / "braavos_v02_dpll.v",
            _RTL_DIR / "ext1_pin_glitch_filter.v",
            _RTL_DIR / "ext2_thread_xbar_dma.v",
            _RTL_DIR / "ext3_tcam_auto_fuzzer.v",
            _RTL_DIR / "braavos_pair.v",
            _RTL_DIR / "braavos_v02_top.v",
            _FPGA_DIR / "top_fpga_bench.v",
            tb_v,
        ]
        cmd = [
            "iverilog",
            "-g2005",
            "-Wall",
            f"-I{_RTL_DIR}",
            "-s",
            "tb_fpga_bench",
            "-o",
            str(vvp_path),
        ]
        if dump_vcd:
            cmd.append("-DDUMP_VCD")
        cmd.extend(str(s) for s in sources)

        comp = subprocess.run(cmd, capture_output=True, text=True)
        if comp.returncode != 0:
            raise RuntimeError(f"iverilog compilation failed:\n{comp.stdout}\n{comp.stderr}")

        vpi_entry = _cocotb_cfg("--lib-entry", "vpi", "icarus")
        libpython = _cocotb_cfg("--libpython")
        pygpi_ep = _cocotb_cfg("--pygpi-entry-point")
        pybin = _cocotb_cfg("--python-bin")

        report_path = out_dir / "fpga_bench_report.json"
        env = os.environ.copy()
        env["PYTHONDONTWRITEBYTECODE"] = "1"
        env["PYGPI_PYTHON_BIN"] = pybin
        env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
        env["BRAAVOS_FPGA_COCOTB"] = "1"
        env["COCOTB_TEST_MODULES"] = _THIS_FILE.stem
        env["COCOTB_TOPLEVEL"] = "tb_fpga_bench"
        env["COCOTB_TEST_FILTER"] = "sim_fpga_peer_bench$"
        env["COCOTB_RESULTS_FILE"] = str(sim_dir / "results.xml")
        env["COCOTB_LOG_LEVEL"] = "WARNING"
        env["FPGA_BENCH_SPI_HZ"] = str(int(spi_hz))
        env["FPGA_BENCH_OUT_DIR"] = str(out_dir.resolve())
        env["FPGA_BENCH_EXPECTED_HW_REV"] = "" if expected_hw_rev is None else str(int(expected_hw_rev))
        env["FPGA_BENCH_ALLOW_LEGACY_REV"] = "1" if allow_legacy_rev else "0"
        env["PYTHONPATH"] = f"{_FPGA_DIR}:{_SW_DIR}:{_V01_SW_DIR}:{_EXAMPLES_DIR}:{env.get('PYTHONPATH', '')}"

        run = subprocess.run(
            ["vvp", "-m", vpi_entry, str(vvp_path)],
            cwd=str(sim_dir),
            env=env,
            capture_output=True,
            text=True,
            timeout=120,
        )
        if dump_vcd and (sim_dir / "fpga_bench.vcd").is_file():
            shutil.copy2(sim_dir / "fpga_bench.vcd", out_dir / "fpga_bench.vcd")

        xml_file = sim_dir / "results.xml"
        xml_txt = xml_file.read_text(encoding="utf-8") if xml_file.is_file() else ""
        if run.returncode != 0 or "<failure" in xml_txt or "<error" in xml_txt or not report_path.is_file():
            raise RuntimeError(
                f"FPGA bench simulation failed (rc={run.returncode}):\n"
                f"STDOUT:\n{run.stdout[-1500:]}\nSTDERR:\n{run.stderr[-1500:]}\nXML:\n{xml_txt[-800:]}"
            )
        return json.loads(report_path.read_text(encoding="utf-8"))
    finally:
        shutil.rmtree(sim_dir, ignore_errors=True)


# =============================================================================
# Cocotb Live Simulation Test (loaded only when BRAAVOS_FPGA_COCOTB=1)
# =============================================================================
if os.environ.get("BRAAVOS_FPGA_COCOTB") == "1":
    import cocotb  # type: ignore
    from cocotb.triggers import RisingEdge  # type: ignore

    class SimHostSPI:
        """Bit-exact Host SPI Mode 0 master driving `top_fpga_bench` at configured SCK."""

        def __init__(self, dut, spi_hz: int):
            self.dut = dut
            self.spi_hz = int(spi_hz)
            # Half-period in 60 MHz clocks (5 MHz -> 6 clks high, 6 clks low; >= 4 clks)
            self.half_clks = max(4, int(round(CLK_HZ / (2.0 * self.spi_hz))))
            self.actual_spi_hz = CLK_HZ / (2.0 * self.half_clks)

        async def tick(self, n: int = 1) -> None:
            for _ in range(n):
                await RisingEdge(self.dut.clk_60m)

        async def xfer_bytes(self, tx_buf: bytes) -> bytes:
            rx = bytearray(len(tx_buf))
            self.dut.host_sck.value = 0
            self.dut.host_cs_n.value = 0
            await self.tick(self.half_clks)
            for idx, b in enumerate(tx_buf):
                rbyte = 0
                for bit in range(7, -1, -1):
                    self.dut.host_mosi.value = (b >> bit) & 1
                    await self.tick(self.half_clks)
                    self.dut.host_sck.value = 1
                    rbyte = (rbyte << 1) | int(self.dut.host_miso.value)
                    await self.tick(self.half_clks)
                    self.dut.host_sck.value = 0
                rx[idx] = rbyte
            await self.tick(self.half_clks)
            self.dut.host_cs_n.value = 1
            self.dut.host_mosi.value = 0
            await self.tick(self.half_clks)
            return bytes(rx)

        async def write_words(self, addr: int, words: Sequence[int]) -> None:
            await self.xfer_bytes(bytes(L.encode_write_frame(addr, words)))

        async def write_reg(self, addr: int, val: int) -> None:
            await self.write_words(addr, (val & 0xFFFF,))

        async def read_words(self, addr: int, count: int = 1) -> List[int]:
            rx = await self.xfer_bytes(bytes(L.encode_read_frame(addr, count)))
            return L.decode_read_frame(rx, count)

        async def read_reg(self, addr: int) -> int:
            return (await self.read_words(addr, 1))[0]

        async def load_protocol(self, bundle: P.ProtocolBundle) -> None:
            # Mirrors BraavosV02Loader.load_protocol() glitch-free ordering
            await self.write_reg(L.CSR_BASE + L.G_CTRL, (0xF << 4) | (1 << 9))
            await self.write_reg(L.CSR_BASE + L.TCAM_CTRL, (1 << 4) | (1 << 5))
            tdm_cfg, w0, w1 = L.pack_wheel(bundle.wheel)
            await self.write_words(L.CSR_BASE + L.TDM_WHEEL0, (w0, w1))
            await self.write_reg(L.CSR_BASE + L.TDM_CFG, tdm_cfg)
            for tid, tb in sorted(bundle.threads.items()):
                u16 = []
                for w in tb.words32:
                    u16.append(w & 0xFFFF)
                    u16.append((w >> 16) & 0xFFFF)
                base = L.CODE_SRAM_BASE + ((tid << 7) << 1)
                if u16:
                    await self.write_words(base, u16)
                pc_cfg = ((tb.trap_pc & 0x7F) << 8) | (tb.start_pc & 0x7F)
                await self.write_words(
                    L.CSR_BASE + (tid << 5) + L.T_PC_CFG,
                    (pc_cfg, tb.div & 0xFFFF, tb.shift & 0xFFFF, tb.lanecfg & 0xFFFF, tb.lanein0 & 0xFFFF, tb.lanein1 & 0xFFFF),
                )
            for pin_idx, en, tid, lane in bundle.pinsel:
                await self.write_reg(L.CSR_BASE + L.PINSEL_BASE + pin_idx, L.pack_pinsel(en, tid, lane))
            if bundle.be_words:
                await self.write_reg(L.CSR_BASE + L.G_CTRL, 1 << 10)
                await self.write_reg(L.CSR_BASE + L.G_CTRL, 0)
                await self.write_words(L.BE_SRAM_BASE, bundle.be_words)

    def _pin_bit(val_obj, idx: int) -> int:
        s = str(val_obj)[::-1]
        return 1 if (idx < len(s) and s[idx] == "1") else 0

    async def _monitor_contention(dut, state: Dict[str, Any]) -> None:
        while state["running"]:
            await RisingEdge(dut.clk_60m)
            c = str(dut.bus_contention.value)
            if "1" in c:
                state["contention_cycles"] += 1
            hb_s = str(dut.led_status.value)
            if hb_s and hb_s[-1] == "1":
                state["hb_seen_1"] = True
            elif hb_s and hb_s[-1] == "0":
                state["hb_seen_0"] = True

    async def _spi_mode0_peer(dut, reply_bytes: Sequence[int], state: Dict[str, Any]) -> None:
        """External SPI Mode 0 target wired to pmod_uio[3:0] (MOSI=0, SCLK=1, MISO=2, CSN=3)."""
        prev_csn = 1
        prev_sclk = 0
        tx_idx = 0
        tx_bit = 7
        rx_shift = 0
        rx_bits = 0
        state["rx_bytes"] = []

        def _set_miso(oe: int, val: int) -> None:
            cur_oe = int(dut.ext_oe.value) & ~(1 << 2)
            cur_val = int(dut.ext_val.value) & ~(1 << 2)
            if oe:
                cur_oe |= (1 << 2)
            if val:
                cur_val |= (1 << 2)
            dut.ext_oe.value = cur_oe
            dut.ext_val.value = cur_val

        _set_miso(0, 0)
        while state["active"]:
            await RisingEdge(dut.clk_60m)
            bus = dut.la_tap_uio.value
            mosi = _pin_bit(bus, 0)
            sclk = _pin_bit(bus, 1)
            csn = _pin_bit(bus, 3)

            if csn == 1:
                if prev_csn == 0:
                    _set_miso(0, 0)
                tx_idx = 0
                tx_bit = 7
                rx_shift = 0
                rx_bits = 0
            else:
                if prev_csn == 1:
                    b0 = reply_bytes[0] if reply_bytes else 0xFF
                    _set_miso(1, (b0 >> 7) & 1)
                    tx_idx = 0
                    tx_bit = 7
                    rx_shift = 0
                    rx_bits = 0
                elif sclk == 1 and prev_sclk == 0:
                    rx_shift = ((rx_shift << 1) | mosi) & 0xFF
                    rx_bits += 1
                    if rx_bits == 8:
                        state["rx_bytes"].append(rx_shift)
                        rx_shift = 0
                        rx_bits = 0
                elif sclk == 0 and prev_sclk == 1:
                    tx_bit -= 1
                    if tx_bit < 0:
                        tx_bit = 7
                        tx_idx += 1
                    cur_b = reply_bytes[tx_idx] if tx_idx < len(reply_bytes) else 0xFF
                    _set_miso(1, (cur_b >> tx_bit) & 1)

            prev_csn = csn
            prev_sclk = sclk
        _set_miso(0, 0)

    async def _i2c_stuck_sda_peer(dut, target_addr: int, state: Dict[str, Any]) -> None:
        """External open-drain I2C target on pmod_uio[0]=SCL, pmod_uio[1]=SDA.

        Wedges SDA LOW after ACKing the 1st address byte until 9 recovery SCL rising edges
        are observed, then cleanly releases SDA and receives the retried transaction.
        """
        IDLE, RX_BITS, ACK_HOLD, WEDGED = 0, 1, 2, 3
        fsm = IDLE
        prev_scl = 1
        prev_sda = 1
        bit_cnt = 0
        shift_b = 0
        byte_in_txn = 0
        matched = False
        wedge_armed = True
        rec_clks = 0
        state["received_txns"] = []
        state["wedge_triggered"] = False
        state["recovery_clocks_seen"] = 0
        cur_txn: List[int] = []

        def _drive_sda_low(low: bool) -> None:
            cur_oe = int(dut.ext_oe.value) & ~(1 << I2C_PIN_SDA)
            cur_val = int(dut.ext_val.value) & ~(1 << I2C_PIN_SDA)
            if low:
                cur_oe |= (1 << I2C_PIN_SDA)
            dut.ext_oe.value = cur_oe
            dut.ext_val.value = cur_val

        _drive_sda_low(False)
        while state["active"]:
            await RisingEdge(dut.clk_60m)
            bus = dut.la_tap_uio.value
            scl = _pin_bit(bus, I2C_PIN_SCL)
            sda = _pin_bit(bus, I2C_PIN_SDA)

            if fsm == WEDGED:
                if scl == 1 and prev_scl == 0:
                    rec_clks += 1
                    state["recovery_clocks_seen"] = rec_clks
                    if rec_clks >= 9:
                        _drive_sda_low(False)
                        fsm = IDLE
                        cur_txn = []
                prev_scl, prev_sda = scl, sda
                continue

            # Detect START (SDA fall while SCL high) and STOP (SDA rise while SCL high)
            if scl == 1 and prev_scl == 1:
                if prev_sda == 1 and sda == 0:
                    fsm = RX_BITS
                    bit_cnt = 0
                    shift_b = 0
                    byte_in_txn = 0
                    matched = False
                    cur_txn = []
                    _drive_sda_low(False)
                    prev_scl, prev_sda = scl, sda
                    continue
                if prev_sda == 0 and sda == 1:
                    if cur_txn:
                        state["received_txns"].append(list(cur_txn))
                    cur_txn = []
                    fsm = IDLE
                    _drive_sda_low(False)
                    prev_scl, prev_sda = scl, sda
                    continue

            if fsm == RX_BITS:
                if scl == 1 and prev_scl == 0:
                    shift_b = ((shift_b << 1) | sda) & 0xFF
                    bit_cnt += 1
                elif scl == 0 and prev_scl == 1 and bit_cnt == 8:
                    if byte_in_txn == 0:
                        matched = (shift_b >> 1) == target_addr
                    if matched:
                        cur_txn.append(shift_b)
                        _drive_sda_low(True)
                    fsm = ACK_HOLD
                    bit_cnt = 0
            elif fsm == ACK_HOLD:
                if scl == 0 and prev_scl == 1:
                    byte_in_txn += 1
                    if matched and wedge_armed and byte_in_txn == 1:
                        # Negative control: wedge SDA LOW after first ACK!
                        wedge_armed = False
                        state["wedge_triggered"] = True
                        rec_clks = 0
                        fsm = WEDGED
                        _drive_sda_low(True)
                    else:
                        _drive_sda_low(False)
                        fsm = RX_BITS if matched else IDLE

            prev_scl, prev_sda = scl, sda
        _drive_sda_low(False)

    @cocotb.test()
    async def sim_fpga_peer_bench(dut):
        spi_hz = int(os.environ.get("FPGA_BENCH_SPI_HZ", str(DEFAULT_HOST_SPI_HZ)))
        out_dir = Path(os.environ["FPGA_BENCH_OUT_DIR"])
        exp_rev_env = os.environ.get("FPGA_BENCH_EXPECTED_HW_REV", "").strip()
        expected_hw_rev = int(exp_rev_env) if exp_rev_env else None
        allow_legacy_rev = os.environ.get("FPGA_BENCH_ALLOW_LEGACY_REV", "0").strip() == "1"

        host = SimHostSPI(dut, spi_hz=spi_hz)
        mon_state: Dict[str, Any] = {
            "running": True,
            "contention_cycles": 0,
            "hb_seen_0": False,
            "hb_seen_1": False,
        }
        mon_task = cocotb.start_soon(_monitor_contention(dut, mon_state))

        # -----------------------------------------------------------------
        # Stage 0: Cold Boot, Synchronized Reset, G_ID, CSR_HW_REV & BRAM
        # -----------------------------------------------------------------
        dut.ext_rst_n.value = 0
        dut.pll_locked.value = 1
        dut.host_cs_n.value = 1
        dut.host_sck.value = 0
        dut.host_mosi.value = 0
        dut.pmod_ui.value = 0
        dut.ext_oe.value = 0
        dut.ext_val.value = 0
        await host.tick(20)
        assert ((int(dut.led_status.value) >> 3) & 1) == 0, "rst_n LED must be LOW during reset"

        dut.ext_rst_n.value = 1
        await host.tick(30)  # > RST_HOLD_CYCLES(16) + 2-FF sync + >=10-clk release margin
        assert ((int(dut.led_status.value) >> 3) & 1) == 1, "rst_n LED must be HIGH after reset release"

        chip_id = await host.read_reg(L.CSR_BASE + L.G_ID)
        assert chip_id == L.CHIP_ID, f"G_ID mismatch: 0x{chip_id:04X} != 0x{L.CHIP_ID:04X}"

        hw_rev_raw = await host.read_reg(L.CSR_BASE + CSR_HW_REV_OFF)
        rev_meta = validate_hw_rev(
            hw_rev_raw,
            expected_hw_rev=expected_hw_rev,
            allow_legacy_rev=allow_legacy_rev,
        )

        # Live non-destructive v0.4 EXT2_DMA_TXN_HOLD hardware capability probe
        await host.write_reg(L.CSR_BASE + L.EXT2_DMA_CTRL, L.EXT2_DMA_TXN_HOLD)
        st_held = await host.read_reg(L.CSR_BASE + L.EXT2_DMA_STAT)
        await host.write_reg(L.CSR_BASE + L.EXT2_DMA_CTRL, L.EXT2_DMA_TXN_KEEP)
        st_clr = await host.read_reg(L.CSR_BASE + L.EXT2_DMA_STAT)
        assert bool((st_held >> 12) & 1) and not bool((st_clr >> 12) & 1), (
            f"v0.4 EXT2_DMA_TXN_HOLD probe failed: held=0x{st_held:04X} clr=0x{st_clr:04X}"
        )

        # FPGA Block-RAM drop-in smoke test (SRAM #3 + Code SRAM #1/#2)
        smoke = [0x5A5A, 0xA5A5, 0x1234, 0xC0DE]
        await host.write_words(L.BE_SRAM_BASE + 0x1F0, smoke)
        smoke_rb = await host.read_words(L.BE_SRAM_BASE + 0x1F0, len(smoke))
        assert smoke_rb == smoke, f"FPGA SRAM #3 smoke mismatch: {smoke_rb} != {smoke}"

        # -----------------------------------------------------------------
        # Stage 1: SPI Mode 0 External Peer + Negative Control (Bad CRC-8)
        # -----------------------------------------------------------------
        spi_bundle = P.build_spi(mode=0, bits=8, clk_div=3)
        await host.load_protocol(spi_bundle)
        await host.write_reg(L.CSR_BASE + L.LA_CTRL, 1)  # Arm 8-ch 60 MHz RLE LA

        tx_frame = SPI_TX_PAYLOAD + [crc8_atm(SPI_TX_PAYLOAD)]
        exp_reply = SPI_PEER_REPLY + [crc8_atm(SPI_PEER_REPLY)]

        peer_state: Dict[str, Any] = {"active": True, "rx_bytes": []}
        peer_task = cocotb.start_soon(_spi_mode0_peer(dut, exp_reply, peer_state))

        for b in tx_frame:
            await host.write_reg(L.CSR_BASE + L.T_TXDATA, b)
        await host.write_reg(L.CSR_BASE + L.G_CTRL, 0x01)
        for _ in range(40):
            if ((await host.read_reg(L.CSR_BASE + L.T_CTRL)) & 1) == 0:
                break
            await host.tick(40)
        rx_ok = [await host.read_reg(L.CSR_BASE + L.T_RXDATA) for _ in tx_frame]
        peer_state["active"] = False
        await peer_task

        assert peer_state["rx_bytes"] == tx_frame, f"SPI peer MOSI mismatch: {peer_state['rx_bytes']} != {tx_frame}"
        assert rx_ok == exp_reply, f"SPI positive reply mismatch: {rx_ok} != {exp_reply}"
        assert crc8_atm(rx_ok[:3]) == rx_ok[3], "Positive SPI CRC-8 check failed"

        # Negative Control #1: 1-bit flipped CRC-8 from external peer
        bad_reply = list(exp_reply)
        bad_reply[3] ^= 0x01
        bad_state: Dict[str, Any] = {"active": True, "rx_bytes": []}
        bad_task = cocotb.start_soon(_spi_mode0_peer(dut, bad_reply, bad_state))
        for b in tx_frame:
            await host.write_reg(L.CSR_BASE + L.T_TXDATA, b)
        await host.write_reg(L.CSR_BASE + L.G_CTRL, 0x01)
        for _ in range(40):
            if ((await host.read_reg(L.CSR_BASE + L.T_CTRL)) & 1) == 0:
                break
            await host.tick(40)
        rx_bad = [await host.read_reg(L.CSR_BASE + L.T_RXDATA) for _ in tx_frame]
        bad_state["active"] = False
        await bad_task

        assert rx_bad == bad_reply, f"SPI negative-control capture mismatch: {rx_bad} != {bad_reply}"
        assert crc8_atm(rx_bad[:3]) != rx_bad[3], "Negative control failed: corrupted CRC-8 unexpectedly matched!"

        await host.write_reg(L.CSR_BASE + L.LA_CTRL, 1 << 1)  # Stop & flush LA
        la_stat1 = await host.read_reg(L.CSR_BASE + L.LA_STAT)
        la_wptr1 = la_stat1 & 0x3FF
        la_raw1 = await host.read_words(L.LA_SRAM_BASE, min(la_wptr1, 512)) if la_wptr1 > 0 else []
        la_samp1 = L.decode_rle_words(la_raw1, mode_4ch=False)
        spi_csv_path = out_dir / "fpga_bench_spi_mode0.csv"
        spi_csv_path.write_text(
            format_labeled_bench_csv(
                la_samp1,
                ["mosi_uio0", "sclk_uio1", "miso_uio2", "csn_uio3", "uio4", "uio5", "uio6", "uio7"],
                stage_name="SPI_MODE0_CRC8_PEER_AND_NEG_CTRL",
                host_spi_hz=int(round(host.actual_spi_hz)),
            ),
            encoding="utf-8",
        )

        # -----------------------------------------------------------------
        # Stage 2: Hot Reload (NO Reset!) -> Autonomous I2C Stuck-SDA Recovery
        # -----------------------------------------------------------------
        assert int(dut.ext_rst_n.value) == 1, "Hot reload must NOT toggle ext_rst_n"
        # Disable previous SPI PINSEL pins [3:0] before reconfiguring for I2C
        for p_idx in range(4):
            await host.write_reg(L.CSR_BASE + L.PINSEL_BASE + p_idx, 0)

        i2c_bundle, _ = build_autonomous_i2c_recovery_bundle(div=9)
        await host.load_protocol(i2c_bundle)
        await host.write_reg(L.CSR_BASE + L.HOST_IRQ, 0)
        await host.write_reg(L.CSR_BASE + L.LA_CTRL, 1)  # Arm 60 MHz RLE LA for I2C hang + recovery

        i2c_state: Dict[str, Any] = {"active": True}
        i2c_task = cocotb.start_soon(_i2c_stuck_sda_peer(dut, I2C_TARGET_ADDR, i2c_state))

        await host.write_reg(L.CSR_BASE + L.G_CTRL, 1 << 8)  # Start Byte-Engine (autonomous!)
        await host.tick(4)
        be_led_seen = bool((int(dut.led_status.value) >> 1) & 1)

        # Wait purely on external `host_irq` pin (ZERO Host SPI traffic during autonomous recovery!)
        irq_cycles = 0
        for cyc in range(1, 35000):
            await RisingEdge(dut.clk_60m)
            if int(dut.host_irq.value) == 1:
                irq_cycles = cyc
                break
        i2c_state["active"] = False
        await i2c_task

        assert irq_cycles > 0, "Autonomous I2C recovery timed out waiting for host_irq"
        assert ((int(dut.led_status.value) >> 2) & 1) == 1, "host_irq LED must be HIGH on completion"
        assert i2c_state["wedge_triggered"], "Stuck-SDA negative control never triggered"
        assert i2c_state["recovery_clocks_seen"] >= 9, f"Expected >=9 recovery SCL clocks, got {i2c_state['recovery_clocks_seen']}"

        await host.write_reg(L.CSR_BASE + L.LA_CTRL, 1 << 1)
        stat = await host.read_words(L.BE_SRAM_BASE + 0x180, 5)
        assert stat[4] == I2C_STATUS_OK, f"Expected status 0x{I2C_STATUS_OK:04X}, got 0x{stat[4]:04X}"
        assert stat[0] == 2, f"Expected 2 attempts (1 wedged + 1 clean retry), got {stat[0]}"
        assert stat[1] == 1, f"Expected 1 autonomous 9-clock recovery, got {stat[1]}"
        expected_i2c_txn = [(I2C_TARGET_ADDR << 1) | 0, *I2C_DATA_BYTES]
        assert expected_i2c_txn in i2c_state["received_txns"], (
            f"External I2C peer did not capture clean retry frame {expected_i2c_txn}: {i2c_state['received_txns']}"
        )

        la_stat2 = await host.read_reg(L.CSR_BASE + L.LA_STAT)
        la_wptr2 = la_stat2 & 0x3FF
        la_raw2 = await host.read_words(L.LA_SRAM_BASE, min(la_wptr2, 512)) if la_wptr2 > 0 else []
        la_samp2 = L.decode_rle_words(la_raw2, mode_4ch=False)
        i2c_csv_path = out_dir / "fpga_bench_i2c_recovery.csv"
        i2c_csv_path.write_text(
            format_labeled_bench_csv(
                la_samp2,
                ["scl_uio0", "sda_uio1", "uio2", "uio3", "uio4", "uio5", "uio6", "uio7"],
                stage_name="I2C_HOT_RELOAD_STUCK_SDA_RECOVERY",
                host_spi_hz=int(round(host.actual_spi_hz)),
            ),
            encoding="utf-8",
        )

        mon_state["running"] = False
        await mon_task
        assert mon_state["contention_cycles"] == 0, f"Detected {mon_state['contention_cycles']} bus contention cycles!"
        assert mon_state["hb_seen_0"] and mon_state["hb_seen_1"], "Clock heartbeat LED did not toggle"

        report = {
            "environment": ENVIRONMENT_LABEL,
            "label_policy": rev_meta["label_policy"],
            "hw_rev_evidence_class": rev_meta["evidence_class"],
            "legacy_compat_mode": rev_meta["is_legacy_rev"],
            "mode": "sim_iverilog_top_fpga_bench",
            "host_spi_hz": int(round(host.actual_spi_hz)),
            "stage0_cold_boot": {
                "chip_id": f"0x{chip_id:04X}",
                "csr_hw_rev_addr": f"0x{L.CSR_BASE + CSR_HW_REV_OFF:04X}",
                "csr_hw_rev": f"0x{hw_rev_raw:04X}",
                "hw_rev_policy": rev_meta["hw_rev_policy"],
                "hw_rev_evidence_class": rev_meta["evidence_class"],
                "v04_dma_txn_hold_probe": True,
                "fpga_bram_smoke_ok": True,
                "rst_led_verified": True,
                "heartbeat_led_toggled": True,
            },
            "stage1_spi_mode0": {
                "tx_frame": [f"0x{b:02X}" for b in tx_frame],
                "peer_mosi_rx": [f"0x{b:02X}" for b in peer_state["rx_bytes"]],
                "rx_ok": [f"0x{b:02X}" for b in rx_ok],
                "neg_ctrl_corrupted_crc_rx": [f"0x{b:02X}" for b in rx_bad],
                "neg_ctrl_corrupted_crc_rejected": True,
                "la_rle_words": la_wptr1,
                "la_samples": len(la_samp1),
                "csv_path": str(spi_csv_path),
            },
            "stage2_hot_reload_i2c_recovery": {
                "power_cycle_or_hard_reset": False,
                "be_run_led_asserted": be_led_seen,
                "host_irq_asserted": True,
                "autonomous_irq_cycles": irq_cycles,
                "autonomous_irq_us": round(irq_cycles / (CLK_HZ / 1e6), 2),
                "attempts": stat[0],
                "recoveries": stat[1],
                "recovery_scl_clocks_seen": i2c_state["recovery_clocks_seen"],
                "status_magic": f"0x{stat[4]:04X}",
                "peer_retry_frame": [f"0x{b:02X}" for b in expected_i2c_txn],
                "la_rle_words": la_wptr2,
                "la_samples": len(la_samp2),
                "csv_path": str(i2c_csv_path),
            },
            "bus_contention_cycles": mon_state["contention_cycles"],
            "overall_pass": True,
        }
        (out_dir / "fpga_bench_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


# =============================================================================
# CLI Entry Point
# =============================================================================
def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(
        description="BRAAVOS FPGA Physical-Peer Bench Runner (`--sim` iverilog or `--port` RP2350 hardware)."
    )
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument(
        "--sim",
        action="store_true",
        help="Run live iverilog + cocotb simulation against v02/fpga/top_fpga_bench.v and fpga_sram_512x16.v.",
    )
    mode.add_argument(
        "--port",
        type=str,
        default=None,
        help="Serial device for physical RP2350 USB-CDC Host SPI bridge (e.g. /dev/ttyACM0).",
    )
    ap.add_argument(
        "--spi-hz",
        type=int,
        default=DEFAULT_HOST_SPI_HZ,
        help=f"Host SPI SCK frequency in Hz (default {DEFAULT_HOST_SPI_HZ}, recommended 4-6 MHz, max {MAX_HOST_SPI_HZ}).",
    )
    ap.add_argument(
        "--baud",
        type=int,
        default=115200,
        help="USB-CDC serial baudrate for --port mode (default 115200).",
    )
    ap.add_argument(
        "--out-dir",
        type=Path,
        default=Path(tempfile.gettempdir()) / "braavos_fpga_bench",
        help="Output directory for ENVIRONMENT = FPGA_BENCH CSV waveforms and JSON report.",
    )
    ap.add_argument(
        "--expected-hw-rev",
        type=lambda s: int(s, 0),
        default=None,
        help="Optional strict expected CSR_HW_REV (0x80FA) value (default requires exact 0x0401).",
    )
    ap.add_argument(
        "--allow-legacy-rev",
        action="store_true",
        help="Explicitly allow legacy pre-v0.4.1 CSR_HW_REV=0x0000 and label the report as LEGACY_COMPAT_PRE_V041.",
    )
    ap.add_argument(
        "--vcd",
        action="store_true",
        help="Also write fpga_bench.vcd into --out-dir when running --sim.",
    )
    return ap.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    if args.spi_hz < 100_000 or args.spi_hz > MAX_HOST_SPI_HZ:
        print(
            f"ERROR: --spi-hz {args.spi_hz} out of safe Host SPI range [100 kHz, 7.5 MHz] "
            "(see docs/PHYSICAL_TIMING_AND_PMODS.md).",
            file=sys.stderr,
        )
        return 2
    if args.spi_hz < 4_000_000 or args.spi_hz > 6_000_000:
        print(
            f"NOTE: --spi-hz {args.spi_hz/1e6:.2f} MHz is outside the recommended 4.0–6.0 MHz "
            "bring-up window (still within <= 7.5 MHz limit).",
            file=sys.stderr,
        )

    if args.sim:
        report = run_sim_bench(
            spi_hz=args.spi_hz,
            out_dir=args.out_dir,
            expected_hw_rev=args.expected_hw_rev,
            dump_vcd=args.vcd,
            allow_legacy_rev=args.allow_legacy_rev,
        )
    else:
        report = run_hardware_bench(
            port=args.port,
            baud=args.baud,
            spi_hz=args.spi_hz,
            out_dir=args.out_dir,
            expected_hw_rev=args.expected_hw_rev,
            allow_legacy_rev=args.allow_legacy_rev,
        )

    s0 = report["stage0_cold_boot"]
    s1 = report["stage1_spi_mode0"]
    s2 = report["stage2_hot_reload_i2c_recovery"]
    print(f"=== BRAAVOS FPGA PHYSICAL-PEER BENCH PASS [ENVIRONMENT = {report['environment']}] ===")
    print(f"  Label Policy   : {report['label_policy']}")
    print(f"  Mode           : {report['mode']} @ Host SPI {report['host_spi_hz']/1e6:.2f} MHz")
    print(
        f"  Stage 0 Boot   : G_ID={s0['chip_id']} CSR_HW_REV({s0['csr_hw_rev_addr']})={s0['csr_hw_rev']} "
        f"v0.4_DMA_probe={s0['v04_dma_txn_hold_probe']} BRAM_smoke={s0['fpga_bram_smoke_ok']}"
    )
    print(
        f"  Stage 1 SPI    : OK_reply={s1['rx_ok']} bad_CRC_rejected={s1['neg_ctrl_corrupted_crc_rejected']} "
        f"LA={s1['la_rle_words']} words ({s1['la_samples']} cycles) -> {s1['csv_path']}"
    )
    print(
        f"  Stage 2 I2C    : hot_reload(rst_n=1) attempts={s2['attempts']} recoveries={s2['recoveries']} "
        f"status={s2['status_magic']} HOST_IRQ={s2['host_irq_asserted']} "
        f"LA={s2['la_rle_words']} words ({s2['la_samples']} cycles) -> {s2['csv_path']}"
    )
    if "bus_contention_cycles" in report:
        print(f"  Contention     : {report['bus_contention_cycles']} cycles")
    print(f"  JSON Report    : {args.out_dir / 'fpga_bench_report.json'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
