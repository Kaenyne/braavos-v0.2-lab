"""
BRAAVOS v0.2/v0.3 — Third-Party Open-Source Verilog IP Interoperability Suite.

Eliminates self-grading bias by wiring `tt_um_lucasew0_braavos_v02` digital pins
(`uio[7:0]`) directly to unmodified, MIT-licensed third-party Verilog protocol IP
cores inside `iverilog` + `cocotb`:

  1. Alex Forencich `verilog-uart` (`uart.v` / `uart_tx.v` / `uart_rx.v`)
     - Bidirectional full-duplex UART at 115200, 500000, and 1500000 baud.
  2. Alex Forencich `verilog-i2c` (`i2c_slave.v` + `i2c_master.v`)
     - True wired-AND open-drain pull-up bus, hardware `!(oe & out)` safety check:
       (a) BRAAVOS Controller -> Forencich `i2c_slave`: multi-byte write,
           write + repeated-START read with live slave SCL clock stretching,
           and address-mismatch NACK abort.
       (b) Forencich `i2c_master` -> BRAAVOS Target (`build_i2c_target` + BE):
           matched address multi-byte write (1-cycle TCAM ACK) and mismatched
           address NACK without firmware reload.
  3. Russell Merrick `nandland/spi-master` (`SPI_Master_With_Single_CS.v`)
     - Full-duplex multi-byte SPI transfers across all 4 CPOL/CPHA modes (0..3).
  4. Alex Forencich `verilog-ethernet` (`axis_gmii_rx.v` + `lfsr.v`)
     - Full 76-byte IEEE 802.3 10BASE-T frame (7B preamble + 1B SFD + 64B payload
       + 4B live on-chip hardware CRC-32 FCS) validated by Forencich's MAC RX +
       LFSR CRC-32, plus 1-bit payload corruption and 1-bit FCS corruption rejection.
  5. Multi-Core Concurrent Interop
     - Forencich `verilog-uart` + Forencich `verilog-i2c` + Nandland `spi-master`
       all transferring concurrently with BRAAVOS on 4 barrel threads (`uio[7:0]`).
"""

from __future__ import annotations

import os
import random
import sys
import zlib

import cocotb
from cocotb.clock import Clock
from cocotb.handle import Force, HierarchyObject, Release
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

_TEST_DIR = os.path.dirname(os.path.abspath(__file__))
_V02_DIR = os.path.dirname(_TEST_DIR)
_REPO_ROOT = os.path.dirname(_V02_DIR)
_SW_DIR = os.path.join(_V02_DIR, "sw")
_EX_DIR = os.path.join(_V02_DIR, "examples")
_V01_SW_DIR = os.path.join(_REPO_ROOT, "sw")
for _p in (_SW_DIR, _EX_DIR, _V01_SW_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from braavos.byteasm import assemble as byte_assemble  # noqa: E402
import protocols as P  # noqa: E402
import rp2350_loader as L  # noqa: E402
from v02_asm import V02Asm  # noqa: E402
import v02_defs as D  # noqa: E402

# Host SPI pin indices on ui_in / uo_out
SCK, CSN, MOSI = 7, 6, 5
MISO = 7

# tb_v02_interop.v interop_mode encodings
MODE_IDLE = 0
MODE_UART = 1
MODE_I2C = 2
MODE_SPI = 3
MODE_ETH = 4
MODE_CONCURRENT = 5


class V02Host:
    """Bit-banged Host SPI Master matching `src/braavos_host_spi.v`."""

    def __init__(self, dut, half: int = 5):
        self.dut = dut
        self.half = half
        self.ui = 1 << CSN
        dut.ui_in.value = self.ui

    def _set(self, bit: int, val: int):
        if val:
            self.ui |= 1 << bit
        else:
            self.ui &= ~(1 << bit)
        self.dut.ui_in.value = self.ui

    async def xfer(self, data):
        clk = self.dut.clk
        out = []
        self._set(CSN, 0)
        await ClockCycles(clk, self.half)
        for byte in data:
            rx = 0
            for i in range(7, -1, -1):
                self._set(MOSI, (byte >> i) & 1)
                await ClockCycles(clk, self.half)
                rx = (rx << 1) | ((int(self.dut.uo_out.value) >> MISO) & 1)
                self._set(SCK, 1)
                await ClockCycles(clk, self.half)
                self._set(SCK, 0)
            out.append(rx)
        await ClockCycles(clk, self.half)
        self._set(CSN, 1)
        await ClockCycles(clk, self.half)
        return out

    async def write(self, addr: int, words):
        frame = L.encode_write_frame(addr, words)
        await self.xfer(frame)

    async def read(self, addr: int, n: int = 1):
        frame = L.encode_read_frame(addr, n)
        rx = await self.xfer(frame)
        words = L.decode_read_frame(rx, n)
        return words[0] if n == 1 else words

    async def load_bundle(self, bundle: P.ProtocolBundle, start: bool = False):
        """Load any ProtocolBundle in glitch-free order (T_LANECFG before PINSEL)."""
        await self.write(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9))
        await self.write(D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5))

        tdm_cfg, w0, w1 = D.pack_wheel(bundle.wheel)
        await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

        for tid, tb in sorted(bundle.threads.items()):
            await self.write(D.code_addr_lo(tid, 0), tb.words_u16)
            pc_cfg = ((tb.trap_pc & 0x7F) << 8) | (tb.start_pc & 0x7F)
            await self.write(
                D.thr_csr(tid, D.T_PC_CFG),
                [pc_cfg, tb.div, tb.shift, tb.lanecfg, tb.lanein0, tb.lanein1],
            )

        for pin_idx, en, tid, lane in bundle.pinsel:
            await self.write(D.csr_addr(D.PINSEL_BASE + pin_idx), D.pinsel_val(en, tid, lane))

        if bundle.be_words:
            await self.write(D.csr_addr(D.G_CTRL), 1 << 10)  # BE reset
            await self.write(D.BE_SRAM_BASE, bundle.be_words)

        for crc_idx, cfg, poly, init in bundle.crcs:
            base = D.CRC0_BASE if crc_idx == 0 else D.CRC1_BASE
            await self.write(
                D.csr_addr(base),
                [
                    cfg & 0xFFFF,
                    poly & 0xFFFF,
                    (poly >> 16) & 0xFFFF,
                    init & 0xFFFF,
                    (init >> 16) & 0xFFFF,
                    init & 0xFFFF,
                    (init >> 16) & 0xFFFF,
                ],
            )

        for idx, lut, in_cfg, cfg in bundle.clcs:
            await self.write(D.clc_csr(idx, 0), [lut, in_cfg, cfg])

        for rule, val, mask, act in bundle.tcam_rules:
            await self.write(D.tcam_csr(rule, 0), [val, mask, act])

        if bundle.tcam_ctrl is not None:
            await self.write(D.csr_addr(D.TCAM_CTRL), bundle.tcam_ctrl)

        if start:
            g = bundle.thread_mask | ((1 << 8) if bundle.be_words else 0)
            await self.write(D.csr_addr(D.G_CTRL), g)


def _init_tb_inputs(dut, mode: int = MODE_IDLE):
    dut.ena.value = 1
    dut.ui_in.value = 1 << CSN
    dut.interop_mode.value = mode
    dut.ip_rst.value = 1

    # Forencich UART defaults
    dut.uart_s_axis_tdata.value = 0
    dut.uart_s_axis_tvalid.value = 0
    dut.uart_m_axis_tready.value = 1
    dut.uart_prescale.value = 65

    # Forencich I2C defaults
    dut.i2c_slave_bus_en.value = 0
    dut.i2c_master_bus_en.value = 0
    dut.i2c_ext_sda_low.value = 0
    dut.i2c_ext_scl_low.value = 0

    dut.i2cs_release_bus.value = 0
    dut.i2cs_s_axis_tdata.value = 0
    dut.i2cs_s_axis_tvalid.value = 0
    dut.i2cs_s_axis_tlast.value = 0
    dut.i2cs_m_axis_tready.value = 1
    dut.i2cs_enable.value = 0
    dut.i2cs_device_address.value = 0x50
    dut.i2cs_device_address_mask.value = 0x7F

    dut.i2cm_cmd_address.value = 0
    dut.i2cm_cmd_start.value = 0
    dut.i2cm_cmd_read.value = 0
    dut.i2cm_cmd_write.value = 0
    dut.i2cm_cmd_write_multiple.value = 0
    dut.i2cm_cmd_stop.value = 0
    dut.i2cm_cmd_valid.value = 0
    dut.i2cm_s_axis_tdata.value = 0
    dut.i2cm_s_axis_tvalid.value = 0
    dut.i2cm_s_axis_tlast.value = 0
    dut.i2cm_m_axis_tready.value = 1
    dut.i2cm_prescale.value = 40
    dut.i2cm_stop_on_idle.value = 0

    # Nandland SPI defaults
    dut.spi_mode_sel.value = 0
    dut.spi_tx_count.value = 1
    dut.spi_tx_byte.value = 0
    dut.spi_tx_dv.value = 0

    # Forencich Ethernet defaults
    dut.eth_corrupt_en.value = 0
    dut.eth_corrupt_bit_idx.value = 0


_clock_task = None
_powered_up = False


async def _power_up(dut):
    """Gate-level only: start every BRAAVOS flop (and any latch) at a deterministic 0/1.

    Walks ONLY `dut.user_project` (never touching the third-party MIT Verilog IP cores)
    and supports both IHP PDK standard-cell flops (`_dfrb`, `_dfbb`, `_dfq`, `_dlh`)
    and Yosys generic gate-level flops (`$_DFF*`, `$_DFFE*`, `$_SDFF*`, `$_ADFF*`,
    `$_DLATCH*`). Matches v0.1/v0.2 `POWERUP_SEED` (default 1) so gates cannot stall
    on reconvergent X-propagation during synchronous reset.
    """
    seed = int(os.environ.get("POWERUP_SEED", "1"))
    rng = random.Random(seed)
    cells = [c for c in dut.user_project if isinstance(c, HierarchyObject)]

    def _find_q(cell):
        if hasattr(cell, "Q"):
            return cell.Q
        for sub in cell:
            if sub._name == "Q":
                return sub
        return None

    pdk_flops = [
        q
        for c in cells
        if ("_dfrb" in c._def_name or "_dfbb" in c._def_name or "_dfq" in c._def_name)
        for q in (_find_q(c),)
        if q is not None
    ]
    pdk_latches = [
        q
        for c in cells
        if "_dlh" in c._def_name
        for q in (_find_q(c),)
        if q is not None
    ]

    yosys_flops = []
    yosys_latches = []
    if not pdk_flops:
        yosys_flops = [
            q
            for c in cells
            if (
                "$_DFF" in c._def_name
                or "$_SDFF" in c._def_name
                or "$_ADFF" in c._def_name
            )
            for q in (_find_q(c),)
            if q is not None
        ]
        yosys_latches = [
            q
            for c in cells
            if "$_DLATCH" in c._def_name
            for q in (_find_q(c),)
            if q is not None
        ]

    flops = pdk_flops or yosys_flops
    latches = pdk_latches or yosys_latches
    assert flops, "no flops found in dut.user_project gate-level netlist"

    # If a custom cell library (e.g. cells_randinit.v) already initialized every Yosys
    # flop to a clean 0/1 at t=0 via +POWERUP_SEED, preserve that initialization.
    if yosys_flops and all(str(q.value) in ("0", "1") for q in yosys_flops[:64]):
        dut._log.info(
            f"power-up: {len(yosys_flops)} Yosys flops pre-initialized by cell library (POWERUP_SEED={seed})"
        )
        return

    if yosys_flops:
        # Yosys simcells.v models `Q` as `output reg Q`; direct deposit sets power-up
        # state cleanly in Icarus Verilog without Force/Release net-reversion artifacts.
        for q in yosys_flops + yosys_latches:
            q.value = rng.getrandbits(1)
        await ClockCycles(dut.clk, 2, FallingEdge)
        dut._log.info(
            f"power-up (Yosys, POWERUP_SEED={seed}): {len(yosys_flops)} flops and "
            f"{len(yosys_latches)} latches randomized"
        )
        return

    # IHP PDK stdcells drive `Q` from a UDP primitive: Force -> 2 falling edges -> Release.
    for q in pdk_flops + pdk_latches:
        q.value = Force(rng.getrandbits(1))
    await ClockCycles(dut.clk, 2, FallingEdge)
    for q in pdk_flops:
        q.value = Release()
    if pdk_latches:
        await ClockCycles(dut.clk, 6, FallingEdge)
        for q in pdk_latches:
            q.value = Release()
    dut._log.info(
        f"power-up (PDK, POWERUP_SEED={seed}): {len(pdk_flops)} flops and {len(pdk_latches)} latches randomized"
    )


async def wait_threads_halted(
    host: V02Host, dut, thread_mask: int, max_polls: int = 40, poll_gap: int = 20
) -> int:
    """Poll external Host SPI CSR `G_CTRL` until all threads in `thread_mask` halt."""
    g_ctrl = thread_mask
    for _ in range(max_polls):
        g_ctrl = await host.read(D.csr_addr(D.G_CTRL))
        if (g_ctrl & thread_mask) == 0:
            return g_ctrl
        await ClockCycles(dut.clk, poll_gap)
    raise AssertionError(
        f"Timed out waiting for threads mask 0x{thread_mask:X} to halt (G_CTRL=0x{g_ctrl:04X})"
    )


async def reset_interop(dut, mode: int, period_ns: float = 16.668) -> V02Host:
    global _clock_task, _powered_up
    if _clock_task is None or _clock_task.done():
        _clock_task = cocotb.start_soon(Clock(dut.clk, period_ns, unit="ns").start())
    _init_tb_inputs(dut, mode=mode)
    dut.rst_n.value = 0
    if os.environ.get("GATES") == "yes" and not _powered_up:
        _powered_up = True
        await _power_up(dut)
    await ClockCycles(dut.clk, 12)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 6)
    dut.ip_rst.value = 0
    await ClockCycles(dut.clk, 6)
    return V02Host(dut)


# =============================================================================
# BRAAVOS Protocol Builders Specific to Interop Roles
# =============================================================================
def build_i2c_controller_wr_rs_rd(
    div: int = 9,
    sda_pin: int = 0,
    scl_pin: int = 1,
    n_write_bytes: int = 2,
    n_read_bytes: int = 3,
) -> P.ProtocolBundle:
    """I2C Controller: START -> Write (addr_w + data) -> Repeated-START -> Read N bytes -> STOP.

    TX FIFO receives: `[addr_w, wdata..., addr_r]` (`n_write_bytes` total write bytes including `addr_w`,
    followed by `addr_r`).
    RX FIFO produces: `n_read_bytes` received bytes (MSB-first).
    Uses hardware open-drain (`od_mask=0x3`) and full SCL clock-stretch waits (`wait PIN_1 1`)
    on every single bit so Forencich `i2c_slave` clock stretching works seamlessly.
    """
    assert n_write_bytes >= 1 and n_read_bytes >= 1
    asm = V02Asm()

    # --- Phase 1: START + Write n_write_bytes (addr_w + payload bytes) ---
    asm.insn(tx="C0")                                            # SDA=0 while SCL=1 -> START
    asm.set_y(n_write_bytes - 1, ss="L1_0")                      # SCL=0, Y = write byte count - 1
    asm.label("wr_byte")
    asm.rpt(body_len=4, count=8, tx="PULL")                      # Pull byte, arm 8-bit TX RPT
    asm.insn(tx="TSR", ss="L1_0")                                # Q1: SCL=0, SDA=bit (OD)
    asm.insn(ss="L1_1")                                          # Q2: release SCL
    asm.wait("PIN_1", 1)                                         # Q3: wait SCL=1 (stretch)
    asm.insn(ss="L1_0")                                          # Q4: pull SCL=0
    # 9th bit: ACK check
    asm.insn(tx="C1", ss="L1_0")                                 # Release SDA
    asm.insn(ss="L1_1")                                          # Release SCL
    asm.wait("PIN_1", 1)                                         # Wait SCL=1
    asm.jpin(0, 1, "nack_stop")                                  # Abort with STOP if NACK (SDA==1)
    asm.jnz_y("wr_byte", ss="L1_0")                              # SCL=0; next write byte if Y!=0

    # --- Phase 2: Repeated-START + addr_r ---
    asm.insn(tx="C1", ss="L1_0")                                 # Ensure SDA=1 while SCL=0
    asm.insn(ss="L1_1")                                          # Release SCL=1
    asm.wait("PIN_1", 1)                                         # Wait SCL=1 (both SDA=1, SCL=1)
    asm.insn(tx="C0")                                            # SDA=0 while SCL=1 -> REPEATED-START!
    asm.insn(ss="L1_0")                                          # SCL=0
    asm.rpt(body_len=4, count=8, tx="PULL")                      # Pull addr_r, arm 8-bit TX RPT
    asm.insn(tx="TSR", ss="L1_0")
    asm.insn(ss="L1_1")
    asm.wait("PIN_1", 1)
    asm.insn(ss="L1_0")
    # 9th bit: ACK check for addr_r
    asm.insn(tx="C1", ss="L1_0")
    asm.insn(ss="L1_1")
    asm.wait("PIN_1", 1)
    asm.jpin(0, 1, "nack_stop")
    asm.set_y(n_read_bytes - 1, ss="L1_0")                       # SCL=0, Y = read byte count - 1

    # --- Phase 3: Read n_read_bytes (ACK bytes 0..N-2, NACK final byte) ---
    asm.label("rd_byte")
    asm.rpt(body_len=4, count=8, tx="C1", rx="CLR")              # Release SDA, clear RSR, arm 8-bit RX RPT
    asm.insn(ss="L1_0")                                          # Q1: SCL=0 (slave drives SDA / stretches)
    asm.insn(ss="L1_1")                                          # Q2: release SCL
    asm.wait("PIN_1", 1)                                         # Q3: wait SCL=1 (supports slave stretch!)
    asm.insn(rx="SAMP_L0", ss="L1_0")                            # Q4: sample SDA while SCL high -> pull SCL=0
    # Wait: SAMP_L0 executes on the same slot as ss=L1_0; uio_s2 is 2-FF registered so SDA is still valid!
    # Master sends ACK (0) if more bytes follow, else NACK (1) on final byte
    asm.jnz_y("send_ack", rx="PUSH")                             # Push read byte; if Y!=0 -> send ACK
    # Final byte: send NACK (SDA=1)
    asm.insn(tx="C1", ss="L1_0")                                 # Release SDA=1 (NACK)
    asm.insn(ss="L1_1")                                          # Release SCL=1
    asm.wait("PIN_1", 1)                                         # Wait SCL=1
    asm.jmp("do_stop", ss="L1_0")                                # SCL=0 -> STOP

    asm.label("send_ack")
    asm.insn(tx="C0", ss="L1_0")                                 # Pull SDA=0 (ACK)
    asm.insn(ss="L1_1")                                          # Release SCL=1
    asm.wait("PIN_1", 1)                                         # Wait SCL=1
    asm.jmp("rd_byte", ss="L1_0")                                # SCL=0 -> next read byte

    # --- STOP ---
    asm.label("nack_stop")
    asm.insn(ss="L1_0")
    asm.label("do_stop")
    asm.insn(tx="C0", ss="L1_0")                                 # SDA=0, SCL=0
    asm.insn(ss="L1_1")                                          # Release SCL=1
    asm.wait("PIN_1", 1)                                         # Wait SCL=1
    asm.insn(tx="C1")                                            # Release SDA=1 while SCL=1 -> STOP
    asm.halt()

    # 8-bit TX, 8-bit RX, MSB-first, manual PULL / PUSH
    t0_shift = (7 << 0) | (7 << 4) | (0 << 8)
    # Open-drain on lanes 0 & 1 (od_mask=0x3), init_out=0x3 (released), init_oe=0x3
    t0_lanecfg = (0x3 << 8) | (0x3 << 4) | 0x3
    t0_lanein0 = (scl_pin << 8) | sda_pin

    t0 = P.ThreadBundle(
        tid=0,
        role="I2C Controller WR+RS+RD",
        asm=asm,
        div=div,
        shift=t0_shift,
        lanecfg=t0_lanecfg,
        lanein0=t0_lanein0,
    )
    return P.ProtocolBundle(
        name="I2C_CTRL_WR_RS_RD",
        description="I2C Controller with Write + Repeated-START Read + Clock-Stretch Support",
        wheel=[0, 1, 2, 3],
        threads={0: t0},
        pinsel=[(sda_pin, 1, 0, 0), (scl_pin, 1, 0, 1)],
    )


def build_spi_slave(
    mode: int,
    n_bytes: int = 4,
    tid: int = 0,
    miso_pin: int = 0,
    mosi_pin: int = 1,
    sclk_pin: int = 2,
    cs_pin: int = 3,
) -> P.ProtocolBundle:
    """Full-duplex SPI Slave (Modes 0..3) interoperating with Nandland SPI_Master_With_Single_CS.

    Pin mapping:
      - lane 0 out -> `miso_pin` (tri-stated when CS_N == 1; driven only while CS_N == 0)
      - lane 0 in  <- `mosi_pin`
      - lane 1 in  <- `sclk_pin`
      - lane 2 in  <- `cs_pin`
    """
    assert mode in (0, 1, 2, 3)
    cpol = (mode >> 1) & 1
    cpha = mode & 1
    lead_wait = "PIN_1" if cpol == 0 else "PIN_0"
    trail_wait = "PIN_0" if cpol == 0 else "PIN_1"

    asm = V02Asm()
    asm.wait("PIN_0", 2)                                         # Wait CS_N == 0
    asm.set_y(n_bytes - 1)                                       # Byte counter
    asm.label("byte_loop")
    if cpha == 0:
        asm.insn(tx="PULL", oe="L0_DRV")                         # Pull TX byte, drive MISO
        asm.insn(tx="TSR")                                       # Pre-stage MSB before 1st leading edge
        asm.rpt(body_len=4, count=7)                             # Bits 7..1
        asm.wait(lead_wait, 1)                                   # Wait leading edge
        asm.insn(rx="SAMP_L0")                                   # Sample MOSI on leading edge
        asm.wait(trail_wait, 1)                                  # Wait trailing edge
        asm.insn(tx="TSR")                                       # Shift next MISO bit on trailing edge
        asm.wait(lead_wait, 1)                                   # Bit 0 leading edge
        asm.insn(rx="SAMP_L0")                                   # Sample MOSI bit 0 (autopush!)
        asm.wait(trail_wait, 1)                                  # Bit 0 trailing edge
        asm.jnz_y("byte_loop")                                   # Next byte
    else:
        asm.rpt(body_len=4, count=8, tx="PULL", oe="L0_DRV")     # Pull TX byte, drive MISO, arm 8b loop
        asm.wait(lead_wait, 1)                                   # Wait leading edge
        asm.insn(tx="TSR")                                       # Drive MISO bit on leading edge
        asm.wait(trail_wait, 1)                                  # Wait trailing edge
        asm.insn(rx="SAMP_L0")                                   # Sample MOSI on trailing edge (autopush!)
        asm.jnz_y("byte_loop")                                   # Next byte
    asm.wait("PIN_1", 2)                                         # Wait CS_N == 1
    asm.halt(oe="L0_HIZ")                                        # Release MISO to Hi-Z and halt

    # 8-bit TX, 8-bit RX, MSB-first, autopush=1
    t_shift = (7 << 0) | (7 << 4) | (0 << 8) | (1 << 10)
    # Initial OE=0 (MISO Hi-Z until CS_N asserts)
    t_lanecfg = 0x0000
    t_lanein0 = (sclk_pin << 8) | mosi_pin
    t_lanein1 = cs_pin

    tb = P.ThreadBundle(
        tid=tid,
        role=f"SPI Mode {mode} Slave",
        asm=asm,
        div=0,
        shift=t_shift,
        lanecfg=t_lanecfg,
        lanein0=t_lanein0,
        lanein1=t_lanein1,
    )
    return P.ProtocolBundle(
        name=f"SPI_SLAVE_M{mode}",
        description=f"Full-duplex SPI Mode {mode} Slave (CPOL={cpol}, CPHA={cpha})",
        wheel=[0, 1, 2, 3],
        threads={tid: tb},
        pinsel=[(miso_pin, 1, tid, 0)],
    )


def build_10baset_frame_tx_with_live_fcs(
    payload_bytes: bytes,
    tdp_pin: int = 0,
    tdn_pin: int = 1,
) -> P.ProtocolBundle:
    """Full IEEE 802.3 10BASE-T Ethernet frame transmitter with live on-chip HW CRC-32 FCS.

    Emits on `uio[tdp_pin]/uio[tdn_pin]` at exact 10.000 Mbps differential Manchester
    (3-slot TDM wheel `[0, 1, 2]` -> 3 clocks/half-bit, 6 clocks/bit):
      - 7 bytes Preamble (`0x55` x 7) + 1 byte SFD (`0xD5`)  [4 x 16-bit words]
      - 64 bytes Payload                                     [32 x 16-bit words]
      - 4 bytes Live On-Chip IEEE 802.3 CRC-32 FCS           [2 x 16-bit words]

    Architecture:
      - Thread 0: 10.000 Mbps 10BASE-T differential-Manchester PHY TX (`autopull=1`).
      - Thread 1: Hardware CRC-32 feeder shifting the 32 payload words (512 bits) into
        `CRC0` at 20 MHz (57 clocks/word vs 96 clocks/word on wire) and firing `T1_IRQ`.
      - Byte-Engine (SRAM #3): streams 4 preamble+SFD words + 32 payload words from
        SRAM #3 (`0x0100..0x0123`) to T0 (and the 32 payload words to T1), wakes on
        `T1_IRQ`, reads `~CRC0_VAL_LO` and `~CRC0_VAL_HI`, and appends both FCS words
        into `T0_TXDATA` with zero gap on the wire.
    """
    assert len(payload_bytes) == 64 and (len(payload_bytes) % 2) == 0

    # Thread 0: 10BASE-T differential Manchester TX (4 instructions!)
    tx = V02Asm()
    tx.insn(flow="PULL_WAIT")                                    # Wait for first preamble word from BE
    tx.label("bit_loop")
    tx.insn(tx="DIFF_PEEK", oe="DIFF_DRV")                       # Half-bit 1 (3 clks): l0=~b, l1=b
    tx.jflag("TSR_HAS", "bit_loop", tx="DIFF_SHIFT")             # Half-bit 2 (3 clks): l0=b, l1=~b, autopull
    tx.halt(tx="IDLE_DIFF")                                      # Clean EOF: l0=0, l1=0, oe=00

    t0_shift = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 9)       # 16b LSB-first, autopull=1
    t0 = P.ThreadBundle(tid=0, role="10BASE-T Frame TX", asm=tx, div=0, shift=t0_shift, lanecfg=0)

    # Thread 1: Hardware CRC-32 feeder (32 payload words = 512 bits -> CRC0 -> IRQ)
    crc_feed = V02Asm()
    crc_feed.set_y(31, crc="INIT")                               # 32 words, init CRC0 = 0xFFFFFFFF
    crc_feed.label("w_loop")
    crc_feed.insn(flow="PULL_WAIT")                              # Pull next payload word from T1_TXDATA
    crc_feed.rpt(body_len=1, count=16)                           # Shift 16 bits LSB-first into CRC0
    crc_feed.insn(tx="TSR", crc="TX")
    crc_feed.jnz_y("w_loop")                                     # Loop 32 times
    crc_feed.irq(host_irq=0)                                     # Notify Byte-Engine CRC0 is final
    crc_feed.halt()

    t1_shift = (15 << 0) | (15 << 4) | (1 << 8) | (0 << 9)       # 16b LSB-first, explicit PULL_WAIT
    t1 = P.ThreadBundle(tid=1, role="CRC-32 Feeder", asm=crc_feed, div=0, shift=t1_shift, lanecfg=0)

    # Pack preamble+SFD (4 words) + payload (32 words) for SRAM #3 at 0x0100
    pre_words = [0x5555, 0x5555, 0x5555, 0xD555]
    pay_words = [
        payload_bytes[i] | (payload_bytes[i + 1] << 8)
        for i in range(0, len(payload_bytes), 2)
    ]

    # Byte-Engine streamer & live HW CRC-32 FCS appender
    be_prog, _ = byte_assemble(
        """
            li     r5, PRE_BASE         ; SRAM #3 pointer to preamble+SFD (4 words)
            ldi    r6, 4                ; 4 preamble+SFD words -> T0 only
        pre_loop:
            in     r3, T0_CTRL
            andi   r3, 0x08             ; T0 TX FIFO full?
            bne    pre_loop
            ld     r1, [r5]
            out    r1, T0_TXDATA
            addi   r5, r5, 1
            addi   r6, r6, -1
            bne    pre_loop

            ldi    r6, 32               ; 32 payload words -> BOTH T0 (wire) and T1 (CRC0)
        pay_loop:
            ld     r1, [r5]
        wait_t0:
            in     r3, T0_CTRL
            andi   r3, 0x08             ; T0 TX FIFO full?
            bne    wait_t0
            out    r1, T0_TXDATA
        wait_t1:
            in     r3, T1_CTRL
            andi   r3, 0x08             ; T1 TX FIFO full?
            bne    wait_t1
            out    r1, T1_TXDATA
            addi   r5, r5, 1
            addi   r6, r6, -1
            bne    pay_loop

            waitev 0x40                 ; Wait for T1_IRQ (all 512 payload bits folded in CRC0)
            li     r4, 0xFFFF
            in     r1, CRC0_VAL_LO
            xor    r1, r4               ; Final IEEE 802.3 bitwise inversion (FCS low 16b)
        wait_fcs_lo:
            in     r3, T0_CTRL
            andi   r3, 0x08
            bne    wait_fcs_lo
            out    r1, T0_TXDATA

            in     r2, CRC0_VAL_HI
            xor    r2, r4               ; Final IEEE 802.3 bitwise inversion (FCS high 16b)
        wait_fcs_hi:
            in     r3, T0_CTRL
            andi   r3, 0x08
            bne    wait_fcs_hi
            out    r2, T0_TXDATA
            halt
        """,
        consts={
            "PRE_BASE": 0x0100,
            "T0_CTRL": (0 << 5) | D.T_CTRL,
            "T0_TXDATA": (0 << 5) | D.T_TXDATA,
            "T1_CTRL": (1 << 5) | D.T_CTRL,
            "T1_TXDATA": (1 << 5) | D.T_TXDATA,
            "CRC0_VAL_LO": D.CRC0_BASE + 5,
            "CRC0_VAL_HI": D.CRC0_BASE + 6,
        },
    )

    # Hardware CRC0: IEEE 802.3 CRC-32 tapping T1 TX (width=32 -> wm1=31, reflect=1, en=1, tid=1, dir=TX)
    crc0_cfg = 31 | (1 << 5) | (1 << 6) | (1 << 7) | (0 << 9)

    return P.ProtocolBundle(
        name="ETH_10BASET_64B_LIVE_FCS",
        description="10BASE-T Full IEEE 802.3 Frame (7B Pre + SFD + 64B Payload + Live HW CRC-32 FCS)",
        wheel=[0, 1, 2],
        threads={0: t0, 1: t1},
        pinsel=[(tdp_pin, 1, 0, 0), (tdn_pin, 1, 0, 1)],
        crcs=[(0, crc0_cfg, 0xEDB88320, 0xFFFFFFFF)],
        be_words=be_prog,
        metadata={
            "sram_frame_base": 0x0100,
            "sram_frame_words": pre_words + pay_words,
        },
    )


# =============================================================================
# Third-Party IP Driver Coroutines (AXI-Stream / Command Helpers)
# =============================================================================
async def forencich_uart_send(dut, data_bytes):
    """Stream bytes into Forencich `verilog-uart` `uart_tx` AXI-Stream input."""
    for b in data_bytes:
        while int(dut.uart_s_axis_tready.value) == 0:
            await RisingEdge(dut.clk)
        dut.uart_s_axis_tdata.value = b & 0xFF
        dut.uart_s_axis_tvalid.value = 1
        await RisingEdge(dut.clk)
        dut.uart_s_axis_tvalid.value = 0
        # Wait 1 cycle for uart_tx to register acceptance and drop tready
        await RisingEdge(dut.clk)
    while int(dut.uart_tx_busy.value) == 1:
        await RisingEdge(dut.clk)


async def forencich_uart_recv(dut, expected_count: int, max_cycles: int = 100000):
    """Collect bytes from Forencich `verilog-uart` `uart_rx` AXI-Stream output."""
    got = []
    timestamps = []
    dut.uart_m_axis_tready.value = 1
    for _ in range(max_cycles):
        await RisingEdge(dut.clk)
        if int(dut.uart_m_axis_tvalid.value) == 1:
            got.append(int(dut.uart_m_axis_tdata.value))
            timestamps.append(int(dut.sim_cycle_cnt.value))
            if len(got) >= expected_count:
                break
    return got, timestamps


async def nandland_spi_master_burst(dut, mode: int, tx_bytes):
    """Run a multi-byte CS-framed burst through Nandland `SPI_Master_With_Single_CS`."""
    dut.spi_mode_sel.value = mode
    dut.spi_tx_count.value = len(tx_bytes)
    dut.spi_tx_dv.value = 0
    await ClockCycles(dut.clk, 4)

    rx_bytes = []
    timestamps = []

    async def rx_capture():
        for _ in range(len(tx_bytes) * 1000 + 2000):
            await RisingEdge(dut.clk)
            if int(dut.spi_rx_dv.value) == 1:
                rx_bytes.append(int(dut.spi_rx_byte.value))
                timestamps.append(int(dut.sim_cycle_cnt.value))
                if len(rx_bytes) >= len(tx_bytes):
                    break

    cap_task = cocotb.start_soon(rx_capture())

    for b in tx_bytes:
        while int(dut.spi_tx_ready.value) == 0:
            await RisingEdge(dut.clk)
        dut.spi_tx_byte.value = b & 0xFF
        dut.spi_tx_dv.value = 1
        await RisingEdge(dut.clk)
        dut.spi_tx_dv.value = 0
        await RisingEdge(dut.clk)

    await cap_task
    # Wait for CS_n to return high after final byte
    for _ in range(500):
        await RisingEdge(dut.clk)
        if int(dut.spi_cs_n.value) == 1:
            break
    assert int(dut.spi_cs_n.value) == 1, "Nandland SPI_Master did not deassert CS_n"
    return rx_bytes, timestamps


# =============================================================================
# TEST 1: Forencich verilog-uart <-> BRAAVOS Bidirectional Full-Duplex
# =============================================================================
@cocotb.test()
async def test_01_uart_forencich_full_duplex(dut):
    """Verify full-duplex UART interop with unmodified Forencich `verilog-uart`
    across 115200 baud, 500000 baud, and 1.500 Mbps with zero framing/overrun errors.
    """
    test_cases = [
        # (baud, prescale = 60e6 / (baud * 8), braavos_tx, forencich_tx)
        (115200, 65, [0x55, 0xA3, 0xC9, 0x0F], [0x3C, 0xF0, 0x17, 0x81]),
        (500000, 15, [0x12, 0x34, 0x56, 0x78], [0x9A, 0xBC, 0xDE, 0xF0]),
        (1_500_000, 5, [0xDE, 0xAD, 0xBE, 0xEF], [0xCA, 0xFE, 0x42, 0x99]),
    ]

    for baud, prescale, brv_tx_bytes, ip_tx_bytes in test_cases:
        host = await reset_interop(dut, mode=MODE_UART)
        dut.uart_prescale.value = prescale
        await ClockCycles(dut.clk, 4)

        bundle = P.build_uart(baud=baud, tx_pin=0, rx_pin=1)
        await host.load_bundle(bundle, start=False)

        for b in brv_tx_bytes:
            await host.write(D.thr_csr(0, D.T_TXDATA), b)

        # Start Forencich UART RX listener & Forencich UART TX sender concurrently with BRAAVOS
        rx_task = cocotb.start_soon(
            forencich_uart_recv(dut, len(brv_tx_bytes), max_cycles=len(brv_tx_bytes) * prescale * 120 + 2000)
        )
        await host.write(D.csr_addr(D.G_CTRL), 0x0003)  # Start BRAAVOS T0 (TX) & T1 (RX)
        tx_task = cocotb.start_soon(forencich_uart_send(dut, ip_tx_bytes))

        got_at_forencich, _ = await rx_task
        await tx_task
        await ClockCycles(dut.clk, prescale * 16 + 40)

        got_at_braavos = [await host.read(D.thr_csr(1, D.T_RXDATA)) for _ in range(len(ip_tx_bytes))]

        frame_errs = int(dut.uart_frame_err_cnt.value)
        overrun_errs = int(dut.uart_overrun_err_cnt.value)
        contention = int(dut.bus_contention_cnt.value)

        assert contention == 0, f"UART {baud}: bus contention count = {contention}"
        assert frame_errs == 0, f"UART {baud}: Forencich uart_rx framing error count = {frame_errs}"
        assert overrun_errs == 0, f"UART {baud}: Forencich uart_rx overrun error count = {overrun_errs}"
        assert got_at_forencich == brv_tx_bytes, (
            f"UART {baud}: Forencich RX mismatch: exp {[hex(x) for x in brv_tx_bytes]}, "
            f"got {[hex(x) for x in got_at_forencich]}"
        )
        assert got_at_braavos == ip_tx_bytes, (
            f"UART {baud}: BRAAVOS RX mismatch: exp {[hex(x) for x in ip_tx_bytes]}, "
            f"got {[hex(x) for x in got_at_braavos]}"
        )

        dut._log.info(
            f"INTEROP UART {baud} baud (prescale={prescale}) PASS: "
            f"BRAAVOS->Forencich={[hex(x) for x in got_at_forencich]}, "
            f"Forencich->BRAAVOS={[hex(x) for x in got_at_braavos]}, "
            f"frame_err=0, overrun_err=0"
        )


# =============================================================================
# TEST 2: Forencich verilog-i2c (i2c_slave + i2c_master) <-> BRAAVOS (Open-Drain)
# =============================================================================
@cocotb.test()
async def test_02_i2c_forencich_open_drain_bidirectional(dut):
    """Verify full bidirectional I2C interop on a true wired-AND open-drain pull-up bus
    with hardware cycle-by-cycle `!(oe & out)` safety checking:
      Part A: BRAAVOS Controller <-> Forencich `i2c_slave`
              (1) Multi-byte write, (2) Write + Repeated-START Read w/ slave SCL stretch,
              (3) Address-mismatch NACK abort.
      Part B: Forencich `i2c_master` <-> BRAAVOS Target (`build_i2c_target` + BE)
              (1) Matched addr 0x50 multi-byte write (1-cyc TCAM ACK),
              (2) Mismatched addr 0x51 NACK without firmware reload.
    """
    target_addr = 0x50

    # -------------------------------------------------------------------------
    # PART A1: BRAAVOS Controller -> Forencich i2c_slave (Multi-Byte Write)
    # -------------------------------------------------------------------------
    host = await reset_interop(dut, mode=MODE_I2C)
    dut.i2c_slave_bus_en.value = 1
    dut.i2c_master_bus_en.value = 0
    dut.i2cs_enable.value = 1
    dut.i2cs_device_address.value = target_addr
    dut.i2cs_device_address_mask.value = 0x7F
    dut.i2cs_m_axis_tready.value = 1
    await ClockCycles(dut.clk, 10)

    wr_payload = [0xA5, 0x3C, 0x7E]
    ctrl_bundle = P.build_i2c_controller(div=9, sda_pin=0, scl_pin=1)
    await host.load_bundle(ctrl_bundle, start=False)
    for b in [(target_addr << 1) | 0] + wr_payload:
        await host.write(D.thr_csr(0, D.T_TXDATA), b)

    slave_rx = []
    slave_tlast = []

    async def capture_i2cs_write(n_exp: int):
        for _ in range(15000):
            await RisingEdge(dut.clk)
            if int(dut.i2cs_m_axis_tvalid.value) == 1:
                slave_rx.append(int(dut.i2cs_m_axis_tdata.value))
                slave_tlast.append(int(dut.i2cs_m_axis_tlast.value))
                if len(slave_rx) >= n_exp:
                    break

    cap_task = cocotb.start_soon(capture_i2cs_write(len(wr_payload)))
    await host.write(D.csr_addr(D.G_CTRL), 0x0001)
    await cap_task
    await wait_threads_halted(host, dut, 0x1)

    assert int(dut.i2c_od_viol_cnt.value) == 0, f"Part A1 OD violation: {int(dut.i2c_od_viol_cnt.value)}"
    assert slave_rx == wr_payload, f"Part A1 Forencich i2c_slave RX mismatch: exp {wr_payload}, got {slave_rx}"
    assert slave_tlast == [0, 0, 1], f"Part A1 Forencich i2c_slave tlast mismatch: {slave_tlast}"
    ctrl_acks = [await host.read(D.thr_csr(0, D.T_RXDATA)) for _ in range(1 + len(wr_payload))]
    assert ctrl_acks == [0, 0, 0, 0], f"Part A1 expected 4 ACKs from Forencich i2c_slave, got {ctrl_acks}"

    # -------------------------------------------------------------------------
    # PART A2: BRAAVOS Controller <-> Forencich i2c_slave (Write + Repeated-START Read + Stretch)
    # -------------------------------------------------------------------------
    reg_ptr = 0x42
    rd_from_slave = [0xDE, 0xAD, 0xBE]

    rs_bundle = build_i2c_controller_wr_rs_rd(
        div=9, sda_pin=0, scl_pin=1, n_write_bytes=2, n_read_bytes=len(rd_from_slave)
    )
    await host.load_bundle(rs_bundle, start=False)
    for b in [(target_addr << 1) | 0, reg_ptr, (target_addr << 1) | 1]:
        await host.write(D.thr_csr(0, D.T_TXDATA), b)

    rs_written = []
    rs_written_last = []
    stretch_observed = False

    async def service_i2cs_rs_read():
        nonlocal stretch_observed
        tx_idx = 0
        stretch_delay = 0
        for _ in range(25000):
            await RisingEdge(dut.clk)
            if int(dut.i2cs_m_axis_tvalid.value) == 1:
                rs_written.append(int(dut.i2cs_m_axis_tdata.value))
                rs_written_last.append(int(dut.i2cs_m_axis_tlast.value))

            if int(dut.i2cs_scl_o.value) == 0:
                stretch_observed = True

            if tx_idx < len(rd_from_slave):
                if int(dut.i2cs_s_axis_tready.value) == 1 and int(dut.i2cs_s_axis_tvalid.value) == 0:
                    # Deliberately delay byte 1 by 160 cycles to force Forencich i2c_slave SCL clock stretching
                    if tx_idx == 1 and stretch_delay < 160:
                        stretch_delay += 1
                    else:
                        dut.i2cs_s_axis_tdata.value = rd_from_slave[tx_idx]
                        dut.i2cs_s_axis_tlast.value = 1 if (tx_idx == len(rd_from_slave) - 1) else 0
                        dut.i2cs_s_axis_tvalid.value = 1
                elif int(dut.i2cs_s_axis_tready.value) == 1 and int(dut.i2cs_s_axis_tvalid.value) == 1:
                    dut.i2cs_s_axis_tvalid.value = 0
                    tx_idx += 1
            else:
                dut.i2cs_s_axis_tvalid.value = 0

            if (
                tx_idx >= len(rd_from_slave)
                and int(dut.i2cs_bus_active.value) == 0
                and int(dut.i2cs_busy.value) == 0
            ):
                break

    svc_task = cocotb.start_soon(service_i2cs_rs_read())
    await host.write(D.csr_addr(D.G_CTRL), 0x0001)
    await svc_task
    await wait_threads_halted(host, dut, 0x1)
    await ClockCycles(dut.clk, 40)

    got_read_bytes = [await host.read(D.thr_csr(0, D.T_RXDATA)) for _ in range(len(rd_from_slave))]
    assert int(dut.i2c_od_viol_cnt.value) == 0, f"Part A2 OD violation: {int(dut.i2c_od_viol_cnt.value)}"
    assert rs_written == [reg_ptr] and rs_written_last == [1], (
        f"Part A2 Forencich i2c_slave write phase mismatch: data={rs_written}, last={rs_written_last}"
    )
    assert stretch_observed, "Part A2 Forencich i2c_slave SCL clock stretching was not exercised"
    assert got_read_bytes == rd_from_slave, (
        f"Part A2 Repeated-START read mismatch: exp {[hex(x) for x in rd_from_slave]}, "
        f"got {[hex(x) for x in got_read_bytes]}"
    )

    # -------------------------------------------------------------------------
    # PART A3: BRAAVOS Controller -> Forencich i2c_slave (Mismatched Address NACK)
    # -------------------------------------------------------------------------
    await host.load_bundle(ctrl_bundle, start=False)
    await host.write(D.thr_csr(0, D.T_TXDATA), (0x51 << 1) | 0)  # Mismatch (slave is 0x50)
    await host.write(D.thr_csr(0, D.T_TXDATA), 0xFF)             # Must NOT be transmitted
    await host.write(D.csr_addr(D.G_CTRL), 0x0001)
    await wait_threads_halted(host, dut, 0x1)
    nack_val = await host.read(D.thr_csr(0, D.T_RXDATA))
    t0_lvls = await host.read(D.thr_csr(0, D.T_TXDATA))
    assert nack_val == 1, f"Part A3 expected NACK=1 from Forencich i2c_slave for addr 0x51, got {nack_val}"
    assert ((t0_lvls >> 3) & 0x7) == 1, f"Part A3 BRAAVOS did not abort after NACK (tx_lvl != 1): 0x{t0_lvls:04X}"
    assert int(dut.i2c_od_viol_cnt.value) == 0, f"Part A3 OD violation: {int(dut.i2c_od_viol_cnt.value)}"

    # -------------------------------------------------------------------------
    # PART B: Forencich i2c_master -> BRAAVOS Target (TCAM 1-Cycle ACK + NACK)
    # -------------------------------------------------------------------------
    host = await reset_interop(dut, mode=MODE_I2C)
    dut.i2c_slave_bus_en.value = 0
    dut.i2c_master_bus_en.value = 1
    dut.i2cm_prescale.value = 40  # 60 MHz / (4 * 40) = 375 kHz Fast-Mode I2C
    dut.i2cm_stop_on_idle.value = 0
    await ClockCycles(dut.clk, 10)

    tgt_bundle = P.build_i2c_target(tid=1, sda_pin=0, scl_pin=1, arm_pin=2, target_addr=target_addr)
    await host.load_bundle(tgt_bundle, start=True)
    await ClockCycles(dut.clk, 20)

    async def forencich_i2cm_write_burst(addr7: int, data_bytes):
        # Issue write_multiple command with start=1, stop=1
        while int(dut.i2cm_cmd_ready.value) == 0:
            await RisingEdge(dut.clk)
        dut.i2cm_cmd_address.value = addr7 & 0x7F
        dut.i2cm_cmd_start.value = 1
        dut.i2cm_cmd_read.value = 0
        dut.i2cm_cmd_write.value = 0
        dut.i2cm_cmd_write_multiple.value = 1
        dut.i2cm_cmd_stop.value = 1
        dut.i2cm_cmd_valid.value = 1
        await RisingEdge(dut.clk)
        dut.i2cm_cmd_valid.value = 0

        # Feed AXI-Stream data bytes
        for idx, b in enumerate(data_bytes):
            is_last = 1 if (idx == len(data_bytes) - 1) else 0
            dut.i2cm_s_axis_tdata.value = b & 0xFF
            dut.i2cm_s_axis_tlast.value = is_last
            dut.i2cm_s_axis_tvalid.value = 1
            while True:
                await RisingEdge(dut.clk)
                if int(dut.i2cm_s_axis_tready.value) == 1:
                    break
            dut.i2cm_s_axis_tvalid.value = 0

        # Wait for i2c_master to finish STOP and return idle
        await ClockCycles(dut.clk, 10)
        for _ in range(25000):
            await RisingEdge(dut.clk)
            if int(dut.i2cm_busy.value) == 0 and int(dut.i2cm_bus_active.value) == 0:
                break
        await ClockCycles(dut.clk, 80)

    # B1: Matched address 0x50 multi-byte write
    m_wr_bytes = [0x11, 0x22, 0x33]
    await forencich_i2cm_write_burst(target_addr, m_wr_bytes)

    assert int(dut.i2cm_missed_ack_cnt.value) == 0, (
        f"Part B1 Forencich i2c_master saw missed_ack={int(dut.i2cm_missed_ack_cnt.value)} on matched addr 0x50"
    )
    got_mb = [await host.read(D.csr_addr(D.MB_DATA)) for _ in range(1 + len(m_wr_bytes))]
    assert got_mb == [(target_addr << 1) | 0] + m_wr_bytes, (
        f"Part B1 BRAAVOS Target mailbox mismatch: exp {[(target_addr << 1)] + m_wr_bytes}, got {got_mb}"
    )

    # B2: Mismatched address 0x51 (zero firmware reload!) -> BRAAVOS Target must NACK
    await forencich_i2cm_write_burst(0x51, [0x99])
    assert int(dut.i2cm_missed_ack_cnt.value) >= 1, (
        "Part B2 Forencich i2c_master did not observe NACK (missed_ack) on mismatched addr 0x51"
    )
    mb_stat = await host.read(D.csr_addr(D.MB_STAT))
    assert ((mb_stat >> 7) & 1) == 0, f"Part B2 mismatched addr 0x51 leaked into mailbox: MB_STAT=0x{mb_stat:04X}"
    assert int(dut.i2c_od_viol_cnt.value) == 0, f"Part B OD violation: {int(dut.i2c_od_viol_cnt.value)}"

    dut._log.info(
        f"INTEROP I2C PASS: 0 OD violations; "
        f"BRAAVOS->i2c_slave WR={[hex(x) for x in slave_rx]}, "
        f"WR+RS+RD(stretched)={[hex(x) for x in got_read_bytes]}, NACK=1; "
        f"i2c_master->BRAAVOS Target MB={[hex(x) for x in got_mb]}, mismatch_missed_ack={int(dut.i2cm_missed_ack_cnt.value)}"
    )


# =============================================================================
# TEST 3: Nandland spi-master <-> BRAAVOS Full-Duplex Across ALL 4 SPI Modes
# =============================================================================
@cocotb.test()
async def test_03_spi_nandland_modes_0_to_3(dut):
    """Verify full-duplex multi-byte SPI interop across all 4 CPOL/CPHA modes (0..3)
    between unmodified Nandland `SPI_Master_With_Single_CS` and BRAAVOS.
    """
    master_tx = [0xA5, 0x3C, 0x96, 0x5A]
    slave_tx = [0xDE, 0xAD, 0xBE, 0xEF]

    for mode in (0, 1, 2, 3):
        cpol = (mode >> 1) & 1
        cpha = mode & 1
        host = await reset_interop(dut, mode=MODE_SPI)
        dut.spi_mode_sel.value = mode
        await ClockCycles(dut.clk, 6)

        bundle = build_spi_slave(
            mode=mode, n_bytes=len(master_tx), tid=0, miso_pin=0, mosi_pin=1, sclk_pin=2, cs_pin=3
        )
        await host.load_bundle(bundle, start=False)
        for b in slave_tx:
            await host.write(D.thr_csr(0, D.T_TXDATA), b)

        # Verify MISO (uio[0]) is Hi-Z while CS_N == 1
        assert (int(dut.uio_oe.value) & 0x1) == 0, f"SPI Mode {mode}: MISO driven while CS_N idle"

        await host.write(D.csr_addr(D.G_CTRL), 0x0001)
        await ClockCycles(dut.clk, 12)

        got_at_nandland, _ = await nandland_spi_master_burst(dut, mode, master_tx)
        await ClockCycles(dut.clk, 30)

        got_at_braavos = [await host.read(D.thr_csr(0, D.T_RXDATA)) for _ in range(len(master_tx))]

        assert int(dut.bus_contention_cnt.value) == 0, (
            f"SPI Mode {mode}: bus contention count = {int(dut.bus_contention_cnt.value)}"
        )
        assert (int(dut.uio_oe.value) & 0x1) == 0, f"SPI Mode {mode}: MISO did not return to Hi-Z after CS_N high"
        assert got_at_braavos == master_tx, (
            f"SPI Mode {mode} MOSI mismatch: exp {[hex(x) for x in master_tx]}, "
            f"got {[hex(x) for x in got_at_braavos]}"
        )
        assert got_at_nandland == slave_tx, (
            f"SPI Mode {mode} MISO mismatch: exp {[hex(x) for x in slave_tx]}, "
            f"got {[hex(x) for x in got_at_nandland]}"
        )

        dut._log.info(
            f"INTEROP SPI Mode {mode} (CPOL={cpol}, CPHA={cpha}) PASS: "
            f"Nandland->BRAAVOS={[hex(x) for x in got_at_braavos]}, "
            f"BRAAVOS->Nandland={[hex(x) for x in got_at_nandland]}, contention=0"
        )


# =============================================================================
# TEST 4: Forencich verilog-ethernet (axis_gmii_rx + lfsr) <-> BRAAVOS 10BASE-T
# =============================================================================
@cocotb.test()
async def test_04_ethernet_forencich_mac_fcs_and_fault(dut):
    """Verify BRAAVOS emits a full 76-byte IEEE 802.3 10BASE-T Ethernet frame
    (7B preamble + 1B SFD + 64B payload + 4B live HW CRC-32 FCS) that passes
    Forencich `axis_gmii_rx` + `lfsr`, and that 1-bit wire corruptions in either
    the payload or FCS are independently rejected with `error_bad_fcs == 1`.
    """
    # Construct deterministic 64-byte Ethernet II payload:
    # 6B Dst MAC (broadcast) + 6B Src MAC (BRAAVOS) + 2B EtherType (0x88B5 local experimental) + 50B body
    dst_mac = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF])
    src_mac = bytes([0x02, 0x42, 0x52, 0x41, 0x56, 0x03])
    ethertype = bytes([0x88, 0xB5])
    body = bytes([(0xA5 ^ (i * 13 + 7)) & 0xFF for i in range(50)])
    payload = dst_mac + src_mac + ethertype + body
    assert len(payload) == 64
    exp_fcs = zlib.crc32(payload) & 0xFFFFFFFF

    async def run_eth_case(corrupt_en: bool, corrupt_bit_idx: int):
        host = await reset_interop(dut, mode=MODE_ETH)
        dut.eth_corrupt_en.value = 1 if corrupt_en else 0
        dut.eth_corrupt_bit_idx.value = corrupt_bit_idx

        bundle = build_10baset_frame_tx_with_live_fcs(payload, tdp_pin=0, tdn_pin=1)
        await host.load_bundle(bundle, start=False)
        # Load preamble+SFD+payload words into Byte-Engine SRAM #3 at 0x0100
        await host.write(
            D.BE_SRAM_BASE + bundle.metadata["sram_frame_base"],
            bundle.metadata["sram_frame_words"],
        )

        rx_bytes = []
        last_seen = False
        last_tuser = 0

        async def collect_forencich_eth():
            nonlocal last_seen, last_tuser
            for _ in range(12000):
                await RisingEdge(dut.clk)
                if int(dut.eth_m_axis_tvalid.value) == 1:
                    rx_bytes.append(int(dut.eth_m_axis_tdata.value))
                    if int(dut.eth_m_axis_tlast.value) == 1:
                        last_seen = True
                        last_tuser = int(dut.eth_m_axis_tuser.value)
                        break

        eth_task = cocotb.start_soon(collect_forencich_eth())
        # Start T0 (10BASE-T TX) + T1 (CRC-32 feeder) + Byte-Engine
        await host.write(D.csr_addr(D.G_CTRL), 0x0003 | (1 << 8))
        await eth_task
        await ClockCycles(dut.clk, 40)

        c0_lo, c0_hi = await host.read(D.csr_addr(D.CRC0_BASE + 5), n=2)
        hw_fcs = (~((c0_hi << 16) | c0_lo)) & 0xFFFFFFFF
        return (
            bytes(rx_bytes),
            last_seen,
            last_tuser,
            int(dut.eth_sticky_start_pkt.value),
            int(dut.eth_sticky_bad_frame.value),
            int(dut.eth_sticky_bad_fcs.value),
            int(dut.eth_diff_viol_cnt.value),
            hw_fcs,
        )

    # Case A: Clean uncorrupted frame
    rx_a, last_a, tuser_a, start_a, bad_fr_a, bad_fcs_a, diff_v_a, hw_fcs_a = await run_eth_case(False, 0)
    assert diff_v_a == 0, f"10BASE-T differential Manchester violation count = {diff_v_a}"
    assert hw_fcs_a == exp_fcs, f"BRAAVOS HW CRC0 FCS mismatch: 0x{hw_fcs_a:08X} != 0x{exp_fcs:08X}"
    assert start_a == 1, "Forencich axis_gmii_rx did not detect Ethernet SFD (start_packet == 0)"
    assert last_a, "Forencich axis_gmii_rx did not assert m_axis_tlast"
    assert len(rx_a) == 64 and rx_a == payload, (
        f"Forencich axis_gmii_rx payload mismatch (len={len(rx_a)})"
    )
    assert tuser_a == 0 and bad_fr_a == 0 and bad_fcs_a == 0, (
        f"Forencich axis_gmii_rx flagged error on valid frame: tuser={tuser_a}, bad_frame={bad_fr_a}, bad_fcs={bad_fcs_a}"
    )

    # Case B: Single-bit wire corruption inside payload (bit 227 = byte 20, bit 3 after 64b Pre+SFD)
    rx_b, last_b, tuser_b, start_b, bad_fr_b, bad_fcs_b, diff_v_b, _ = await run_eth_case(True, 64 + 20 * 8 + 3)
    assert start_b == 1 and last_b and len(rx_b) == 64
    assert bad_fcs_b == 1 and bad_fr_b == 1 and tuser_b == 1, (
        f"Forencich axis_gmii_rx FAILED to reject 1-bit payload corruption: "
        f"bad_fcs={bad_fcs_b}, bad_frame={bad_fr_b}, tuser={tuser_b}"
    )

    # Case C: Single-bit wire corruption inside 4-byte FCS (bit 590 = inside FCS bytes)
    rx_c, last_c, tuser_c, start_c, bad_fr_c, bad_fcs_c, diff_v_c, _ = await run_eth_case(True, 64 + 64 * 8 + 14)
    assert start_c == 1 and last_c and len(rx_c) == 64 and rx_c == payload
    assert bad_fcs_c == 1 and bad_fr_c == 1 and tuser_c == 1, (
        f"Forencich axis_gmii_rx FAILED to reject 1-bit FCS corruption: "
        f"bad_fcs={bad_fcs_c}, bad_frame={bad_fr_c}, tuser={tuser_c}"
    )

    dut._log.info(
        f"INTEROP ETHERNET PASS: 76B 10BASE-T frame (7B Pre + 1B SFD + 64B Payload + 4B Live HW FCS=0x{hw_fcs_a:08X}) "
        f"validated by Forencich axis_gmii_rx + lfsr (0 diff violations, error_bad_fcs=0); "
        f"1-bit payload fault -> error_bad_fcs=1; 1-bit FCS fault -> error_bad_fcs=1"
    )


# =============================================================================
# TEST 5: Multi-Core Simultaneous Interop (UART + I2C + SPI All Concurrent)
# =============================================================================
@cocotb.test()
async def test_05_concurrent_multicore_interop(dut):
    """Run Forencich `verilog-uart` + Forencich `verilog-i2c` (`i2c_slave`) +
    Nandland `spi-master` (`SPI_Master_With_Single_CS`) ALL talking concurrently
    to BRAAVOS on 4 barrel threads across `uio[7:0]` with verified temporal overlap.
    """
    host = await reset_interop(dut, mode=MODE_CONCURRENT)

    # Configure all 3 third-party IP cores
    dut.uart_prescale.value = 5           # 1.500 Mbps exact (40 clks/bit)
    dut.i2c_slave_bus_en.value = 1
    dut.i2c_master_bus_en.value = 0
    dut.i2cs_enable.value = 1
    dut.i2cs_device_address.value = 0x50
    dut.i2cs_device_address_mask.value = 0x7F
    dut.i2cs_m_axis_tready.value = 1
    dut.spi_mode_sel.value = 0            # SPI Mode 0
    await ClockCycles(dut.clk, 8)

    # Assemble 4-thread concurrent ProtocolBundle on wheel [0, 1, 2, 3]:
    #   T0: UART TX -> uio[0]
    #   T1: UART RX <- uio[1]
    #   T2: I2C Controller <-> uio[2]=SDA, uio[3]=SCL (open-drain)
    #   T3: SPI Slave Mode 0 <-> uio[4]=MISO, uio[5]=MOSI, uio[6]=SCLK, uio[7]=CS_N
    uart_b = P.build_uart(baud=1_500_000, tx_pin=0, rx_pin=1)
    i2c_b = P.build_i2c_controller(div=9, sda_pin=2, scl_pin=3)
    spi_b = build_spi_slave(mode=0, n_bytes=4, tid=3, miso_pin=4, mosi_pin=5, sclk_pin=6, cs_pin=7)

    # Relocate I2C Controller thread from tid=0 to tid=2
    t2_i2c = i2c_b.threads[0]
    t2_i2c.tid = 2

    concurrent_bundle = P.ProtocolBundle(
        name="CONCURRENT_UART_I2C_SPI",
        description="Simultaneous 3-Core Interop: Forencich UART + Forencich I2C + Nandland SPI",
        wheel=[0, 1, 2, 3],
        threads={
            0: uart_b.threads[0],
            1: uart_b.threads[1],
            2: t2_i2c,
            3: spi_b.threads[3],
        },
        pinsel=[
            (0, 1, 0, 0),  # uio[0] = UART TX (T0 lane 0)
            (2, 1, 2, 0),  # uio[2] = I2C SDA (T2 lane 0, open-drain)
            (3, 1, 2, 1),  # uio[3] = I2C SCL (T2 lane 1, open-drain)
            (4, 1, 3, 0),  # uio[4] = SPI MISO (T3 lane 0, tri-state)
        ],
    )

    uart_brv_tx = [0x11, 0x22, 0x33, 0x44]
    uart_ip_tx = [0xA1, 0xB2, 0xC3, 0xD4]
    i2c_wr_data = [0x5A, 0xC3, 0x99]
    spi_ip_tx = [0x71, 0x82, 0x93, 0xA4]
    spi_brv_tx = [0xE1, 0xD2, 0xC3, 0xB4]

    await host.load_bundle(concurrent_bundle, start=False)

    # Pre-load TX FIFOs for T0 (UART TX), T2 (I2C Controller), T3 (SPI Slave)
    for b in uart_brv_tx:
        await host.write(D.thr_csr(0, D.T_TXDATA), b)
    for b in [(0x50 << 1) | 0] + i2c_wr_data:
        await host.write(D.thr_csr(2, D.T_TXDATA), b)
    for b in spi_brv_tx:
        await host.write(D.thr_csr(3, D.T_TXDATA), b)

    # Capture Forencich i2c_slave bytes and wire START/STOP cycle timestamps
    i2c_rx = []
    i2c_ts = []
    i2c_start_cyc = None
    i2c_end_cyc = None

    async def cap_i2c():
        nonlocal i2c_start_cyc, i2c_end_cyc
        prev_active = 0
        for _ in range(25000):
            await RisingEdge(dut.clk)
            cur_active = int(dut.i2cs_bus_active.value)
            if cur_active == 1 and prev_active == 0 and i2c_start_cyc is None:
                i2c_start_cyc = int(dut.sim_cycle_cnt.value)
            if cur_active == 0 and prev_active == 1 and i2c_start_cyc is not None:
                i2c_end_cyc = int(dut.sim_cycle_cnt.value)
            prev_active = cur_active
            if int(dut.i2cs_m_axis_tvalid.value) == 1:
                i2c_rx.append(int(dut.i2cs_m_axis_tdata.value))
                i2c_ts.append(int(dut.sim_cycle_cnt.value))
            if len(i2c_rx) >= len(i2c_wr_data) and i2c_end_cyc is not None:
                break

    uart_rx_task = cocotb.start_soon(forencich_uart_recv(dut, len(uart_brv_tx), max_cycles=25000))
    i2c_rx_task = cocotb.start_soon(cap_i2c())

    # Start ALL 4 BRAAVOS barrel threads simultaneously!
    await host.write(D.csr_addr(D.G_CTRL), 0x000F)

    # Launch Forencich UART TX and Nandland SPI Master immediately while BRAAVOS I2C & UART TX are live
    uart_tx_task = cocotb.start_soon(forencich_uart_send(dut, uart_ip_tx))
    spi_task = cocotb.start_soon(nandland_spi_master_burst(dut, 0, spi_ip_tx))

    got_uart_ip, uart_ts = await uart_rx_task
    await uart_tx_task
    got_spi_ip, spi_ts = await spi_task
    await i2c_rx_task

    # Wait for I2C controller (T2) and SPI slave (T3) to halt cleanly via Host SPI CSR G_CTRL
    await wait_threads_halted(host, dut, 0xC)
    await ClockCycles(dut.clk, 60)

    got_uart_brv = [await host.read(D.thr_csr(1, D.T_RXDATA)) for _ in range(len(uart_ip_tx))]
    got_i2c_acks = [await host.read(D.thr_csr(2, D.T_RXDATA)) for _ in range(1 + len(i2c_wr_data))]
    got_spi_brv = [await host.read(D.thr_csr(3, D.T_RXDATA)) for _ in range(len(spi_ip_tx))]

    # Safety & error assertions
    assert int(dut.i2c_od_viol_cnt.value) == 0, f"Concurrent I2C OD violation: {int(dut.i2c_od_viol_cnt.value)}"
    assert int(dut.bus_contention_cnt.value) == 0, f"Concurrent bus contention: {int(dut.bus_contention_cnt.value)}"
    assert int(dut.uart_frame_err_cnt.value) == 0, f"Concurrent UART frame error: {int(dut.uart_frame_err_cnt.value)}"
    assert int(dut.uart_overrun_err_cnt.value) == 0, f"Concurrent UART overrun error: {int(dut.uart_overrun_err_cnt.value)}"

    # Exact payload verification across all 3 independent third-party cores
    assert got_uart_ip == uart_brv_tx, f"Concurrent UART->Forencich mismatch: {got_uart_ip}"
    assert got_uart_brv == uart_ip_tx, f"Concurrent Forencich->UART mismatch: {got_uart_brv}"
    assert i2c_rx == i2c_wr_data, f"Concurrent I2C->Forencich mismatch: {i2c_rx}"
    assert got_i2c_acks == [0, 0, 0, 0], f"Concurrent I2C ACK mismatch: {got_i2c_acks}"
    assert got_spi_brv == spi_ip_tx, f"Concurrent Nandland->SPI mismatch: {got_spi_brv}"
    assert got_spi_ip == spi_brv_tx, f"Concurrent SPI->Nandland mismatch: {got_spi_ip}"

    # Verify strict 3-way simultaneous wire-level temporal overlap across UART, SPI, and I2C
    assert i2c_start_cyc is not None and i2c_end_cyc is not None, "I2C bus_active window not observed"
    overlap_start = max(i2c_start_cyc, uart_ts[0], spi_ts[0])
    overlap_end = min(i2c_end_cyc, uart_ts[-1], spi_ts[-1])
    assert overlap_start < overlap_end, (
        f"Expected strict 3-way temporal overlap: I2C={i2c_start_cyc}..{i2c_end_cyc}, "
        f"UART={uart_ts[0]}..{uart_ts[-1]}, SPI={spi_ts[0]}..{spi_ts[-1]}"
    )

    dut._log.info(
        f"INTEROP CONCURRENT 3-CORE PASS (0 OD viol, 0 contention, 0 UART err, "
        f"3-way overlap={overlap_end - overlap_start} clks): "
        f"I2C_wire={i2c_start_cyc}..{i2c_end_cyc}, UART={uart_ts[0]}..{uart_ts[-1]}, SPI={spi_ts[0]}..{spi_ts[-1]}"
    )
