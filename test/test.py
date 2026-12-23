# SPDX-License-Identifier: Apache-2.0
"""BRAAVOS top-level tests: host port, program stores, bit-engine protocols."""

import cocotb
from cocotb.triggers import ClockCycles, RisingEdge

from braavos_host import reset, R
from braavos.bitasm import assemble

UART_TX = """
.wrap_target
        pull block
        out l0 0            ; start bit (2 ticks with the ld)
        ld x 7
bit:    out l0 tsr crc      ; data bit (2 ticks with the jmp), also into the CRC tap
        jmp x-- bit
        out l0 1            ; stop bit (2 ticks with the pull)
.wrap
"""

UART_RX = """
.wrap_target
start:  wait fall l0 resync  ; next tick is the middle of the start bit
        jmp pin l0 start     ; glitch: line is high again
        ld x 7
bit:    in l0                ; middle of each data bit
        jmp x-- bit
.wrap
"""


@cocotb.test()
async def test_id_and_stores(dut):
    """Host reads the chip ID and round-trips the SRAM and the bit-program bank."""
    h = await reset(dut)
    assert await h.read(R.glob(R.G_ID)) == R.CHIP_ID
    words = [0x1234, 0xBEEF, 0x0000, 0xFFFF, 0xA55A]
    await h.write(R.SRAM_BASE + 0x40, words)
    assert await h.read(R.SRAM_BASE + 0x40, len(words)) == words
    await h.write(R.BANK_BASE + 62, words[:4])     # crosses from engine 1's store into engine 2's
    assert await h.read(R.BANK_BASE + 62, 4) == words[:4]
    await h.write(R.BANK_BASE + 124, words[:4])
    assert await h.read(R.BANK_BASE + 124, 4) == words[:4]
    await h.write(R.glob(R.TIMER), 0x0100)
    t = await h.read(R.glob(R.TIMER))
    assert t > 0x0100


async def uart_capture(dut, pin_bit, bit_clocks, nbytes):
    """Decode UART frames from uo_out[pin_bit] with an independent sampler."""
    got = []
    clk = dut.clk
    while len(got) < nbytes:
        while (int(dut.uo_out.value) >> pin_bit) & 1:
            await RisingEdge(clk)
        await ClockCycles(clk, bit_clocks // 2)
        assert ((int(dut.uo_out.value) >> pin_bit) & 1) == 0, "start bit glitch"
        v = 0
        for i in range(8):
            await ClockCycles(clk, bit_clocks)
            v |= ((int(dut.uo_out.value) >> pin_bit) & 1) << i
        await ClockCycles(clk, bit_clocks)
        assert (int(dut.uo_out.value) >> pin_bit) & 1, "missing stop bit"
        got.append(v)
    return got


@cocotb.test()
async def test_uart_loopback(dut):
    """Engine 0 sends UART on uo[0]; engine 1 receives it through the internal loopback."""
    h = await reset(dut)
    tick = 8                      # bit = 2 ticks = 16 clocks
    tx = assemble(UART_TX, origin=0)
    rx = assemble(UART_RX, origin=0)
    await h.setup_engine(0, tx, div=tick, shift=R.shift_cfg(tx_bits=8, autopull=False, autopush=False),
                         lanecfg=R.lane_cfg({0: {"oe"}}))
    await h.setup_engine(1, rx, div=tick, shift=R.shift_cfg(rx_bits=8, autopush=True, autopull=False),
                         lanein0=R.lane_in(R.LOOP_UO(0)))
    await h.write(R.glob(R.G_PINSEL) + R.uo(0), R.pinsel(0, 0))
    await h.write(R.glob(R.G_CTRL), 0b0011)

    data = [0x55, 0xA3, 0x00, 0xFF]
    cap = cocotb.start_soon(uart_capture(dut, 0, 2 * tick, len(data)))
    for b in data:
        await h.write(R.eng(0, R.E_TXFIFO), b)
    got_wire = await cap
    assert got_wire == data, f"wire {got_wire}"

    got = []
    for _ in data:
        got.append(await h.read(R.eng(1, R.E_RXFIFO)))
    assert got == data, f"rx fifo {got}"
    status = await h.read(R.eng(1, R.E_STATUS))
    assert status & 0x7 == 0, f"flags {status:#x}"


def crc_model(data_bits, width, poly, init, reflect):
    mask = (1 << width) - 1
    c = init & mask
    for b in data_bits:
        if reflect:
            fb = (c & 1) ^ b
            c = (c >> 1) ^ (poly if fb else 0)
        else:
            fb = ((c >> (width - 1)) & 1) ^ b
            c = ((c << 1) & mask) ^ (poly if fb else 0)
    return c & mask


def lsb_bits(data):
    return [(byte >> i) & 1 for byte in data for i in range(8)]


@cocotb.test()
async def test_crc_feed(dut):
    """CRC unit fed bytes by the host: CRC-32 of "123456789" and a non-reflected CRC-15/CAN."""
    h = await reset(dut)
    msg = b"123456789"
    # CRC-32 (reflected), cfg: width-1=31, reflect, feed LSB first
    await h.write(R.glob(R.CRC0), [31 | (1 << 5) | (1 << 10), 0x8320, 0xEDB8, 0, 0, 0xFFFF, 0xFFFF])
    for b in msg:
        await h.write(R.glob(R.CRC0 + 7), b)
    lo, hi = await h.read(R.glob(R.CRC0 + 5), 2)
    assert ((hi << 16) | lo) ^ 0xFFFFFFFF == 0xCBF43926
    # CRC-15/CAN, MSB first, poly 0x4599
    await h.write(R.glob(R.CRC1), [14, 0x4599, 0, 0, 0, 0, 0])
    for b in msg:
        await h.write(R.glob(R.CRC1 + 7), b)
    val = await h.read(R.glob(R.CRC1 + 5))
    msb_bits = [(byte >> (7 - i)) & 1 for byte in msg for i in range(8)]
    assert val == crc_model(msb_bits, 15, 0x4599, 0, False) == 0x059E


@cocotb.test()
async def test_crc_tap(dut):
    """CRC unit attached to engine 0's TX tap accumulates the UART data bits for free."""
    h = await reset(dut)
    tick = 4
    tx = assemble(UART_TX, origin=0)
    await h.setup_engine(0, tx, div=tick, shift=R.shift_cfg(tx_bits=8, autopull=False, autopush=False),
                         lanecfg=R.lane_cfg({0: {"oe"}}))
    await h.write(R.glob(R.G_PINSEL) + R.uo(0), R.pinsel(0, 0))
    # CRC-16/KERMIT style: reflected 0x8408, init 0, tap enabled on engine 0 TX
    await h.write(R.glob(R.CRC0), [15 | (1 << 5) | (1 << 6), 0x8408, 0, 0, 0, 0, 0])
    await h.write(R.glob(R.G_CTRL), 0b0001)
    data = [0x31, 0x32, 0x33, 0xC4]
    for b in data:
        await h.write(R.eng(0, R.E_TXFIFO), b)
    await ClockCycles(dut.clk, 2 * tick * 11 * len(data) + 200)
    val = await h.read(R.glob(R.CRC0 + 5))
    assert val == crc_model(lsb_bits(data), 16, 0x8408, 0, True), f"{val:#06x}"


I2C_TARGET = """
idle:   wait high l0            ; SCL high
        wait fall l1            ; SDA falls while SCL is high: START
        clr reflex rx
        ld x 7
abit:   wait rise l0            ; sample on SCL rising
        in l1
        wait fall l0
        jmp x-- abit
        out l1 reflex           ; ACK only if the reflex table matched our address
        wait rise l0
        wait fall l0
        out l1 1                ; release SDA
        jmp !reflex idle        ; not for us
        ld x 7
dbit:   wait rise l0
        in l1
        wait fall l0
        jmp x-- dbit
        out l1 0                ; ACK the data byte
        wait rise l0
        wait fall l0
        out l1 1
        jmp idle
"""


class I2CController:
    """Bit-banged I2C controller in the testbench: pulls uio0 (SDA) / uio1 (SCL) low."""
    SDA, SCL = 0, 1

    def __init__(self, dut, quarter=20):
        self.dut, self.q, self.low = dut, quarter, 0

    def _drive(self, line, low):
        self.low = (self.low | (1 << line)) if low else (self.low & ~(1 << line))
        self.dut.uio_ext_low.value = self.low

    async def _wait(self, n=1):
        await ClockCycles(self.dut.clk, self.q * n)

    async def start(self):
        self._drive(self.SDA, 0); self._drive(self.SCL, 0); await self._wait(2)
        self._drive(self.SDA, 1); await self._wait()
        self._drive(self.SCL, 0); await self._wait()

    async def write_byte(self, v):
        for i in range(7, -1, -1):
            self._drive(self.SCL, 1); await self._wait()
            self._drive(self.SDA, not ((v >> i) & 1)); await self._wait()
            self._drive(self.SCL, 0); await self._wait(2)
        self._drive(self.SCL, 1); await self._wait()
        self._drive(self.SDA, 0); await self._wait()        # release SDA for ACK
        self._drive(self.SCL, 0); await self._wait()
        ack = (int(self.dut.uio_in.value) >> self.SDA) & 1 == 0
        await self._wait()
        self._drive(self.SCL, 1); await self._wait(2)
        return ack

    async def stop(self):
        self._drive(self.SCL, 1); await self._wait()
        self._drive(self.SDA, 1); await self._wait()
        self._drive(self.SCL, 0); await self._wait(2)
        self._drive(self.SDA, 0); await self._wait(2)


@cocotb.test()
async def test_i2c_target_reflex_ack(dut):
    """Engine 2 is an I2C target at 0x50: the reflex table ACKs its address, NACKs others."""
    h = await reset(dut)
    prog = assemble(I2C_TARGET, origin=0)
    await h.setup_engine(2, prog, div=1,
                         shift=R.shift_cfg(rx_bits=8, rx_lsb=False, autopush=True, autopull=False),
                         lanecfg=R.lane_cfg({1: {"od"}}),
                         lanein0=R.lane_in(R.uio(1), R.uio(0)))
    m0, c0 = R.reflex(count=8, mask=0xFE, match=0x50 << 1, value=0)
    await h.write(R.eng(2, R.E_REFLEX), [m0, c0])
    await h.write(R.glob(R.G_PINSEL) + R.uio(0), R.pinsel(2, 1))
    await h.write(R.glob(R.G_CTRL), 0b0100)

    i2c = I2CController(dut)
    # Phase convention: SCL is low between bits; write_byte starts with SCL low.
    await i2c.start()
    assert await i2c.write_byte(0x50 << 1), "address 0x50 not ACKed"
    assert await i2c.write_byte(0x3C), "data byte not ACKed"
    await i2c.stop()
    await i2c.start()
    assert not await i2c.write_byte(0x51 << 1), "address 0x51 wrongly ACKed"
    await i2c.stop()

    got = [await h.read(R.eng(2, R.E_RXFIFO)) for _ in range(3)]
    assert got == [0xA0, 0x3C, 0xA2], [hex(g) for g in got]


SPI_CONTROLLER = """
        set l0=0 l3=1           ; SCK idles low (mode 0), CS high
.wrap_target
        pull block
        set l3=0                ; CS low
        ld x 7
bit:    out l1 tsr side 0 [1]   ; SCK low, shift MOSI out
        in l2 side 1            ; SCK high, sample MISO
        jmp x-- bit
        set l0=0 [1]
        set l3=1                ; CS high
.wrap
"""


async def spi_target(dut, host, sck_bit, mosi_bit, cs_bit, replies):
    """Mode-0 SPI target model on uo pins; drives MISO on ui[0] through the host's ui shadow."""
    got = []
    uo = lambda b: (int(dut.uo_out.value) >> b) & 1
    for reply in replies:
        while uo(cs_bit):
            await RisingEdge(dut.clk)
        v, out = 0, reply
        host.set_inputs((out >> 7) & 1)
        for i in range(8):
            while not uo(sck_bit):
                await RisingEdge(dut.clk)
            v = (v << 1) | uo(mosi_bit)
            while uo(sck_bit):
                await RisingEdge(dut.clk)
            if i < 7:
                host.set_inputs((out >> (6 - i)) & 1)
        got.append(v)
        while not uo(cs_bit):
            await RisingEdge(dut.clk)
    return got


@cocotb.test()
async def test_spi_controller_mode0(dut):
    """Engine 3 is a mode-0 SPI controller with side-set SCK; full-duplex bytes check out."""
    h = await reset(dut)
    prog = assemble(SPI_CONTROLLER, origin=0)
    await h.setup_engine(3, prog, div=4,
                         shift=R.shift_cfg(tx_bits=8, rx_bits=8, tx_lsb=False, rx_lsb=False,
                                           autopull=False, autopush=True),
                         lanecfg=R.lane_cfg({0: {"oe"}, 1: {"oe"}, 3: {"oe"}}),
                         lanein1=R.lane_in(R.ui(0), 0), sscfg=0)
    for pin, lane in ((1, 0), (2, 1), (3, 3)):
        await h.write(R.glob(R.G_PINSEL) + R.uo(pin), R.pinsel(3, lane))
    await h.write(R.glob(R.G_CTRL), 0b1000)

    mosi = [0x9F, 0x00, 0xA5]
    miso = [0x11, 0xC2, 0x7E]
    tgt = cocotb.start_soon(spi_target(dut, h, 1, 2, 3, miso))
    for b in mosi:
        await h.write(R.eng(3, R.E_TXFIFO), b)
    assert await tgt == mosi
    got = [await h.read(R.eng(3, R.E_RXFIFO)) for _ in miso]
    assert got == miso, [hex(g) for g in got]


BYTE_ECHO = """
E0_TXFIFO = 0x0C
E1_RXFIFO = 0x2D
MBOX      = 0xB0
loop:   waitev 0x02             ; engine 1 has received a byte
        in   r1, E1_RXFIFO
        addi r1, r1, 1
        out  r1, E0_TXFIFO      ; send it back out on the wire
        out  r1, MBOX           ; and tell the host
        b    loop
"""


async def uart_send(dut, host, bit_clocks, data):
    for b in data:
        bits = [0] + [(b >> i) & 1 for i in range(8)] + [1, 1]
        for v in bits:
            host.set_inputs(v)
            await ClockCycles(dut.clk, bit_clocks)


@cocotb.test()
async def test_dual_plane_echo(dut):
    """UART bytes in on ui[0] -> engine 1 -> byte-engine adds 1 -> engine 0 out on uo[0] + mailbox."""
    from braavos.byteasm import assemble as basm
    h = await reset(dut)
    h.set_inputs(1)
    tick = 8
    tx = assemble(UART_TX, origin=0)
    rx = assemble(UART_RX, origin=0)
    await h.setup_engine(0, tx, div=tick, shift=R.shift_cfg(tx_bits=8, autopull=False, autopush=False),
                         lanecfg=R.lane_cfg({0: {"oe"}}))
    await h.setup_engine(1, rx, div=tick, shift=R.shift_cfg(rx_bits=8, autopush=True, autopull=False),
                         lanein0=R.lane_in(R.ui(0)))
    await h.write(R.glob(R.G_PINSEL) + R.uo(0), R.pinsel(0, 0))
    words, _ = basm(BYTE_ECHO)
    await h.write(R.SRAM_BASE, words)
    await h.write(R.glob(R.G_CTRL), 0x100 | 0b0011)

    data = [0x10, 0x7F, 0xFE]
    cap = cocotb.start_soon(uart_capture(dut, 0, 2 * tick, len(data)))
    await uart_send(dut, h, 2 * tick, data)
    assert await cap == [(d + 1) & 0xFF for d in data]
    got = [await h.read(R.glob(R.MBOX)) for _ in data]
    assert got == [(d + 1) & 0xFFFF for d in data], [hex(g) for g in got]


UART_RX_CRC = UART_RX.replace("bit:    in l0", "bit:    in l0 crc")

CRC_ON_WAKE = """
CRC0_VAL  = 0x95
E1_RXFIFO = 0x2D
MBOX      = 0xB0
loop:   waitev 0x02             ; wakes on the clock after engine 1's last data bit
        in   r2, CRC0_VAL       ; read the CRC at once, before anything else
        in   r1, E1_RXFIFO
        out  r2, MBOX
        b    loop
"""


@cocotb.test()
async def test_crc_read_after_last_bit(dut):
    """The byte-engine reads the RX CRC as soon as a byte arrives; it already includes the last bit."""
    from braavos.byteasm import assemble as basm
    h = await reset(dut)
    h.set_inputs(1)
    tick = 8
    await h.setup_engine(1, assemble(UART_RX_CRC, origin=0), div=tick,
                         shift=R.shift_cfg(rx_bits=8, autopush=True, autopull=False),
                         lanein0=R.lane_in(R.ui(0)))
    # CRC-16/KERMIT style on engine 1's RX tap: reflect, tap on, engine 1, RX
    await h.write(R.glob(R.CRC0), [15 | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 9), 0x8408, 0, 0, 0, 0, 0])
    words, _ = basm(CRC_ON_WAKE)
    await h.write(R.SRAM_BASE, words)
    await h.write(R.glob(R.G_CTRL), 0x100 | 0b0010)

    # The top bits differ, so a CRC that misses the last bit gives a different value
    data = [0x80, 0x7F, 0xC4]
    await uart_send(dut, h, 2 * tick, data)
    got = [await h.read(R.glob(R.MBOX)) for _ in data]
    want = [crc_model(lsb_bits(data[:n + 1]), 16, 0x8408, 0, True) for n in range(len(data))]
    early = [crc_model(lsb_bits(data[:n + 1])[:-1], 16, 0x8408, 0, True) for n in range(len(data))]
    assert all(a != b for a, b in zip(want, early))
    assert got == want, [hex(g) for g in got]
