"""
BRAAVOS v0.2 Hybrid — RP2350 MicroPython Host SPI Loader & Control Driver.

Dependency-free driver compatible with BOTH:
  - Raspberry Pi Pico 2 / RP2350 MicroPython (`machine.SPI`, `machine.Pin`)
  - Desktop CPython (automatic `MockSPI` / `MockPin` fallback or custom transport
    hook for unit tests and cocotb RTL bit-exact verification)

Physical Host SPI Wiring (Tiny Tapeout `tt_um_lucasew0_braavos_v02`):
  - `ui[7]` : SCK  (SPI Mode 0: CPOL=0, CPHA=0; default 5 MHz, 4–6 MHz recommended,
                    <= 7.5 MHz CMOS5L pad + 2-FF sync budget @ 60 MHz; see docs/PHYSICAL_TIMING_AND_PMODS.md)
  - `ui[6]` : CSN  (active-low chip select)
  - `ui[5]` : MOSI
  - `uo[7]` : MISO

Host SPI Wire Protocol (`src/braavos_host_spi.v`):
  - Write 16-bit words: `0x02, addr_hi, addr_lo, d0_hi, d0_lo, [d1_hi, d1_lo, ...]`
  - Read  16-bit words: `0x03, addr_hi, addr_lo, 0x00 (dummy), 0x00, 0x00, ...`
    (NOTE: Only the 1st read word triggers FIFO pop side effects; subsequent
     burst words are speculative prefetches. Always pop FIFOs 1 word at a time!)
"""

try:
    from machine import Pin, SPI
    MICROPYTHON = True
except ImportError:
    MICROPYTHON = False

    class Pin:
        """Minimal CPython fallback matching MicroPython `machine.Pin`."""

        OUT = 1
        IN = 0

        def __init__(self, pin_id, mode=OUT, value=1):
            self.pin_id = pin_id
            self.mode = mode
            self._val = int(bool(value))
            self.history = [self._val]

        def value(self, val=None):
            if val is None:
                return self._val
            self._val = int(bool(val))
            self.history.append(self._val)
            return self._val

        def on(self):
            self.value(1)

        def off(self):
            self.value(0)

    class SPI:
        """Minimal CPython fallback matching MicroPython `machine.SPI`."""

        def __init__(self, spi_id=0, baudrate=5_000_000, polarity=0, phase=0,
                     bits=8, firstbit=0, sck=None, mosi=None, miso=None, handler=None):
            self.spi_id = spi_id
            self.baudrate = baudrate
            self.polarity = polarity
            self.phase = phase
            self.bits = bits
            self.firstbit = firstbit
            self.sck = sck
            self.mosi = mosi
            self.miso = miso
            self.handler = handler
            self.transactions = []

        def write_readinto(self, write_buf, read_buf):
            tx = bytes(write_buf)
            if self.handler is not None:
                rx = bytes(self.handler(tx))
                if len(rx) != len(read_buf):
                    raise ValueError("SPI mock handler returned wrong byte length")
                for i in range(len(read_buf)):
                    read_buf[i] = rx[i]
            else:
                for i in range(len(read_buf)):
                    read_buf[i] = 0
            self.transactions.append((tx, bytes(read_buf)))


# =============================================================================
# BRAAVOS v0.2 Register & Memory Map Constants (mirrors v02/sw/v02_defs.py,
# inlined here so `rp2350_loader.py` is 100% standalone on MicroPython flash!)
# =============================================================================
CHIP_ID = 0xC402
CMD_WRITE = 0x02
CMD_READ = 0x03

BE_SRAM_BASE = 0x0000    # 0x0000..0x01FF : Byte-Engine 512x16 SRAM (#3)
CODE_SRAM_BASE = 0x4000  # 0x4000..0x43FF : Barrel Core 512x32 SRAM (#1 LO, #2 HI)
LA_SRAM_BASE = 0x6000    # 0x6000..0x61FF : RLE LA 512x16 SRAM (#4)
CSR_BASE = 0x8000        # 0x8000..0x81FF : Control & Status Registers

# Per-thread CSR offsets (CSR_BASE + 0x20 * tid + off)
T_CTRL = 0x00
T_PC_CFG = 0x01
T_DIV = 0x02
T_SHIFT = 0x03
T_LANECFG = 0x04
T_LANEIN0 = 0x05
T_LANEIN1 = 0x06
T_TXDATA = 0x07
T_RXDATA = 0x08
T_XREG = 0x09
T_YREG = 0x0A
T_STATUS = 0x0B

# Global & peripheral CSR offsets (relative to CSR_BASE)
G_CTRL = 0x080
G_ID = 0x081
PINSEL_BASE = 0x082
CRC0_BASE = 0x090
CRC1_BASE = 0x0A0
MB_DATA = 0x0B0
MB_STAT = 0x0B1
HOST_IRQ = 0x0B2
BE_STAT = 0x0B3
TDM_CFG = 0x0B4
TDM_WHEEL0 = 0x0B5
TDM_WHEEL1 = 0x0B6
TMR_LO = 0x0B8
TMR_HI = 0x0B9
TCAP_LO = 0x0BA
TCAP_HI = 0x0BB
PIN_OBS = 0x0BC
CLC_BASE = 0x0C0
CLC_STRIDE = 0x004
CLC_STAT = 0x0CF
TCAM_BASE = 0x0D0
TCAM_STRIDE = 0x004
TCAM_CTRL = 0x0E8
TCAM_STAT = 0x0E9
LA_CTRL = 0x100
LA_STAT = 0x101
LA_TRIG = 0x102
LA_CYC_LO = 0x103
LA_CYC_HI = 0x104
FUZZ_CTRL = 0x108
FUZZ_DLY_LO = 0x109
FUZZ_DLY_HI = 0x10A

# Fuzzer operation codes
FUZZ_FORCE_0 = 0
FUZZ_FORCE_1 = 1
FUZZ_INVERT = 2
FUZZ_FORCE_Z = 3

# Ext 2 Event Crossbar + Dual-Channel Autonomous DMA & Pair Compare CSRs
EXT2_XBAR_ROUTE = 0x120
EXT2_XBAR_CTRL = 0x121
EXT2_XBAR_STAT = 0x122
EXT2_DMA_CTRL = 0x123
EXT2_DMA_BASE = 0x124
EXT2_DMA_LEN = 0x125
EXT2_DMA_STAT = 0x126
EXT2_DMA_CUR_ADDR = 0x127
EXT2_DMA1_CTRL = 0x128
EXT2_DMA1_BASE = 0x129
EXT2_DMA1_LEN = 0x12A
EXT2_DMA1_STAT = 0x12B
EXT2_DMA1_CUR_ADDR = 0x12C
PAIR_CTRL = 0x150

# Ext 2 v0.4 Transactional DMA flags (DMA_CTRL[11:8] & DMA_STAT[12:11])
EXT2_DMA_TXN_HOLD = 1 << 8
EXT2_DMA_TXN_KEEP = 1 << 9
EXT2_DMA_TXN_UNDO = 1 << 10
EXT2_DMA_TXN_RESUME = 1 << 11
EXT2_DMA_STAT_TXN_UNDONE = 1 << 11
EXT2_DMA_STAT_TXN_HELD = 1 << 12


def _parse_dma_dir(direction):
    """Normalize DMA direction to 0 (SRAM->TX) or 1 (RX->SRAM)."""
    if isinstance(direction, bool):
        raise ValueError("DMA direction must be 0/'tx' or 1/'rx', not bool")
    if isinstance(direction, int):
        if direction in (0, 1):
            return direction
        raise ValueError("DMA direction must be 0 (TX) or 1 (RX), got %r" % (direction,))
    if isinstance(direction, str):
        d = direction.lower()
        if d in ("tx", "sram_to_tx", "mem_to_tx"):
            return 0
        if d in ("rx", "rx_to_sram", "rx_to_mem"):
            return 1
    raise ValueError("DMA direction must be 0/'tx' or 1/'rx', got %r" % (direction,))


def _parse_dma_sram(sram_sel):
    """Normalize DMA SRAM selector to 0 (SRAM #3 / BE) or 1 (SRAM #4 / LA)."""
    if isinstance(sram_sel, bool):
        raise ValueError("DMA sram_sel must be 0/'be' or 1/'la', not bool")
    if isinstance(sram_sel, int):
        if sram_sel in (0, 1):
            return sram_sel
        raise ValueError("DMA sram_sel must be 0 (BE) or 1 (LA), got %r" % (sram_sel,))
    if isinstance(sram_sel, str):
        s = sram_sel.lower()
        if s in ("be", "sram3"):
            return 0
        if s in ("la", "sram4"):
            return 1
    raise ValueError("DMA sram_sel must be 0/'be' or 1/'la', got %r" % (sram_sel,))


def validate_dma_bounds(base, length, wrap=False):
    """Validate Ext 2 DMA burst geometry (`length == 0` encodes `eff_len = 512`).

    Enforces `base + eff_len <= 512` whenever `wrap == 0` because non-wrapping bursts
    overshooting `0x1FF` clamp repeated words onto `0x1FF` and break v0.4 `TXN_HOLD`
    exact address rewind. Returns `eff_len`.
    """
    if isinstance(base, bool) or not isinstance(base, int) or base < 0 or base > 511:
        raise ValueError("DMA base %r out of 9-bit SRAM range [0, 511]" % (base,))
    if isinstance(length, bool) or not isinstance(length, int) or length < 0 or length > 512:
        raise ValueError("DMA length %r out of range [0, 512] (0 encodes 512)" % (length,))
    eff_len = 512 if length == 0 else length
    if (not wrap) and (base + eff_len > 512):
        raise ValueError(
            "non-wrapping (wrap=0) DMA burst base=0x%03X + eff_len=%d (= %d) > 512; "
            "overshooting 0x1FF clamps repeated words onto 0x1FF and breaks TXN_HOLD exact address rewind"
            % (base, eff_len, base + eff_len)
        )
    return eff_len


def pack_dma_ctrl(
    start=0,
    abort=0,
    direction=0,
    tid=0,
    sram_sel=0,
    wrap=0,
    xbar_trig_en=0,
    txn_hold=0,
    txn_keep=0,
    txn_undo=0,
    txn_resume=0,
):
    """Encode 16-bit Ext 2 DMA_CTRL word (matching `v02/sw/v02_defs.py`)."""
    return (
        (start & 1)
        | ((abort & 1) << 1)
        | ((direction & 1) << 2)
        | ((tid & 3) << 3)
        | ((sram_sel & 1) << 5)
        | ((wrap & 1) << 6)
        | ((xbar_trig_en & 1) << 7)
        | ((txn_hold & 1) << 8)
        | ((txn_keep & 1) << 9)
        | ((txn_undo & 1) << 10)
        | ((txn_resume & 1) << 11)
    )


def pack_wheel(slots):
    """Pack 1..8 TDM wheel thread IDs (0..3 or None for idle) into (tdm_cfg, w0, w1)."""
    n = len(slots)
    if n < 1 or n > 8:
        raise ValueError("TDM wheel length must be 1..8")
    w0 = 0
    w1 = 0
    for i, s in enumerate(slots):
        enc = 0 if s is None else (0x4 | (s & 0x3))
        if i < 4:
            w0 |= enc << (i * 4)
        else:
            w1 |= enc << ((i - 4) * 4)
    tdm_cfg = (1 << 3) | ((n - 1) & 0x7)
    return tdm_cfg, w0, w1


def pack_pinsel(en, tid, lane):
    """Encode PINSEL register word: [4] en, [3:2] tid, [1:0] lane."""
    return ((en & 1) << 4) | ((tid & 3) << 2) | (lane & 3)


def pack_tcam_act(
    pin=0,
    drv_en=0,
    out_val=0,
    oe_val=0,
    hold=0,
    clr_hold=0,
    next_state=0,
    upd_state=0,
    trap_en=0,
    trap_tid=0,
    cap_ts=0,
    en=1,
):
    """Encode 16-bit Wildcard TCAM Reflex action word."""
    return (
        (pin & 0x7)
        | ((drv_en & 1) << 3)
        | ((out_val & 1) << 4)
        | ((oe_val & 1) << 5)
        | ((hold & 1) << 6)
        | ((clr_hold & 1) << 7)
        | ((next_state & 3) << 8)
        | ((upd_state & 1) << 10)
        | ((trap_en & 1) << 11)
        | ((trap_tid & 3) << 12)
        | ((cap_ts & 1) << 14)
        | ((en & 1) << 15)
    )


def decode_rle_words(rle_words, mode_4ch=False):
    """Decode lossless RLE words read from SRAM #4 into per-cycle pin samples.

    - 8-ch / 8-bit mode (`mode_4ch=False`): `{run_len_m1[7:0], sample[7:0]}`
    - 4-ch / 12-bit mode (`mode_4ch=True`): `{run_len_m1[11:0], sample[3:0]}`
    """
    samples = []
    if mode_4ch:
        for w in rle_words:
            samp = w & 0xF
            run_len = ((w >> 4) & 0xFFF) + 1
            samples.extend([samp] * run_len)
    else:
        for w in rle_words:
            samp = w & 0xFF
            run_len = ((w >> 8) & 0xFF) + 1
            samples.extend([samp] * run_len)
    return samples


def format_sigrok_csv(samples, num_channels=8, sample_rate_hz=60_000_000, channel_names=None):
    """Format decoded Logic Analyzer samples into sigrok / PulseView CSV text."""
    if channel_names is None:
        channel_names = ["uio%d" % i for i in range(num_channels)]
    if len(channel_names) != num_channels:
        raise ValueError("channel_names length must match num_channels")
    lines = [
        "# BRAAVOS v0.2 60 MHz RLE Logic Analyzer Capture",
        "# sample_rate=%d" % int(sample_rate_hz),
        ",".join(channel_names),
    ]
    for s in samples:
        bits = [str((s >> ch) & 1) for ch in range(num_channels)]
        lines.append(",".join(bits))
    return "\n".join(lines) + "\n"


def encode_write_frame(addr, words):
    """Build exact Host SPI `0x02` write byte frame for `braavos_host_spi.v`."""
    if isinstance(words, int):
        words = (words,)
    buf = bytearray(3 + 2 * len(words))
    buf[0] = CMD_WRITE
    buf[1] = (addr >> 8) & 0xFF
    buf[2] = addr & 0xFF
    pos = 3
    for w in words:
        buf[pos] = (w >> 8) & 0xFF
        buf[pos + 1] = w & 0xFF
        pos += 2
    return buf


def encode_read_frame(addr, count=1):
    """Build exact Host SPI `0x03` read byte frame (1 dummy byte + 2*count payload bytes)."""
    if count < 1:
        raise ValueError("count must be >= 1")
    buf = bytearray(4 + 2 * count)
    buf[0] = CMD_READ
    buf[1] = (addr >> 8) & 0xFF
    buf[2] = addr & 0xFF
    buf[3] = 0x00  # required dummy byte for 2-cycle unified bus read pipeline
    return buf


def decode_read_frame(rx_buf, count=1):
    """Decode big-endian 16-bit words starting at byte index 4 of SPI read response."""
    words = []
    for i in range(count):
        hi = rx_buf[4 + 2 * i]
        lo = rx_buf[5 + 2 * i]
        words.append((hi << 8) | lo)
    return words


class BraavosV02Loader:
    """RP2350 MicroPython & CPython host controller for BRAAVOS v0.2 Hybrid."""

    def __init__(self, spi=None, csn=None, spi_id=0, baudrate=5_000_000,
                 sck_pin=2, mosi_pin=3, miso_pin=4, csn_pin=5):
        if csn is None:
            csn = Pin(csn_pin, Pin.OUT, value=1)
        if spi is None:
            spi = SPI(
                spi_id,
                baudrate=baudrate,
                polarity=0,
                phase=0,
                bits=8,
                sck=Pin(sck_pin),
                mosi=Pin(mosi_pin),
                miso=Pin(miso_pin),
            )
        self.spi = spi
        self.csn = csn
        self._last_la_mode_4ch = False
        self._dma_cfg = {}

    # -------------------------------------------------------------------------
    # Low-Level Host SPI Bus Primitives
    # -------------------------------------------------------------------------
    def xfer(self, tx_buf):
        """Assert CSN low, shift `tx_buf` full-duplex over Mode 0 SPI, release CSN."""
        rx_buf = bytearray(len(tx_buf))
        self.csn.value(0)
        try:
            self.spi.write_readinto(tx_buf, rx_buf)
        finally:
            self.csn.value(1)
        return rx_buf

    def write_words(self, addr, words):
        """Write one or more 16-bit words starting at `addr` (auto-incrementing)."""
        frame = encode_write_frame(addr, words)
        self.xfer(frame)

    def write_reg(self, addr, value):
        """Write a single 16-bit word to `addr`."""
        self.write_words(addr, (value & 0xFFFF,))

    def read_words(self, addr, count=1):
        """Read `count` consecutive 16-bit words starting at `addr`."""
        frame = encode_read_frame(addr, count)
        rx = self.xfer(frame)
        return decode_read_frame(rx, count)

    def read_reg(self, addr):
        """Read a single 16-bit word from `addr`."""
        return self.read_words(addr, 1)[0]

    # -------------------------------------------------------------------------
    # Identification & Global Control
    # -------------------------------------------------------------------------
    def read_chip_id(self):
        """Read `G_ID` (expected `0xC402` for BRAAVOS v0.2 Hybrid)."""
        return self.read_reg(CSR_BASE + G_ID)

    def verify_chip_id(self):
        """Assert connected silicon matches BRAAVOS v0.2 (`0xC402`)."""
        cid = self.read_chip_id()
        if cid != CHIP_ID:
            raise RuntimeError("Unexpected BRAAVOS CHIP_ID: 0x%04X (expected 0x%04X)" % (cid, CHIP_ID))
        return cid

    def start_threads(self, mask, start_be=False, reset_timer=False):
        """Start hardware threads in `mask` (bits [3:0]), optionally starting BE / resetting timer."""
        val = (mask & 0xF) | ((1 << 8) if start_be else 0) | ((1 << 11) if reset_timer else 0)
        self.write_reg(CSR_BASE + G_CTRL, val)

    def stop_threads(self, mask, stop_be=False):
        """Stop hardware threads in `mask` (bits [3:0])."""
        val = ((mask & 0xF) << 4) | ((1 << 9) if stop_be else 0)
        self.write_reg(CSR_BASE + G_CTRL, val)

    def read_running_mask(self):
        """Read live running thread bitmask [3:0] from `G_CTRL`."""
        return self.read_reg(CSR_BASE + G_CTRL) & 0xF

    def start_byte_engine(self):
        self.write_reg(CSR_BASE + G_CTRL, 1 << 8)

    def stop_byte_engine(self):
        self.write_reg(CSR_BASE + G_CTRL, 1 << 9)

    def reset_byte_engine(self):
        self.write_reg(CSR_BASE + G_CTRL, 1 << 10)

    def soft_reset_byte_engine(self, wait_cycles=2, wait_fn=None, verify_stopped=True):
        """Safely soft-reset the Byte-Engine without corrupting an in-flight read pipeline.

        Sequence enforced by hardware (`braavos_v02_top.v` 2-cycle `rd1/rd2` bus pipeline):
          1. Clear `be_run=0` via `G_CTRL[9]` (`stop_byte_engine()`).
          2. Wait `>= 2` system clock cycles so any in-flight `rd1/rd2` bus read drains
             (calls optional `wait_fn(wait_cycles)` and reads `BE_STAT`, which takes >=192
             system clocks over Host SPI and verifies `be_run == 0`).
          3. Pulse `G_CTRL[10]` (`be_rst_req=1`).
          4. Release `G_CTRL[10]` cleanly (`write_reg(G_CTRL, 0)`).
        """
        if isinstance(wait_cycles, bool) or not isinstance(wait_cycles, int) or wait_cycles < 2:
            raise ValueError(
                "soft_reset_byte_engine requires wait_cycles >= 2 to drain in-flight rd1/rd2 bus read pipeline"
            )
        # 1. Clear be_run=0 so BE cannot issue new bus reads
        self.stop_byte_engine()
        # 2. Drain >= 2 clock cycles (optional callback + synchronous BE_STAT SPI read)
        if wait_fn is not None:
            wait_fn(wait_cycles)
        st = self.read_be_status()
        if verify_stopped and st["running"]:
            raise RuntimeError("Byte-Engine still running after clearing be_run=0; aborting soft reset")
        # 3. Pulse G_CTRL[10] (be_rst_req=1)
        self.write_reg(CSR_BASE + G_CTRL, 1 << 10)
        # 4. Release cleanly
        self.write_reg(CSR_BASE + G_CTRL, 0)

    def read_be_status(self):
        val = self.read_reg(CSR_BASE + BE_STAT)
        return {"running": bool((val >> 9) & 1), "pc": val & 0x1FF}

    def reset_timer(self):
        """Reset 24-bit 60 MHz hardware timestamp counter to 0."""
        self.write_reg(CSR_BASE + G_CTRL, 1 << 11)

    def read_timer24(self):
        """Read 24-bit 60 MHz hardware timestamp counter."""
        lo, hi = self.read_words(CSR_BASE + TMR_LO, 2)
        return ((hi & 0xFF) << 16) | lo

    def read_tcap24(self):
        """Read captured 24-bit timestamp and 8-bit event source code."""
        lo, hi = self.read_words(CSR_BASE + TCAP_LO, 2)
        return (((hi & 0xFF) << 16) | lo, (hi >> 8) & 0xFF)

    # -------------------------------------------------------------------------
    # SRAM #1/#2 (512x32 Dual-SRAM Code Store) & SRAM #3 (Byte-Engine)
    # -------------------------------------------------------------------------
    def load_vliw_program(self, tid, words32, origin=0):
        """Load 32-bit VLIW instruction words into thread `tid`'s 128x32 SRAM bank."""
        if tid < 0 or tid > 3:
            raise ValueError("tid must be 0..3")
        if origin < 0 or origin + len(words32) > 128:
            raise ValueError("program exceeds 128-instruction thread bank")
        u16 = []
        for w in words32:
            u16.append(w & 0xFFFF)
            u16.append((w >> 16) & 0xFFFF)
        base = CODE_SRAM_BASE + (((tid << 7) | (origin & 0x7F)) << 1)
        if u16:
            self.write_words(base, u16)

    def read_vliw_program(self, tid, count, origin=0):
        """Read back `count` 32-bit VLIW words from thread `tid`'s dual-SRAM bank."""
        base = CODE_SRAM_BASE + (((tid << 7) | (origin & 0x7F)) << 1)
        u16 = self.read_words(base, 2 * count)
        out = []
        for i in range(count):
            out.append((u16[2 * i + 1] << 16) | u16[2 * i])
        return out

    def load_byte_engine(self, words16, origin=0):
        """Load 16-bit Byte-Engine code/data words into SRAM #3 (`0x0000..0x01FF`)."""
        if origin < 0 or origin + len(words16) > 512:
            raise ValueError("Byte-Engine image exceeds 512x16 SRAM #3")
        if words16:
            self.write_words(BE_SRAM_BASE + origin, words16)

    def read_byte_engine(self, count, origin=0):
        """Read back `count` 16-bit words from Byte-Engine SRAM #3."""
        return self.read_words(BE_SRAM_BASE + origin, count)

    # -------------------------------------------------------------------------
    # Thread CSRs, TDM Wheel, Crossbar, Pin-CLC, TCAM, CRC
    # -------------------------------------------------------------------------
    def _tcsr(self, tid, off):
        return CSR_BASE + (tid << 5) + off

    def configure_thread(
        self,
        tid,
        start_pc=0,
        trap_pc=0,
        div=0,
        shift=0x077,
        lanecfg=0,
        lanein0=0,
        lanein1=0,
    ):
        """Configure thread `tid` CSRs. Call BEFORE `configure_pinsel` for 0 power-on glitch!"""
        pc_cfg = ((trap_pc & 0x7F) << 8) | (start_pc & 0x7F)
        self.write_words(
            self._tcsr(tid, T_PC_CFG),
            (pc_cfg, div & 0xFFFF, shift & 0xFFFF, lanecfg & 0xFFFF, lanein0 & 0xFFFF, lanein1 & 0xFFFF),
        )

    def configure_pinsel(self, pinsel_list):
        """Program output crossbar entries: list of `(pin_idx, en, tid, lane)`."""
        for pin_idx, en, tid, lane in pinsel_list:
            self.write_reg(CSR_BASE + PINSEL_BASE + pin_idx, pack_pinsel(en, tid, lane))

    def configure_wheel(self, slots):
        """Configure programmable 8-entry TDM schedule wheel (e.g. `[0,1,2,3]` or `[0,1,2]`)."""
        tdm_cfg, w0, w1 = pack_wheel(slots)
        self.write_words(CSR_BASE + TDM_WHEEL0, (w0, w1))
        self.write_reg(CSR_BASE + TDM_CFG, tdm_cfg)

    def configure_clc(self, idx, lut, in_cfg, cfg):
        """Configure one of the 4x 4-input LUT Pin-CLCs."""
        base = CSR_BASE + CLC_BASE + idx * CLC_STRIDE
        self.write_words(base, (lut & 0xFFFF, in_cfg & 0xFFFF, cfg & 0xFFFF))

    def read_clc_status(self):
        val = self.read_reg(CSR_BASE + CLC_STAT)
        return {"out": val & 0xF, "latched": (val >> 4) & 0xF}

    def clear_clc_latched(self, mask=0xF):
        self.write_reg(CSR_BASE + CLC_STAT, (mask & 0xF) << 4)

    def configure_tcam_rule(self, rule, val, mask, act):
        """Configure one of the 6 Wildcard TCAM Reflex rules."""
        base = CSR_BASE + TCAM_BASE + rule * TCAM_STRIDE
        self.write_words(base, (val & 0xFFFF, mask & 0xFFFF, act & 0xFFFF))

    def configure_tcam_ctrl(self, en=True, state=0, set_state=False, clr_ovr=False, clr_stat=False):
        val = (
            (1 if en else 0)
            | ((state & 0x3) << 1)
            | ((1 << 3) if set_state else 0)
            | ((1 << 4) if clr_ovr else 0)
            | ((1 << 5) if clr_stat else 0)
        )
        self.write_reg(CSR_BASE + TCAM_CTRL, val)

    def read_tcam_status(self):
        val = self.read_reg(CSR_BASE + TCAM_STAT)
        return {
            "hit_mask": val & 0x3F,
            "fire_cnt": (val >> 6) & 0xFF,
            "state": (val >> 14) & 0x3,
        }

    def configure_crc(self, crc_idx, cfg, poly, init=0):
        """Configure hardware CRC unit 0 or 1 (poly/init up to 32 bits)."""
        base = CSR_BASE + (CRC0_BASE if crc_idx == 0 else CRC1_BASE)
        self.write_words(
            base,
            (
                cfg & 0xFFFF,
                poly & 0xFFFF,
                (poly >> 16) & 0xFFFF,
                init & 0xFFFF,
                (init >> 16) & 0xFFFF,
                init & 0xFFFF,
                (init >> 16) & 0xFFFF,
            ),
        )

    def read_crc(self, crc_idx):
        base = CSR_BASE + (CRC0_BASE if crc_idx == 0 else CRC1_BASE)
        lo, hi = self.read_words(base + 5, 2)
        return (hi << 16) | lo

    # -------------------------------------------------------------------------
    # Thread TX/RX FIFOs & Mailbox
    # -------------------------------------------------------------------------
    def push_tx(self, tid, words):
        """Push one or more 16-bit words into thread `tid`'s TX FIFO."""
        if isinstance(words, int):
            words = (words,)
        addr = self._tcsr(tid, T_TXDATA)
        for w in words:
            self.write_reg(addr, w & 0xFFFF)

    def pop_rx(self, tid, count=1):
        """Pop `count` words from thread `tid`'s RX FIFO (1 SPI txn per word!)."""
        addr = self._tcsr(tid, T_RXDATA)
        if count == 1:
            return self.read_reg(addr)
        return [self.read_reg(addr) for _ in range(count)]

    def read_thread_ctrl(self, tid):
        return self.read_reg(self._tcsr(tid, T_CTRL))

    def push_mailbox(self, word):
        self.write_reg(CSR_BASE + MB_DATA, word & 0xFFFF)

    def pop_mailbox(self):
        return self.read_reg(CSR_BASE + MB_DATA)

    # -------------------------------------------------------------------------
    # Ext 2 Autonomous Burst DMA & v0.4 Transactional DMA Helpers
    # -------------------------------------------------------------------------
    def _dma_regs(self, channel):
        if isinstance(channel, bool) or not isinstance(channel, int) or channel not in (0, 1):
            raise ValueError("DMA channel must be 0 or 1, got %r" % (channel,))
        if channel == 0:
            return (
                CSR_BASE + EXT2_DMA_CTRL,
                CSR_BASE + EXT2_DMA_BASE,
                CSR_BASE + EXT2_DMA_LEN,
                CSR_BASE + EXT2_DMA_STAT,
                CSR_BASE + EXT2_DMA_CUR_ADDR,
            )
        return (
            CSR_BASE + EXT2_DMA1_CTRL,
            CSR_BASE + EXT2_DMA1_BASE,
            CSR_BASE + EXT2_DMA1_LEN,
            CSR_BASE + EXT2_DMA1_STAT,
            CSR_BASE + EXT2_DMA1_CUR_ADDR,
        )

    def _resolve_dma_dir_tid(self, channel, direction=None, tid=None):
        cfg = self._dma_cfg.get(channel)
        dir_bit = None if direction is None else _parse_dma_dir(direction)
        eff_tid = None if tid is None else tid
        if dir_bit is None and cfg is not None:
            dir_bit = cfg["direction"]
        if eff_tid is None and cfg is not None:
            eff_tid = cfg["tid"]
        if dir_bit is None or eff_tid is None:
            ctrl_reg = self._dma_regs(channel)[0]
            ctrl = self.read_reg(ctrl_reg)
            if dir_bit is None:
                dir_bit = (ctrl >> 2) & 1
            if eff_tid is None:
                eff_tid = (ctrl >> 3) & 0x3
        if isinstance(eff_tid, bool) or not isinstance(eff_tid, int) or eff_tid < 0 or eff_tid > 3:
            raise ValueError("DMA tid must be 0..3, got %r" % (eff_tid,))
        return dir_bit, eff_tid

    def configure_dma(
        self,
        channel,
        tid,
        direction=0,
        base=0,
        length=64,
        sram_sel=0,
        wrap=False,
        xbar_trig_en=False,
        start=True,
        txn_hold=False,
        pair_mode=False,
    ):
        """Configure (and optionally start) Ext 2 DMA channel 0 or 1.

        Enforces static `wrap=0 && base + eff_len > 512` bounds validation (`length == 0`
        encodes `eff_len = 512`) and rejects RX DMA on `tid in (0, 1)` when `pair_mode=True`.
        Writes `DMA_BASE` and `DMA_LEN` strictly before `DMA_CTRL`.
        """
        ctrl_reg, base_reg, len_reg, _, _ = self._dma_regs(channel)
        if isinstance(tid, bool) or not isinstance(tid, int) or tid < 0 or tid > 3:
            raise ValueError("DMA tid must be 0..3, got %r" % (tid,))
        dir_bit = _parse_dma_dir(direction)
        sram_bit = _parse_dma_sram(sram_sel)
        validate_dma_bounds(base, length, wrap=bool(wrap))
        if pair_mode and dir_bit == 1 and tid in (0, 1):
            raise ValueError(
                "RX DMA on T%d is illegal when pair_mode is enabled — "
                "braavos_pair lockstep comparator owns Thread 0/1 RX FIFOs and masks core_dma_rx_flush[1:0]"
                % (tid,)
            )
        ctrl = pack_dma_ctrl(
            start=1 if start else 0,
            direction=dir_bit,
            tid=tid,
            sram_sel=sram_bit,
            wrap=1 if wrap else 0,
            xbar_trig_en=1 if xbar_trig_en else 0,
            txn_hold=1 if txn_hold else 0,
        )
        self.write_reg(base_reg, base & 0x1FF)
        self.write_reg(len_reg, length & 0x3FF)
        self.write_reg(ctrl_reg, ctrl)
        self._dma_cfg[channel] = {
            "tid": tid,
            "direction": dir_bit,
            "base": base,
            "length": length,
            "sram_sel": sram_bit,
            "wrap": bool(wrap),
        }
        return ctrl

    def start_dma(
        self,
        channel,
        tid,
        direction=0,
        base=0,
        length=64,
        sram_sel=0,
        wrap=False,
        xbar_trig_en=False,
        txn_hold=False,
        pair_mode=False,
    ):
        """Validate, configure, and immediately start (or XBAR-arm) Ext 2 DMA channel 0 or 1."""
        return self.configure_dma(
            channel=channel,
            tid=tid,
            direction=direction,
            base=base,
            length=length,
            sram_sel=sram_sel,
            wrap=wrap,
            xbar_trig_en=xbar_trig_en,
            start=True,
            txn_hold=txn_hold,
            pair_mode=pair_mode,
        )

    def abort_dma(self, channel):
        """Immediately abort an active or XBAR-armed DMA channel."""
        ctrl_reg = self._dma_regs(channel)[0]
        self.write_reg(ctrl_reg, 1 << 1)

    def read_dma_status(self, channel):
        """Read DMA status register and current SRAM pointer for channel 0 or 1."""
        _, _, _, stat_reg, cur_reg = self._dma_regs(channel)
        stat = self.read_reg(stat_reg)
        cur_addr = self.read_reg(cur_reg) & 0x1FF
        return {
            "busy": bool((stat >> 15) & 1),
            "done": bool((stat >> 14) & 1),
            "armed_xbar": bool((stat >> 13) & 1),
            "txn_held": bool((stat >> 12) & 1),
            "txn_undone": bool((stat >> 11) & 1),
            "words_done": stat & 0x3FF,
            "cur_addr": cur_addr,
        }

    def dma_txn_hold(self, channel):
        """Pulse v0.4 `TXN_HOLD` (1-cycle standalone transactional checkpoint snapshot)."""
        ctrl_reg = self._dma_regs(channel)[0]
        self.write_reg(ctrl_reg, EXT2_DMA_TXN_HOLD)

    def dma_txn_keep(self, channel):
        """Pulse v0.4 `TXN_KEEP` (1-cycle transactional commit releasing checkpoint)."""
        ctrl_reg = self._dma_regs(channel)[0]
        self.write_reg(ctrl_reg, EXT2_DMA_TXN_KEEP)

    def dma_txn_resume(self, channel):
        """Pulse v0.4 `start | TXN_RESUME` (mid-stream resume from rolled-back pointers)."""
        ctrl_reg = self._dma_regs(channel)[0]
        self.write_reg(ctrl_reg, 1 | EXT2_DMA_TXN_RESUME)

    def dma_txn_undo(
        self,
        channel,
        direction=None,
        tid=None,
        quiesce_thread=True,
        restart_thread=False,
    ):
        """Pulse v0.4 `TXN_UNDO` (1-cycle atomic rollback + stale FIFO flush).

        When `quiesce_thread=True` (default) and the channel is TX-direction (`direction == 0`),
        stops/quiesces the target VLIW thread via `G_CTRL` BEFORE pulsing `TXN_UNDO` (`flush_i`),
        preventing same-cycle FWFT `TX_PULL && flush_i` wire duplication.
        """
        ctrl_reg = self._dma_regs(channel)[0]
        was_running = False
        need_quiesce = False
        eff_tid = None
        if quiesce_thread:
            dir_bit, eff_tid = self._resolve_dma_dir_tid(channel, direction=direction, tid=tid)
            if dir_bit == 0:
                need_quiesce = True
                if restart_thread:
                    was_running = bool((self.read_running_mask() >> eff_tid) & 1)
                self.stop_threads(1 << eff_tid)
        self.write_reg(ctrl_reg, EXT2_DMA_TXN_UNDO)
        if need_quiesce and restart_thread and was_running:
            self.start_threads(1 << eff_tid)

    def dma_txn_undo_resume(
        self,
        channel,
        direction=None,
        tid=None,
        quiesce_thread=True,
        restart_thread=False,
    ):
        """Pulse v0.4 `TXN_UNDO | TXN_RESUME` (1-cycle atomic rollback + FIFO flush + resume).

        When `quiesce_thread=True` (default) and the channel is TX-direction (`direction == 0`),
        stops/quiesces the target VLIW thread via `G_CTRL` BEFORE pulsing `TXN_UNDO | TXN_RESUME`,
        preventing same-cycle FWFT `TX_PULL && flush_i` wire duplication.
        """
        ctrl_reg = self._dma_regs(channel)[0]
        was_running = False
        need_quiesce = False
        eff_tid = None
        if quiesce_thread:
            dir_bit, eff_tid = self._resolve_dma_dir_tid(channel, direction=direction, tid=tid)
            if dir_bit == 0:
                need_quiesce = True
                if restart_thread:
                    was_running = bool((self.read_running_mask() >> eff_tid) & 1)
                self.stop_threads(1 << eff_tid)
        self.write_reg(ctrl_reg, EXT2_DMA_TXN_UNDO | EXT2_DMA_TXN_RESUME)
        if need_quiesce and restart_thread and was_running:
            self.start_threads(1 << eff_tid)

    # -------------------------------------------------------------------------
    # 60 MHz RLE Logic Analyzer & Deterministic Glitch Fuzzer (SRAM #4)
    # -------------------------------------------------------------------------
    def arm_la(self, mode_4ch=False, trig_en=False, trig_clc=False, src_uo=False,
               wrap=False, trig_val=0, trig_mask=0):
        """Configure and arm the 60 MHz RLE Logic Analyzer (SRAM #4)."""
        self._last_la_mode_4ch = bool(mode_4ch)
        if trig_en and not trig_clc:
            self.write_reg(CSR_BASE + LA_TRIG, ((trig_mask & 0xFF) << 8) | (trig_val & 0xFF))
        ctrl = (
            1
            | ((1 << 2) if mode_4ch else 0)
            | ((1 << 3) if trig_en else 0)
            | ((1 << 4) if trig_clc else 0)
            | ((1 << 5) if src_uo else 0)
            | ((1 << 6) if wrap else 0)
        )
        self.write_reg(CSR_BASE + LA_CTRL, ctrl)

    def stop_la(self):
        """Stop the RLE Logic Analyzer and flush the currently open run to SRAM #4."""
        self.write_reg(CSR_BASE + LA_CTRL, 1 << 1)

    def read_la_status(self):
        stat = self.read_reg(CSR_BASE + LA_STAT)
        cyc_lo, cyc_hi = self.read_words(CSR_BASE + LA_CYC_LO, 2)
        return {
            "wptr": stat & 0x3FF,
            "armed": bool((stat >> 10) & 1),
            "running": bool((stat >> 11) & 1),
            "full": bool((stat >> 12) & 1),
            "done": bool((stat >> 13) & 1),
            "total_cycles": ((cyc_hi & 0xFF) << 16) | cyc_lo,
        }

    def dump_la_rle(self, mode_4ch=None):
        """Burst-read SRAM #4 RLE capture and decode into lossless per-cycle samples."""
        if mode_4ch is None:
            ctrl = self.read_reg(CSR_BASE + LA_CTRL)
            mode_4ch = bool((ctrl >> 2) & 1)
        st = self.read_la_status()
        wptr = st["wptr"]
        raw_words = self.read_words(LA_SRAM_BASE, wptr) if wptr > 0 else []
        samples = decode_rle_words(raw_words, mode_4ch=mode_4ch)
        return {
            "mode_4ch": mode_4ch,
            "wptr": wptr,
            "total_cycles": st["total_cycles"],
            "raw_words": raw_words,
            "samples": samples,
        }

    def dump_la_sigrok_csv(self, filepath=None, mode_4ch=None, sample_rate_hz=60_000_000,
                           channel_names=None):
        """Dump SRAM #4 RLE Logic Analyzer capture as sigrok / PulseView CSV."""
        cap = self.dump_la_rle(mode_4ch=mode_4ch)
        n_ch = 4 if cap["mode_4ch"] else 8
        csv_text = format_sigrok_csv(
            cap["samples"],
            num_channels=n_ch,
            sample_rate_hz=sample_rate_hz,
            channel_names=channel_names,
        )
        if filepath is not None:
            with open(filepath, "w") as f:
                f.write(csv_text)
        return csv_text

    def configure_fuzzer(self, pin, op, width, delay, use_tmr=False, from_la=False, arm=True):
        """Configure and optionally arm the 60 MHz Deterministic Glitch Fuzzer."""
        self.write_words(CSR_BASE + FUZZ_DLY_LO, (delay & 0xFFFF, (delay >> 16) & 0xFF))
        ctrl = (
            (1 if arm else 0)
            | ((1 << 1) if use_tmr else 0)
            | ((1 << 2) if from_la else 0)
            | ((pin & 0x7) << 3)
            | ((op & 0x3) << 6)
            | ((width & 0xFF) << 8)
        )
        self.write_reg(CSR_BASE + FUZZ_CTRL, ctrl)

    def read_fuzzer_status(self):
        hi = self.read_reg(CSR_BASE + FUZZ_DLY_HI)
        return {
            "armed": bool((hi >> 8) & 1),
            "active": bool((hi >> 9) & 1),
            "fired": bool((hi >> 10) & 1),
        }

    # -------------------------------------------------------------------------
    # High-Level Protocol Bundle Loader (Glitch-Free Ordering)
    # -------------------------------------------------------------------------
    def load_protocol(self, bundle, start=False):
        """Load a `ProtocolBundle` from `v02/examples/protocols.py` cleanly onto BRAAVOS v0.2.

        Guarantees zero power-on pin glitch by writing `T_LANECFG` (pre-loading idle
        `out`/`oe`) BEFORE enabling `G_PINSEL`!
        """
        # 1. Stop all threads & Byte-Engine cleanly before reconfiguring
        self.stop_threads(0xF, stop_be=True)
        self.configure_tcam_ctrl(en=False, clr_ovr=True, clr_stat=True)

        # 2. Configure TDM wheel
        self.configure_wheel(bundle.wheel)

        # 3. Load 32-bit VLIW programs & thread CSRs (pre-loads T_LANECFG idle state!)
        for tid, tb in sorted(bundle.threads.items()):
            self.load_vliw_program(tid, tb.words32, origin=0)
            self.configure_thread(
                tid=tid,
                start_pc=tb.start_pc,
                trap_pc=tb.trap_pc,
                div=tb.div,
                shift=tb.shift,
                lanecfg=tb.lanecfg,
                lanein0=tb.lanein0,
                lanein1=tb.lanein1,
            )

        # 4. Enable output crossbar pins AFTER T_LANECFG idle states are latched!
        self.configure_pinsel(bundle.pinsel)

        # 5. Load Byte-Engine image into SRAM #3 if present
        if bundle.be_words:
            self.reset_byte_engine()
            self.load_byte_engine(bundle.be_words, origin=0)

        # 6. Configure CRC units, Pin-CLCs, and Wildcard TCAM rules
        for crc_idx, cfg, poly, init in bundle.crcs:
            self.configure_crc(crc_idx, cfg, poly, init)
        for idx, lut, in_cfg, cfg in bundle.clcs:
            self.configure_clc(idx, lut, in_cfg, cfg)
        for rule, val, mask, act in bundle.tcam_rules:
            self.configure_tcam_rule(rule, val, mask, act)
        if bundle.tcam_ctrl is not None:
            self.write_reg(CSR_BASE + TCAM_CTRL, bundle.tcam_ctrl)

        # 6b. Configure Wave 5 / Wave 7 extension CSRs (Ext1, Ext2, Ext3, DPLL, Pair) if present
        for csr_off, csr_val in getattr(bundle, "ext_csr_writes", ()):
            self.write_reg(CSR_BASE + csr_off, csr_val & 0xFFFF)

        # 7. Optionally launch threads (+ Byte-Engine if used)
        if start:
            self.start_threads(bundle.thread_mask, start_be=bool(bundle.be_words))
