"""
BRAAVOS v0.2/v0.4.1 Hybrid — RP2350 MicroPython Host SPI Loader & Control Driver.

Dependency-free driver compatible with BOTH:
  - Raspberry Pi Pico 2 / RP2350 MicroPython (`machine.SoftSPI`, `machine.SPI`, `machine.Pin`)
  - Desktop CPython (automatic `SoftSPI` / `SPI` / `Pin` fallback or custom transport
    hook for unit tests and cocotb RTL bit-exact verification)

Physical Host SPI Wiring (Tiny Tapeout Demo Board v3 `tt-demo-pcb` / `tt_um_lucasew0_braavos_v02`):
  - `ui[7]` : SCK  = RP2350 GPIO 24 (SPI Mode 0: CPOL=0, CPHA=0; GPIO 24 cannot be RP2350 HW SPI SCK,
                    so defaults use `SoftSPI` — lower effective SCLK than nominal baudrate; a PIO SPI
                    program can be passed via `spi=` for full 5 MHz; <= 7.5 MHz CMOS5L pad + 2-FF sync
                    budget @ 60 MHz; see docs/PHYSICAL_TIMING_AND_PMODS.md)
  - `ui[6]` : CSN  = RP2350 GPIO 23 (active-low chip select)
  - `ui[5]` : MOSI = RP2350 GPIO 22
  - `uo[7]` : MISO = RP2350 GPIO 40
  - `rst_n` :        RP2350 GPIO 14 (controlled via `ttboard.demoboard.DemoBoard.reset_project()`)
  - WARNING: GPIO 0/1/2 are the TT shuttle project selector — NEVER drive them for SPI/reset!

Host SPI Wire Protocol (`src/braavos_host_spi.v`):
  - Write 16-bit words: `0x02, addr_hi, addr_lo, d0_hi, d0_lo, [d1_hi, d1_lo, ...]`
  - Read  16-bit words: `0x03, addr_hi, addr_lo, 0x00 (dummy), 0x00, 0x00, ...`
    (NOTE: Only the 1st read word triggers FIFO pop side effects; subsequent
     burst words are speculative prefetches. Always pop FIFOs 1 word at a time!)
"""

# Real Tiny Tapeout Demo Board v3 (tt-demo-pcb / RP2350) Host SPI & Reset GPIO Map
TT_DBV3_SCK_PIN = 24    # ui[7] -> Host SPI SCK (requires SoftSPI or PIO SPI)
TT_DBV3_MOSI_PIN = 22   # ui[5] -> Host SPI MOSI
TT_DBV3_MISO_PIN = 40   # uo[7] -> Host SPI MISO
TT_DBV3_CS_PIN = 23     # ui[6] -> Host SPI CS_n (active-low)
TT_DBV3_RST_PIN = 14    # rst_n (driven via ttboard DemoBoard.reset_project())
TT_DBV3_PROJECT_SEL_PINS = (0, 1, 2)  # Shuttle project selector pins — NEVER drive for SPI/reset!

try:
    from machine import Pin, SPI, SoftSPI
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

        MSB = 0
        LSB = 1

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
                    raise RuntimeError(
                        "SPI response length mismatch: got %d bytes, expected %d bytes"
                        % (len(rx), len(read_buf))
                    )
                for i in range(len(read_buf)):
                    read_buf[i] = rx[i]
            else:
                for i in range(len(read_buf)):
                    read_buf[i] = 0
            self.transactions.append((tx, bytes(read_buf)))

    class SoftSPI(SPI):
        """Minimal CPython fallback matching MicroPython `machine.SoftSPI`."""

        MSB = 0
        LSB = 1

        def __init__(self, baudrate=5_000_000, polarity=0, phase=0, bits=8,
                     firstbit=0, sck=None, mosi=None, miso=None, handler=None):
            super().__init__(
                spi_id=-1,
                baudrate=baudrate,
                polarity=polarity,
                phase=phase,
                bits=bits,
                firstbit=firstbit,
                sck=sck,
                mosi=mosi,
                miso=miso,
                handler=handler,
            )


try:
    import warnings as _warnings
except ImportError:
    _warnings = None


def _emit_warning(msg):
    if _warnings is not None:
        _warnings.warn(msg, RuntimeWarning, stacklevel=3)


# =============================================================================
# BRAAVOS v0.2/v0.4.1 Register & Memory Map Constants (mirrors v02/sw/v02_defs.py,
# inlined here so `rp2350_loader.py` is 100% standalone on MicroPython flash!)
# =============================================================================
CHIP_ID = 0xC402
CMD_WRITE = 0x02
CMD_READ = 0x03

NUM_THREADS = 4
THREAD_CODE = 128
BE_SRAM_DEPTH = 512
LA_DEPTH = 512
NUM_OUT_PINS = 14
NUM_CLCS = 4
NUM_TCAM_RULES = 6
MAX_THREAD_DIV = 511

BE_SRAM_BASE = 0x0000    # 0x0000..0x01FF : Byte-Engine 512x16 SRAM (#3)
CODE_SRAM_BASE = 0x4000  # 0x4000..0x43FF : Barrel Core 512x32 SRAM (#1 LO, #2 HI)
LA_SRAM_BASE = 0x6000    # 0x6000..0x61FF : RLE LA 512x16 SRAM (#4)
CSR_BASE = 0x8000        # 0x8000..0x81FF : Control & Status Registers

# Exact inclusive memory windows (used to prevent auto-increment wrap/cross-window writes)
MEMORY_WINDOWS = (
    ("BE_SRAM", 0x0000, 0x01FF),
    ("CODE_SRAM", 0x4000, 0x43FF),
    ("LA_SRAM", 0x6000, 0x61FF),
    ("CSR", 0x8000, 0x81FF),
)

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

# v0.4.1 New Silicon CSRs (relative to CSR_BASE = 0x8000)
CSR_FIFO_DROP_STAT = 0x0F8  # 0x80F8 RO/W1C: [3:0] tx_drop, [7:4] rx_drop, [8] h2b, [9] b2h, [11:10] dma_cfg_err
CSR_PIN_OD_MASK = 0x0F9     # 0x80F9 RW: 8-bit hardware open-drain clamp mask [7:0] on uio[7:0]
CSR_HW_REV = 0x0FA          # 0x80FA RO: 0x0401 on v0.4.1 silicon (0x0000 on older v0.3/v0.4.0)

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

# Ext 1 / Ext 2 / Ext 3 / DPLL / Pair Compare CSRs
EXT1_BYPASS = 0x110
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
EXT3_CTRL = 0x130
DPLL0_CTRL = 0x140
DPLL1_CTRL = 0x148
PAIR_CTRL = 0x150

# Ext 2 v0.4 Transactional DMA flags (DMA_CTRL[11:8] & DMA_STAT[12:11])
EXT2_DMA_TXN_HOLD = 1 << 8
EXT2_DMA_TXN_KEEP = 1 << 9
EXT2_DMA_TXN_UNDO = 1 << 10
EXT2_DMA_TXN_RESUME = 1 << 11
EXT2_DMA_STAT_TXN_UNDONE = 1 << 11
EXT2_DMA_STAT_TXN_HELD = 1 << 12

_DMA0_CSR_ADDRS = (
    CSR_BASE + EXT2_DMA_CTRL,
    CSR_BASE + EXT2_DMA_BASE,
    CSR_BASE + EXT2_DMA_LEN,
)
_DMA1_CSR_ADDRS = (
    CSR_BASE + EXT2_DMA1_CTRL,
    CSR_BASE + EXT2_DMA1_BASE,
    CSR_BASE + EXT2_DMA1_LEN,
)


# =============================================================================
# Strict Validation Helpers (Reject bool, float, and Out-of-Range Values)
# =============================================================================
def _require_int(value, name, min_val=None, max_val=None):
    """Validate that `value` is a strict int (not bool or float) within `[min_val, max_val]`."""
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError("%s must be an int (not bool/float), got %r (%s)" % (name, value, type(value).__name__))
    if min_val is not None and value < min_val:
        raise ValueError("%s=%d out of range [%d, %s]" % (name, value, min_val, max_val))
    if max_val is not None and value > max_val:
        raise ValueError("%s=%d out of range [%s, %d]" % (name, value, min_val, max_val))
    return value


def _require_flag(value, name):
    """Validate a binary control flag (0, 1, False, or True; rejects floats/other ints)."""
    if isinstance(value, bool):
        return 1 if value else 0
    if isinstance(value, int) and value in (0, 1):
        return value
    raise ValueError("%s must be 0, 1, or bool, got %r (%s)" % (name, value, type(value).__name__))


def _validate_bank_range(origin, count, depth, bank_name):
    """Shared strict bank/range validator for both reads and writes."""
    _require_int(origin, "%s origin" % bank_name, 0, depth - 1 if depth > 0 else 0)
    _require_int(count, "%s count" % bank_name, 0, depth)
    if origin + count > depth:
        raise ValueError(
            "%s access origin=%d + count=%d (= %d) exceeds depth %d"
            % (bank_name, origin, count, origin + count, depth)
        )


def _validate_spi_window(addr, count):
    """Ensure `[addr, addr + count - 1]` stays strictly inside one legal hardware memory window."""
    _require_int(addr, "SPI address", 0, 0xFFFF)
    _require_int(count, "SPI word count", 1, 0x10000)
    end_addr = addr + count - 1
    for _, lo, hi in MEMORY_WINDOWS:
        if lo <= addr <= hi:
            if end_addr > hi:
                raise ValueError(
                    "SPI burst [0x%04X..0x%04X] crosses memory window boundary 0x%04X"
                    % (addr, end_addr, hi)
                )
            return
    raise ValueError(
        "SPI address 0x%04X is outside legal hardware windows "
        "(BE=0x0000..0x01FF, CODE=0x4000..0x43FF, LA=0x6000..0x61FF, CSR=0x8000..0x81FF); "
        "use raw_read_reg()/raw_write_reg() for intentional raw probes"
        % (addr,)
    )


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
    _require_int(base, "DMA base", 0, 511)
    _require_int(length, "DMA length", 0, 512)
    wrap_flag = _require_flag(wrap, "DMA wrap")
    eff_len = 512 if length == 0 else length
    if (not wrap_flag) and (base + eff_len > 512):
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
    start_b = _require_flag(start, "start")
    abort_b = _require_flag(abort, "abort")
    dir_b = _require_flag(direction, "direction")
    tid_v = _require_int(tid, "tid", 0, 3)
    sram_b = _require_flag(sram_sel, "sram_sel")
    wrap_b = _require_flag(wrap, "wrap")
    xbar_b = _require_flag(xbar_trig_en, "xbar_trig_en")
    hold_b = _require_flag(txn_hold, "txn_hold")
    keep_b = _require_flag(txn_keep, "txn_keep")
    undo_b = _require_flag(txn_undo, "txn_undo")
    resume_b = _require_flag(txn_resume, "txn_resume")
    return (
        start_b
        | (abort_b << 1)
        | (dir_b << 2)
        | (tid_v << 3)
        | (sram_b << 5)
        | (wrap_b << 6)
        | (xbar_b << 7)
        | (hold_b << 8)
        | (keep_b << 9)
        | (undo_b << 10)
        | (resume_b << 11)
    )


def pack_wheel(slots):
    """Pack 1..8 TDM wheel thread IDs (0..3 or None for idle) into (tdm_cfg, w0, w1)."""
    n = len(slots)
    if n < 1 or n > 8:
        raise ValueError("TDM wheel length must be 1..8, got %d" % n)
    w0 = 0
    w1 = 0
    for i, s in enumerate(slots):
        if s is None:
            enc = 0
        else:
            tid = _require_int(s, "TDM wheel slot[%d]" % i, 0, 3)
            enc = 0x4 | tid
        if i < 4:
            w0 |= enc << (i * 4)
        else:
            w1 |= enc << ((i - 4) * 4)
    tdm_cfg = (1 << 3) | ((n - 1) & 0x7)
    return tdm_cfg, w0, w1


def pack_pinsel(en, tid, lane):
    """Encode PINSEL register word: [4] en, [3:2] tid, [1:0] lane."""
    en_b = _require_flag(en, "pinsel en")
    tid_v = _require_int(tid, "pinsel tid", 0, 3)
    lane_v = _require_int(lane, "pinsel lane", 0, 3)
    return (en_b << 4) | (tid_v << 2) | lane_v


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
    pin_v = _require_int(pin, "tcam pin", 0, 7)
    drv_b = _require_flag(drv_en, "drv_en")
    out_b = _require_flag(out_val, "out_val")
    oe_b = _require_flag(oe_val, "oe_val")
    hold_b = _require_flag(hold, "hold")
    clr_b = _require_flag(clr_hold, "clr_hold")
    ns_v = _require_int(next_state, "next_state", 0, 3)
    upd_b = _require_flag(upd_state, "upd_state")
    trap_b = _require_flag(trap_en, "trap_en")
    ttid_v = _require_int(trap_tid, "trap_tid", 0, 3)
    cap_b = _require_flag(cap_ts, "cap_ts")
    en_b = _require_flag(en, "en")
    return (
        pin_v
        | (drv_b << 3)
        | (out_b << 4)
        | (oe_b << 5)
        | (hold_b << 6)
        | (clr_b << 7)
        | (ns_v << 8)
        | (upd_b << 10)
        | (trap_b << 11)
        | (ttid_v << 12)
        | (cap_b << 14)
        | (en_b << 15)
    )


def iter_la_rle_cycles(rle_words, mode_4ch=False):
    """Streaming generator yielding one per-cycle sample at a time from RLE words.

    Memory-efficient on MicroPython RP2350 (zero full-trace list allocation):
      - 8-ch / 8-bit mode (`mode_4ch=False`): `{run_len_m1[7:0], sample[7:0]}`
      - 4-ch / 12-bit mode (`mode_4ch=True`): `{run_len_m1[11:0], sample[3:0]}`
    """
    if mode_4ch:
        for w in rle_words:
            w_int = _require_int(w, "RLE word", 0, 0xFFFF)
            samp = w_int & 0xF
            run_len = ((w_int >> 4) & 0xFFF) + 1
            for _ in range(run_len):
                yield samp
    else:
        for w in rle_words:
            w_int = _require_int(w, "RLE word", 0, 0xFFFF)
            samp = w_int & 0xFF
            run_len = ((w_int >> 8) & 0xFF) + 1
            for _ in range(run_len):
                yield samp


def decode_rle_words(rle_words, mode_4ch=False):
    """Decode lossless RLE words read from SRAM #4 into per-cycle pin samples.

    - 8-ch / 8-bit mode (`mode_4ch=False`): `{run_len_m1[7:0], sample[7:0]}`
    - 4-ch / 12-bit mode (`mode_4ch=True`): `{run_len_m1[11:0], sample[3:0]}`
    """
    return list(iter_la_rle_cycles(rle_words, mode_4ch=mode_4ch))


def format_sigrok_csv(samples, num_channels=8, sample_rate_hz=60_000_000, channel_names=None):
    """Format decoded Logic Analyzer samples into sigrok / PulseView CSV text."""
    _require_int(num_channels, "num_channels", 1, 16)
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
    _require_int(addr, "SPI write address", 0, 0xFFFF)
    if isinstance(words, bool):
        raise ValueError("SPI write words must be an int or sequence of ints, not bool")
    if isinstance(words, int):
        word_list = (words,)
    else:
        word_list = tuple(words)
    if len(word_list) == 0:
        raise ValueError("encode_write_frame requires at least 1 word")
    buf = bytearray(3 + 2 * len(word_list))
    buf[0] = CMD_WRITE
    buf[1] = (addr >> 8) & 0xFF
    buf[2] = addr & 0xFF
    pos = 3
    for i, w in enumerate(word_list):
        w_int = _require_int(w, "SPI write word[%d]" % i, 0, 0xFFFF)
        buf[pos] = (w_int >> 8) & 0xFF
        buf[pos + 1] = w_int & 0xFF
        pos += 2
    return buf


def encode_read_frame(addr, count=1):
    """Build exact Host SPI `0x03` read byte frame (1 dummy byte + 2*count payload bytes)."""
    _require_int(addr, "SPI read address", 0, 0xFFFF)
    _require_int(count, "SPI read count", 1, 0x10000)
    buf = bytearray(4 + 2 * count)
    buf[0] = CMD_READ
    buf[1] = (addr >> 8) & 0xFF
    buf[2] = addr & 0xFF
    buf[3] = 0x00  # required dummy byte for 2-cycle unified bus read pipeline
    return buf


def decode_read_frame(rx_buf, count=1):
    """Decode big-endian 16-bit words starting at byte index 4 of SPI read response."""
    _require_int(count, "SPI decode count", 1, 0x10000)
    needed = 4 + 2 * count
    if len(rx_buf) < needed:
        raise RuntimeError(
            "Short SPI read response: got %d bytes, expected at least %d bytes for %d word(s)"
            % (len(rx_buf), needed, count)
        )
    words = []
    for i in range(count):
        hi = rx_buf[4 + 2 * i]
        lo = rx_buf[5 + 2 * i]
        words.append((hi << 8) | lo)
    return words


class BraavosV02Loader:
    """RP2350 MicroPython & CPython host controller for BRAAVOS v0.2/v0.4.1 Hybrid."""

    def __init__(self, spi=None, csn=None, spi_id=0, baudrate=5_000_000,
                 sck_pin=TT_DBV3_SCK_PIN, mosi_pin=TT_DBV3_MOSI_PIN,
                 miso_pin=TT_DBV3_MISO_PIN, cs_pin=TT_DBV3_CS_PIN, csn_pin=None):
        eff_cs_pin = csn_pin if csn_pin is not None else cs_pin
        if csn is None:
            csn = Pin(eff_cs_pin, Pin.OUT, value=1)
        if spi is None:
            # Tiny Tapeout Demo Board v3 routes ui[7]=SCK to GPIO 24, which cannot be
            # RP2350 hardware SPI SCK. Use SoftSPI by default (achieves lower effective
            # SCLK than nominal baudrate; pass a PIO SPI adapter via `spi=` for full 5 MHz).
            spi = SoftSPI(
                baudrate=baudrate,
                polarity=0,
                phase=0,
                bits=8,
                firstbit=SoftSPI.MSB,
                sck=Pin(sck_pin),
                mosi=Pin(mosi_pin),
                miso=Pin(miso_pin),
            )
        self.spi = spi
        self.csn = csn
        self.sck_pin = sck_pin
        self.mosi_pin = mosi_pin
        self.miso_pin = miso_pin
        self.cs_pin = eff_cs_pin
        self.csn_pin = eff_cs_pin
        self._last_la_mode_4ch = False
        self._dma_cfg = {}
        self._staged_commit_writes = []
        self._staged_start_mask = 0
        self._staged_start_be = False

    def invalidate_cache(self):
        """Invalidate all cached driver state (DMA configs, staged commit queue)."""
        self._dma_cfg.clear()
        self._staged_commit_writes = []
        self._staged_start_mask = 0
        self._staged_start_be = False

    def new_session(self):
        """Begin a new host session (invalidates all cached hardware state)."""
        self.invalidate_cache()

    def _invalidate_dma_for_addr_range(self, addr, count):
        end = addr + count - 1
        for a in _DMA0_CSR_ADDRS:
            if addr <= a <= end:
                self._dma_cfg.pop(0, None)
                break
        for a in _DMA1_CSR_ADDRS:
            if addr <= a <= end:
                self._dma_cfg.pop(1, None)
                break

    # -------------------------------------------------------------------------
    # Low-Level Host SPI Bus Primitives (Strict Bounds + Explicit Raw Variants)
    # -------------------------------------------------------------------------
    def xfer(self, tx_buf):
        """Assert CSN low, shift `tx_buf` full-duplex over Mode 0 SPI, release CSN."""
        n = len(tx_buf)
        rx_buf = bytearray(n)
        self.csn.value(0)
        try:
            res = self.spi.write_readinto(tx_buf, rx_buf)
            if res is not None and isinstance(res, (bytes, bytearray)) and len(res) != n:
                raise RuntimeError(
                    "SPI transport returned %d bytes for %d-byte transfer" % (len(res), n)
                )
        finally:
            self.csn.value(1)
        if len(rx_buf) != n:
            raise RuntimeError(
                "Short SPI transfer response: got %d bytes, expected %d bytes" % (len(rx_buf), n)
            )
        return rx_buf

    def raw_write_words(self, addr, words):
        """Raw 16-bit word write bypassing memory-window boundary checks (still checks 0..0xFFFF)."""
        if isinstance(words, bool):
            raise ValueError("words must be int or sequence of ints, not bool")
        word_list = (words,) if isinstance(words, int) else tuple(words)
        if len(word_list) == 0:
            raise ValueError("raw_write_words requires at least 1 word")
        frame = encode_write_frame(addr, word_list)
        self._invalidate_dma_for_addr_range(addr, len(word_list))
        self.xfer(frame)

    def raw_write_reg(self, addr, value):
        """Raw single 16-bit register write bypassing memory-window boundary checks."""
        _require_int(value, "register value", 0, 0xFFFF)
        self.raw_write_words(addr, (value,))

    def raw_read_words(self, addr, count=1):
        """Raw 16-bit word read bypassing memory-window boundary checks (still checks response length)."""
        frame = encode_read_frame(addr, count)
        rx = self.xfer(frame)
        return decode_read_frame(rx, count)

    def raw_read_reg(self, addr):
        """Raw single 16-bit register read bypassing memory-window boundary checks."""
        return self.raw_read_words(addr, 1)[0]

    def write_words(self, addr, words):
        """Write one or more 16-bit words starting at `addr` strictly inside one memory window."""
        if isinstance(words, bool):
            raise ValueError("words must be int or sequence of ints, not bool")
        word_list = (words,) if isinstance(words, int) else tuple(words)
        if len(word_list) == 0:
            raise ValueError("write_words requires at least 1 word")
        _validate_spi_window(addr, len(word_list))
        frame = encode_write_frame(addr, word_list)
        self._invalidate_dma_for_addr_range(addr, len(word_list))
        self.xfer(frame)

    def write_reg(self, addr, value):
        """Write a single 16-bit word to `addr` (strict 0..0xFFFF + legal window check)."""
        _require_int(value, "register value", 0, 0xFFFF)
        self.write_words(addr, (value,))

    def read_words(self, addr, count=1):
        """Read `count` consecutive 16-bit words starting at `addr` strictly inside one memory window."""
        _validate_spi_window(addr, count)
        frame = encode_read_frame(addr, count)
        rx = self.xfer(frame)
        return decode_read_frame(rx, count)

    def read_reg(self, addr):
        """Read a single 16-bit word from `addr` (strict legal window check)."""
        return self.read_words(addr, 1)[0]

    # -------------------------------------------------------------------------
    # Identification, Silicon Revision, HW OD Mask, FIFO-Drop & Global Control
    # -------------------------------------------------------------------------
    def read_chip_id(self):
        """Read `G_ID` (expected `0xC402` for BRAAVOS v0.2/v0.4 Hybrid)."""
        return self.read_reg(CSR_BASE + G_ID)

    def verify_chip_id(self):
        """Assert connected silicon matches BRAAVOS (`0xC402`)."""
        cid = self.read_chip_id()
        if cid != CHIP_ID:
            raise RuntimeError("Unexpected BRAAVOS CHIP_ID: 0x%04X (expected 0x%04X)" % (cid, CHIP_ID))
        return cid

    def read_hw_rev(self):
        """Read `CSR_HW_REV` (`0x80FA`): `0x0401` on v0.4.1 silicon, `0x0000` on older v0.3/v0.4.0."""
        return self.read_reg(CSR_BASE + CSR_HW_REV)

    def verify_profile(self, profile):
        """Verify connected silicon satisfies a compiled image's `release_profile`.

        Checks BOTH:
          1. `G_ID` (`0x8081`) == `profile["chip_id"]` (default `0xC402`)
          2. `CSR_HW_REV` (`0x80FA`) >= `profile["min_hw_rev_code"]`
        Raises `RuntimeError` if silicon is incompatible (e.g. loading a v0.4 image onto v0.3 silicon).
        """
        prof = profile
        if not isinstance(prof, dict):
            meta = getattr(profile, "metadata", None)
            if isinstance(meta, dict) and isinstance(meta.get("release_profile"), dict):
                prof = meta["release_profile"]
            elif isinstance(getattr(profile, "release_profile", None), dict):
                prof = getattr(profile, "release_profile")
            else:
                raise ValueError("verify_profile expects a release_profile dict or CompiledProtocol")
        elif "release_profile" in prof and isinstance(prof["release_profile"], dict):
            prof = prof["release_profile"]
        elif "metadata" in prof and isinstance(prof["metadata"], dict) and isinstance(prof["metadata"].get("release_profile"), dict):
            prof = prof["metadata"]["release_profile"]

        expected_cid = prof.get("chip_id", CHIP_ID)
        _require_int(expected_cid, "profile chip_id", 0, 0xFFFF)
        if "min_hw_rev_code" in prof:
            min_rev = _require_int(prof["min_hw_rev_code"], "profile min_hw_rev_code", 0, 0xFFFF)
        else:
            hw_rev_str = str(prof.get("hw_rev", "v0.3"))
            if hw_rev_str == "v0.4.1":
                min_rev = 0x0401
            elif hw_rev_str == "v0.4":
                min_rev = 0x0400
            else:
                min_rev = 0x0000

        cid = self.read_chip_id()
        if cid != expected_cid:
            raise RuntimeError(
                "Silicon CHIP_ID mismatch: hardware=0x%04X, profile requires 0x%04X"
                % (cid, expected_cid)
            )
        hw_rev = self.read_hw_rev()
        if hw_rev < min_rev:
            raise RuntimeError(
                "Incompatible silicon revision for profile '%s': hardware CSR_HW_REV=0x%04X < "
                "required min_hw_rev_code=0x%04X (refusing to load newer image onto older silicon)"
                % (prof.get("hw_rev", "unknown"), hw_rev, min_rev)
            )
        return {"chip_id": cid, "hw_rev": hw_rev, "min_hw_rev_code": min_rev, "verified": True}

    def set_pin_od_mask(self, mask):
        """Program `CSR_PIN_OD_MASK` (`0x80F9`): 8-bit hardware open-drain clamp mask `[7:0]` on `uio[7:0]`."""
        _require_int(mask, "pin_od_mask", 0, 0xFF)
        self.write_reg(CSR_BASE + CSR_PIN_OD_MASK, mask)

    def read_pin_od_mask(self):
        """Read `CSR_PIN_OD_MASK` (`0x80F9`) 8-bit hardware open-drain clamp mask."""
        return self.read_reg(CSR_BASE + CSR_PIN_OD_MASK) & 0xFF

    def read_fifo_drop_status(self):
        """Read and decode `CSR_FIFO_DROP_STAT` (`0x80F8`) sticky drop/error flags."""
        val = self.read_reg(CSR_BASE + CSR_FIFO_DROP_STAT)
        return {
            "raw": val,
            "tx_drop": val & 0xF,
            "rx_drop": (val >> 4) & 0xF,
            "h2b_drop": bool((val >> 8) & 1),
            "b2h_drop": bool((val >> 9) & 1),
            "dma_cfg_err": (val >> 10) & 0x3,
            "any_drop": bool(val & 0x0FFF),
        }

    def clear_fifo_drop_status(self, mask=0x0FFF):
        """Write-1-to-clear sticky bits in `CSR_FIFO_DROP_STAT` (`0x80F8`)."""
        _require_int(mask, "fifo_drop_clear_mask", 0, 0x0FFF)
        self.write_reg(CSR_BASE + CSR_FIFO_DROP_STAT, mask)

    def start_threads(self, mask, start_be=False, reset_timer=False):
        """Start hardware threads in `mask` (bits [3:0]), optionally starting BE / resetting timer."""
        _require_int(mask, "thread start mask", 0, 0xF)
        sbe = _require_flag(start_be, "start_be")
        rtmr = _require_flag(reset_timer, "reset_timer")
        val = mask | (sbe << 8) | (rtmr << 11)
        self.write_reg(CSR_BASE + G_CTRL, val)

    def stop_threads(self, mask, stop_be=False):
        """Stop hardware threads in `mask` (bits [3:0])."""
        _require_int(mask, "thread stop mask", 0, 0xF)
        sbe = _require_flag(stop_be, "stop_be")
        val = (mask << 4) | (sbe << 9)
        self.write_reg(CSR_BASE + G_CTRL, val)

    def read_running_mask(self):
        """Read live running thread bitmask [3:0] from `G_CTRL`."""
        return self.read_reg(CSR_BASE + G_CTRL) & 0xF

    def start_byte_engine(self):
        self.write_reg(CSR_BASE + G_CTRL, 1 << 8)

    def stop_byte_engine(self):
        self.write_reg(CSR_BASE + G_CTRL, 1 << 9)

    def raw_reset_byte_engine(self):
        """Direct single-write `G_CTRL[10]` reset pulse (expert-only; prefer `reset_byte_engine()`)."""
        self.write_reg(CSR_BASE + G_CTRL, 1 << 10)

    def reset_byte_engine(self, wait_cycles=2, wait_fn=None, verify_stopped=True):
        """Safely reset the Byte-Engine using the 2-cycle drain path (`soft_reset_byte_engine()`)."""
        self.soft_reset_byte_engine(
            wait_cycles=wait_cycles,
            wait_fn=wait_fn,
            verify_stopped=verify_stopped,
        )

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

    def read_timer24(self, max_retries=4):
        """Tear-free 24-bit 60 MHz hardware timestamp read using high-low-high retry.

        Safe on BOTH older RTL (non-latched `TMR_HI`) and v0.4.1 RTL (latched `TMR_HI`).
        """
        _require_int(max_retries, "max_retries", 1, 64)
        for _ in range(max_retries):
            hi1 = self.read_reg(CSR_BASE + TMR_HI) & 0xFF
            lo = self.read_reg(CSR_BASE + TMR_LO) & 0xFFFF
            hi2 = self.read_reg(CSR_BASE + TMR_HI) & 0xFF
            if hi1 == hi2:
                return (hi1 << 16) | lo
        raise RuntimeError("read_timer24 failed to stabilize across %d high-low-high retries" % max_retries)

    def read_tcap24(self, max_retries=4):
        """Atomic, tear-free read of 24-bit captured timestamp and 8-bit event source code."""
        _require_int(max_retries, "max_retries", 1, 64)
        for _ in range(max_retries):
            hi1 = self.read_reg(CSR_BASE + TCAP_HI)
            lo = self.read_reg(CSR_BASE + TCAP_LO)
            hi2 = self.read_reg(CSR_BASE + TCAP_HI)
            if hi1 == hi2:
                return (((hi1 & 0xFF) << 16) | lo, (hi1 >> 8) & 0xFF)
        raise RuntimeError("read_tcap24 failed to stabilize across %d high-low-high retries" % max_retries)

    def read_tcap(self, max_retries=4):
        """Alias for atomic tear-free `read_tcap24()`."""
        return self.read_tcap24(max_retries=max_retries)

    # -------------------------------------------------------------------------
    # SRAM #1/#2 (512x32 Dual-SRAM Code Store) & SRAM #3 (Byte-Engine)
    # -------------------------------------------------------------------------
    def load_vliw_program(self, tid, words32, origin=0, force_live_reload=False):
        """Load 32-bit VLIW instruction words into thread `tid`'s 128x32 SRAM bank.

        Refuses IMEM writes while any real-time thread is running (`G_CTRL[3:0] != 0`)
        unless `force_live_reload=True` (with explicit warning explaining the 1-cycle
        dual-SRAM fetch-steal contract).
        """
        _require_int(tid, "tid", 0, NUM_THREADS - 1)
        words_tuple = tuple(words32)
        _validate_bank_range(origin, len(words_tuple), THREAD_CODE, "VLIW thread bank")
        force_b = _require_flag(force_live_reload, "force_live_reload")
        u16 = []
        for idx, w in enumerate(words_tuple):
            w_int = _require_int(w, "words32[%d]" % idx, 0, 0xFFFFFFFF)
            u16.append(w_int & 0xFFFF)
            u16.append((w_int >> 16) & 0xFFFF)
        if not u16:
            return
        running = self.read_running_mask()
        if running != 0:
            if not force_b:
                raise RuntimeError(
                    "Refusing live IMEM write to T%d while real-time thread(s) are running "
                    "(G_CTRL running mask=0x%X): host IMEM writes share the dual-SRAM port and "
                    "steal 1 fetch cycle from active threads. Stop threads first or pass force_live_reload=True."
                    % (tid, running)
                )
            _emit_warning(
                "force_live_reload=True: writing T%d IMEM while running mask=0x%X; "
                "host IMEM writes steal 1 fetch cycle per write on the shared dual-SRAM port!"
                % (tid, running)
            )
        base = CODE_SRAM_BASE + (((tid << 7) | origin) << 1)
        self.write_words(base, u16)

    def read_vliw_program(self, tid, count, origin=0):
        """Read back `count` 32-bit VLIW words from thread `tid`'s 128x32 dual-SRAM bank."""
        _require_int(tid, "tid", 0, NUM_THREADS - 1)
        _validate_bank_range(origin, count, THREAD_CODE, "VLIW thread bank")
        if count == 0:
            return []
        base = CODE_SRAM_BASE + (((tid << 7) | origin) << 1)
        u16 = self.read_words(base, 2 * count)
        out = []
        for i in range(count):
            out.append((u16[2 * i + 1] << 16) | u16[2 * i])
        return out

    def load_byte_engine(self, words16, origin=0):
        """Load 16-bit Byte-Engine code/data words into SRAM #3 (`0x0000..0x01FF`)."""
        words_tuple = tuple(words16)
        _validate_bank_range(origin, len(words_tuple), BE_SRAM_DEPTH, "Byte-Engine SRAM #3")
        for idx, w in enumerate(words_tuple):
            _require_int(w, "be words16[%d]" % idx, 0, 0xFFFF)
        if words_tuple:
            self.write_words(BE_SRAM_BASE + origin, words_tuple)

    def read_byte_engine(self, count, origin=0):
        """Read back `count` 16-bit words from Byte-Engine SRAM #3 (`0x0000..0x01FF`)."""
        _validate_bank_range(origin, count, BE_SRAM_DEPTH, "Byte-Engine SRAM #3")
        if count == 0:
            return []
        return self.read_words(BE_SRAM_BASE + origin, count)

    def read_la_sram(self, count, origin=0):
        """Read back `count` 16-bit words from LA SRAM #4 (`0x6000..0x61FF`)."""
        _validate_bank_range(origin, count, LA_DEPTH, "LA SRAM #4")
        if count == 0:
            return []
        return self.read_words(LA_SRAM_BASE + origin, count)

    # -------------------------------------------------------------------------
    # Thread CSRs, TDM Wheel, Crossbar, Pin-CLC, TCAM, CRC
    # -------------------------------------------------------------------------
    def _tcsr(self, tid, off):
        _require_int(tid, "tid", 0, NUM_THREADS - 1)
        _require_int(off, "thread CSR offset", 0, 0x1F)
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
        _require_int(tid, "tid", 0, NUM_THREADS - 1)
        _require_int(start_pc, "start_pc", 0, THREAD_CODE - 1)
        _require_int(trap_pc, "trap_pc", 0, THREAD_CODE - 1)
        _require_int(div, "div", 0, MAX_THREAD_DIV)
        _require_int(shift, "shift", 0, 0xFFFF)
        _require_int(lanecfg, "lanecfg", 0, 0xFFFF)
        _require_int(lanein0, "lanein0", 0, 0xFFFF)
        _require_int(lanein1, "lanein1", 0, 0xFFFF)
        pc_cfg = (trap_pc << 8) | start_pc
        self.write_words(
            self._tcsr(tid, T_PC_CFG),
            (pc_cfg, div, shift, lanecfg, lanein0, lanein1),
        )

    def configure_pinsel(self, pinsel_list):
        """Program output crossbar entries: list of `(pin_idx, en, tid, lane)`."""
        validated = []
        for idx, entry in enumerate(pinsel_list):
            if len(entry) != 4:
                raise ValueError("pinsel[%d] must be a 4-tuple (pin_idx, en, tid, lane)" % idx)
            pin_idx, en, tid, lane = entry
            _require_int(pin_idx, "pinsel pin_idx", 0, NUM_OUT_PINS - 1)
            word = pack_pinsel(en, tid, lane)
            validated.append((pin_idx, word))
        for pin_idx, word in validated:
            self.write_reg(CSR_BASE + PINSEL_BASE + pin_idx, word)

    def configure_wheel(self, slots):
        """Configure programmable 8-entry TDM schedule wheel (e.g. `[0,1,2,3]` or `[0,1,2]`)."""
        tdm_cfg, w0, w1 = pack_wheel(slots)
        self.write_words(CSR_BASE + TDM_WHEEL0, (w0, w1))
        self.write_reg(CSR_BASE + TDM_CFG, tdm_cfg)

    def configure_clc(self, idx, lut, in_cfg, cfg):
        """Configure one of the 4x 4-input LUT Pin-CLCs."""
        _require_int(idx, "clc idx", 0, NUM_CLCS - 1)
        _require_int(lut, "clc lut", 0, 0xFFFF)
        _require_int(in_cfg, "clc in_cfg", 0, 0xFFFF)
        _require_int(cfg, "clc cfg", 0, 0xFFFF)
        base = CSR_BASE + CLC_BASE + idx * CLC_STRIDE
        self.write_words(base, (lut, in_cfg, cfg))

    def read_clc_status(self):
        val = self.read_reg(CSR_BASE + CLC_STAT)
        return {"out": val & 0xF, "latched": (val >> 4) & 0xF}

    def clear_clc_latched(self, mask=0xF):
        _require_int(mask, "clc clear mask", 0, 0xF)
        self.write_reg(CSR_BASE + CLC_STAT, mask << 4)

    def configure_tcam_rule(self, rule, val, mask, act):
        """Configure one of the 6 Wildcard TCAM Reflex rules."""
        _require_int(rule, "tcam rule", 0, NUM_TCAM_RULES - 1)
        _require_int(val, "tcam val", 0, 0xFFFF)
        _require_int(mask, "tcam mask", 0, 0xFFFF)
        _require_int(act, "tcam act", 0, 0xFFFF)
        base = CSR_BASE + TCAM_BASE + rule * TCAM_STRIDE
        self.write_words(base, (val, mask, act))

    def configure_tcam_ctrl(self, en=True, state=0, set_state=False, clr_ovr=False, clr_stat=False):
        en_b = _require_flag(en, "tcam en")
        st_v = _require_int(state, "tcam state", 0, 3)
        ss_b = _require_flag(set_state, "set_state")
        co_b = _require_flag(clr_ovr, "clr_ovr")
        cs_b = _require_flag(clr_stat, "clr_stat")
        val = en_b | (st_v << 1) | (ss_b << 3) | (co_b << 4) | (cs_b << 5)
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
        _require_int(crc_idx, "crc_idx", 0, 1)
        _require_int(cfg, "crc cfg", 0, 0xFFFF)
        _require_int(poly, "crc poly", 0, 0xFFFFFFFF)
        _require_int(init, "crc init", 0, 0xFFFFFFFF)
        base = CSR_BASE + (CRC0_BASE if crc_idx == 0 else CRC1_BASE)
        self.write_words(
            base,
            (
                cfg,
                poly & 0xFFFF,
                (poly >> 16) & 0xFFFF,
                init & 0xFFFF,
                (init >> 16) & 0xFFFF,
                init & 0xFFFF,
                (init >> 16) & 0xFFFF,
            ),
        )

    def read_crc(self, crc_idx):
        _require_int(crc_idx, "crc_idx", 0, 1)
        base = CSR_BASE + (CRC0_BASE if crc_idx == 0 else CRC1_BASE)
        lo, hi = self.read_words(base + 5, 2)
        return (hi << 16) | lo

    # -------------------------------------------------------------------------
    # Thread TX/RX FIFOs & Mailbox (Legacy + Checked Stable-Type Helpers)
    # -------------------------------------------------------------------------
    def push_tx(self, tid, words):
        """Push one or more 16-bit words into thread `tid`'s TX FIFO."""
        _require_int(tid, "tid", 0, NUM_THREADS - 1)
        if isinstance(words, bool):
            raise ValueError("words must be int or sequence of ints, not bool")
        word_list = (words,) if isinstance(words, int) else tuple(words)
        for i, w in enumerate(word_list):
            _require_int(w, "tx word[%d]" % i, 0, 0xFFFF)
        addr = self._tcsr(tid, T_TXDATA)
        for w in word_list:
            self.write_reg(addr, w)

    def push_tx_checked(self, tid, words, check_hw_drop_stat=True):
        """Push words into thread `tid`'s TX FIFO while checking fullness & HW drop status.

        Checks `T_CTRL[3]` (`txf_full`) before each word push so words are not blindly pushed
        into a full 4x16 FWFT FIFO, and checks `CSR_FIFO_DROP_STAT` `tx_drop[tid]`.
        Returns a structured dict: `{"accepted", "requested", "dropped", "hw_tx_drop", "ok"}`.
        """
        _require_int(tid, "tid", 0, NUM_THREADS - 1)
        if isinstance(words, bool):
            raise ValueError("words must be int or sequence of ints, not bool")
        word_list = (words,) if isinstance(words, int) else tuple(words)
        for i, w in enumerate(word_list):
            _require_int(w, "tx word[%d]" % i, 0, 0xFFFF)
        addr = self._tcsr(tid, T_TXDATA)
        accepted = 0
        for w in word_list:
            tctrl = self.read_thread_ctrl(tid)
            if (tctrl >> 3) & 1:  # txf_full == 1
                break
            self.write_reg(addr, w)
            accepted += 1
        hw_tx_drop = False
        if check_hw_drop_stat:
            st = self.read_fifo_drop_status()
            hw_tx_drop = bool((st["tx_drop"] >> tid) & 1)
        requested = len(word_list)
        dropped = requested - accepted
        return {
            "accepted": accepted,
            "requested": requested,
            "dropped": dropped,
            "hw_tx_drop": hw_tx_drop,
            "ok": (dropped == 0 and not hw_tx_drop),
        }

    def pop_rx(self, tid, count=1):
        """Pop `count` words from thread `tid`'s RX FIFO (1 SPI txn per word!)."""
        _require_int(tid, "tid", 0, NUM_THREADS - 1)
        _require_int(count, "pop_rx count", 1, 0x10000)
        addr = self._tcsr(tid, T_RXDATA)
        if count == 1:
            return self.read_reg(addr)
        return [self.read_reg(addr) for _ in range(count)]

    def pop_rx_checked(self, tid, count=1):
        """Pop up to `count` available words from thread `tid`'s RX FIFO, always returning `List[int]`.

        Checks `T_CTRL[4]` (`rxf_empty`) before every pop so empty FIFOs never produce bogus zeros.
        Always returns a `list` of `int` (stable return type for `count == 0`, `1`, or `> 1`).
        """
        _require_int(tid, "tid", 0, NUM_THREADS - 1)
        _require_int(count, "pop_rx_checked count", 0, 0x10000)
        if count == 0:
            return []
        addr = self._tcsr(tid, T_RXDATA)
        out = []
        for _ in range(count):
            tctrl = self.read_thread_ctrl(tid)
            if (tctrl >> 4) & 1:  # rxf_empty == 1
                break
            out.append(self.read_reg(addr))
        return out

    def read_thread_ctrl(self, tid):
        return self.read_reg(self._tcsr(tid, T_CTRL))

    def push_mailbox(self, word):
        _require_int(word, "mailbox word", 0, 0xFFFF)
        self.write_reg(CSR_BASE + MB_DATA, word)

    def pop_mailbox(self):
        return self.read_reg(CSR_BASE + MB_DATA)

    # -------------------------------------------------------------------------
    # Ext 2 Autonomous Burst DMA & v0.4 Transactional DMA Helpers
    # -------------------------------------------------------------------------
    def _dma_regs(self, channel):
        _require_int(channel, "DMA channel", 0, 1)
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
        """Resolve `(direction, tid)` by cross-checking live hardware `DMA_CTRL` CSR."""
        dir_bit = None if direction is None else _parse_dma_dir(direction)
        eff_tid = None if tid is None else _require_int(tid, "DMA tid", 0, NUM_THREADS - 1)
        # Always cross-check live hardware DMA_CTRL whenever direction or tid was not explicitly supplied
        if dir_bit is None or eff_tid is None:
            ctrl_reg = self._dma_regs(channel)[0]
            ctrl = self.read_reg(ctrl_reg)
            hw_dir = (ctrl >> 2) & 1
            hw_tid = (ctrl >> 3) & 0x3
            if dir_bit is None:
                dir_bit = hw_dir
            if eff_tid is None:
                eff_tid = hw_tid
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

        Enforces:
          1. Static `wrap=0 && base + eff_len > 512` bounds validation (`length == 0` -> `512`).
          2. Rejects RX DMA on `tid in (0, 1)` when `pair_mode=True`.
          3. Rejects dual-channel same-`(tid, direction)` sharing across CH0 & CH1 (even when `pair_mode=False`).
          4. Writes `DMA_BASE` and `DMA_LEN` strictly before `DMA_CTRL`.
        """
        ctrl_reg, base_reg, len_reg, _, _ = self._dma_regs(channel)
        _require_int(tid, "DMA tid", 0, NUM_THREADS - 1)
        dir_bit = _parse_dma_dir(direction)
        sram_bit = _parse_dma_sram(sram_sel)
        wrap_b = _require_flag(wrap, "wrap")
        xbar_b = _require_flag(xbar_trig_en, "xbar_trig_en")
        start_b = _require_flag(start, "start")
        hold_b = _require_flag(txn_hold, "txn_hold")
        pair_b = _require_flag(pair_mode, "pair_mode")
        validate_dma_bounds(base, length, wrap=bool(wrap_b))
        if pair_b and dir_bit == 1 and tid in (0, 1):
            raise ValueError(
                "RX DMA on T%d is illegal when pair_mode is enabled — "
                "braavos_pair lockstep comparator owns Thread 0/1 RX FIFOs and masks core_dma_rx_flush[1:0]"
                % (tid,)
            )
        # Reject dual-channel same-(tid, direction) ownership conflict BEFORE touching SPI bus
        other_ch = 1 - channel
        other_cfg = self._dma_cfg.get(other_ch)
        if other_cfg is not None and other_cfg["tid"] == tid and other_cfg["direction"] == dir_bit:
            dir_str = "RX" if dir_bit == 1 else "TX"
            raise ValueError(
                "DMA CH%d conflicts with active CH%d on T%d %s FIFO — "
                "dual-channel same-(tid, direction) sharing causes cross-channel FIFO push/pop & TXN_UNDO flush clobber"
                % (channel, other_ch, tid, dir_str)
            )
        ctrl = pack_dma_ctrl(
            start=start_b,
            direction=dir_bit,
            tid=tid,
            sram_sel=sram_bit,
            wrap=wrap_b,
            xbar_trig_en=xbar_b,
            txn_hold=hold_b,
        )
        self.write_reg(base_reg, base)
        self.write_reg(len_reg, length)
        self.write_reg(ctrl_reg, ctrl)
        self._dma_cfg[channel] = {
            "tid": tid,
            "direction": dir_bit,
            "base": base,
            "length": length,
            "sram_sel": sram_bit,
            "wrap": bool(wrap_b),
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
        """Immediately abort an active or XBAR-armed DMA channel and clear its cached config."""
        ctrl_reg = self._dma_regs(channel)[0]
        self.write_reg(ctrl_reg, 1 << 1)
        self._dma_cfg.pop(channel, None)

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
        cross-checks live hardware `DMA_CTRL` and stops/quiesces the target VLIW thread via
        `G_CTRL` BEFORE pulsing `TXN_UNDO` (`flush_i`), preventing same-cycle FWFT
        `TX_PULL && flush_i` wire duplication.
        """
        ctrl_reg = self._dma_regs(channel)[0]
        quiesce_b = _require_flag(quiesce_thread, "quiesce_thread")
        restart_b = _require_flag(restart_thread, "restart_thread")
        was_running = False
        need_quiesce = False
        eff_tid = None
        if quiesce_b:
            dir_bit, eff_tid = self._resolve_dma_dir_tid(channel, direction=direction, tid=tid)
            if dir_bit == 0:
                need_quiesce = True
                if restart_b:
                    was_running = bool((self.read_running_mask() >> eff_tid) & 1)
                self.stop_threads(1 << eff_tid)
        self.write_reg(ctrl_reg, EXT2_DMA_TXN_UNDO)
        if need_quiesce and restart_b and was_running:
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
        cross-checks live hardware `DMA_CTRL` and stops/quiesces the target VLIW thread via
        `G_CTRL` BEFORE pulsing `TXN_UNDO | TXN_RESUME`, preventing same-cycle FWFT
        `TX_PULL && flush_i` wire duplication.
        """
        ctrl_reg = self._dma_regs(channel)[0]
        quiesce_b = _require_flag(quiesce_thread, "quiesce_thread")
        restart_b = _require_flag(restart_thread, "restart_thread")
        was_running = False
        need_quiesce = False
        eff_tid = None
        if quiesce_b:
            dir_bit, eff_tid = self._resolve_dma_dir_tid(channel, direction=direction, tid=tid)
            if dir_bit == 0:
                need_quiesce = True
                if restart_b:
                    was_running = bool((self.read_running_mask() >> eff_tid) & 1)
                self.stop_threads(1 << eff_tid)
        self.write_reg(ctrl_reg, EXT2_DMA_TXN_UNDO | EXT2_DMA_TXN_RESUME)
        if need_quiesce and restart_b and was_running:
            self.start_threads(1 << eff_tid)

    # -------------------------------------------------------------------------
    # 60 MHz RLE Logic Analyzer & Deterministic Glitch Fuzzer (SRAM #4)
    # -------------------------------------------------------------------------
    def arm_la(
        self,
        mode_4ch=False,
        trig_en=False,
        trig_clc=False,
        src_uo=False,
        wrap=False,
        trig_val=0,
        trig_mask=0,
        allow_unrecorded_trigger=False,
    ):
        """Configure and arm the 60 MHz RLE Logic Analyzer (SRAM #4).

        Rejects 4-channel mode trigger masks targeting invisible upper channels `[7:4]`
        unless `allow_unrecorded_trigger=True`.
        """
        m4 = _require_flag(mode_4ch, "mode_4ch")
        te = _require_flag(trig_en, "trig_en")
        tc = _require_flag(trig_clc, "trig_clc")
        su = _require_flag(src_uo, "src_uo")
        wr = _require_flag(wrap, "wrap")
        allow_unrec = _require_flag(allow_unrecorded_trigger, "allow_unrecorded_trigger")
        _require_int(trig_val, "trig_val", 0, 0xFF)
        _require_int(trig_mask, "trig_mask", 0, 0xFF)
        if m4 and te and (not tc) and (trig_mask & 0xF0) and (not allow_unrec):
            raise ValueError(
                "4-channel LA mode only records channels [3:0], but trig_mask=0x%02X targets "
                "unrecorded upper channels [7:4] (pass allow_unrecorded_trigger=True to override)"
                % trig_mask
            )
        self._last_la_mode_4ch = bool(m4)
        if te and not tc:
            self.write_reg(CSR_BASE + LA_TRIG, (trig_mask << 8) | trig_val)
        ctrl = 1 | (m4 << 2) | (te << 3) | (tc << 4) | (su << 5) | (wr << 6)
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
            "wrapped": bool((stat >> 15) & 1),
            "total_cycles": ((cyc_hi & 0xFF) << 16) | cyc_lo,
        }

    def _read_la_ordered_rle_words(self, mode_4ch=None, allow_live=False):
        allow_live_b = _require_flag(allow_live, "allow_live")
        if mode_4ch is None:
            ctrl = self.read_reg(CSR_BASE + LA_CTRL)
            eff_mode_4ch = bool((ctrl >> 2) & 1)
        else:
            eff_mode_4ch = bool(_require_flag(mode_4ch, "mode_4ch"))
        st = self.read_la_status()
        if (not allow_live_b) and (st["running"] or (st["armed"] and not st["done"])):
            raise RuntimeError(
                "Logic Analyzer is still live (armed=%s, running=%s, done=%s); "
                "call stop_la() first or pass allow_live=True"
                % (st["armed"], st["running"], st["done"])
            )
        wptr = st["wptr"]
        wrapped = st["wrapped"]
        if wrapped:
            raw_sram = self.read_la_sram(LA_DEPTH, origin=0)
            start = wptr % LA_DEPTH
            ordered_words = raw_sram[start:] + raw_sram[:start]
        else:
            if wptr > LA_DEPTH:
                raise RuntimeError("Invalid LA wptr=%d > LA_DEPTH=%d" % (wptr, LA_DEPTH))
            ordered_words = self.read_la_sram(wptr, origin=0) if wptr > 0 else []
        return eff_mode_4ch, st, ordered_words

    def iter_la_rle(self, mode_4ch=None, allow_live=False):
        """Stream decoded LA samples lazily (chronological, wrap-aware) without full list allocation."""
        eff_mode_4ch, _, ordered_words = self._read_la_ordered_rle_words(
            mode_4ch=mode_4ch,
            allow_live=allow_live,
        )
        return iter_la_rle_cycles(ordered_words, mode_4ch=eff_mode_4ch)

    def dump_la_rle(self, mode_4ch=None, allow_live=False):
        """Burst-read SRAM #4 RLE capture and decode into chronological per-cycle samples.

        Requires LA to be stopped/done unless `allow_live=True`. When `la_wrapped` (bit 15
        of `CSR_LA_STAT`) is set, reads all 512 ring entries and rotates them into exact
        chronological order starting at `wptr % 512`, reporting `retained_samples` and
        `overwritten_samples` separately.
        """
        eff_mode_4ch, st, ordered_words = self._read_la_ordered_rle_words(
            mode_4ch=mode_4ch,
            allow_live=allow_live,
        )
        samples = decode_rle_words(ordered_words, mode_4ch=eff_mode_4ch)
        retained_samples = len(samples)
        overwritten_samples = max(0, st["total_cycles"] - retained_samples)
        return {
            "mode_4ch": eff_mode_4ch,
            "wptr": st["wptr"],
            "wrapped": st["wrapped"],
            "total_cycles": st["total_cycles"],
            "retained_samples": retained_samples,
            "overwritten_samples": overwritten_samples,
            "raw_words": ordered_words,
            "samples": samples,
        }

    def dump_la_sigrok_csv(self, filepath=None, mode_4ch=None, sample_rate_hz=60_000_000,
                           channel_names=None, allow_live=False):
        """Dump SRAM #4 RLE Logic Analyzer capture as sigrok / PulseView CSV."""
        cap = self.dump_la_rle(mode_4ch=mode_4ch, allow_live=allow_live)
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
        _require_int(pin, "fuzzer pin", 0, 7)
        _require_int(op, "fuzzer op", 0, 3)
        _require_int(width, "fuzzer width", 0, 0xFF)
        _require_int(delay, "fuzzer delay", 0, 0xFFFFFF)
        ut = _require_flag(use_tmr, "use_tmr")
        fl = _require_flag(from_la, "from_la")
        ar = _require_flag(arm, "arm")
        self.write_words(CSR_BASE + FUZZ_DLY_LO, (delay & 0xFFFF, (delay >> 16) & 0xFF))
        ctrl = ar | (ut << 1) | (fl << 2) | (pin << 3) | (op << 6) | (width << 8)
        self.write_reg(CSR_BASE + FUZZ_CTRL, ctrl)

    def read_fuzzer_status(self):
        hi = self.read_reg(CSR_BASE + FUZZ_DLY_HI)
        return {
            "armed": bool((hi >> 8) & 1),
            "active": bool((hi >> 9) & 1),
            "fired": bool((hi >> 10) & 1),
        }

    # -------------------------------------------------------------------------
    # High-Level Protocol Bundle Loader (Prevalidated, Glitch-Free & Inert Stage)
    # -------------------------------------------------------------------------
    def _prevalidate_bundle(self, bundle):
        """Validate EVERY field of `bundle` BEFORE issuing the first SPI write."""
        pack_wheel(bundle.wheel)
        if not isinstance(bundle.threads, dict):
            raise ValueError("bundle.threads must be a dict")
        for tid, tb in sorted(bundle.threads.items()):
            _require_int(tid, "bundle thread tid", 0, NUM_THREADS - 1)
            _validate_bank_range(0, len(tb.words32), THREAD_CODE, "bundle T%d VLIW" % tid)
            for idx, w in enumerate(tb.words32):
                _require_int(w, "bundle T%d words32[%d]" % (tid, idx), 0, 0xFFFFFFFF)
            _require_int(tb.start_pc, "bundle T%d start_pc" % tid, 0, THREAD_CODE - 1)
            _require_int(tb.trap_pc, "bundle T%d trap_pc" % tid, 0, THREAD_CODE - 1)
            _require_int(tb.div, "bundle T%d div" % tid, 0, MAX_THREAD_DIV)
            _require_int(tb.shift, "bundle T%d shift" % tid, 0, 0xFFFF)
            _require_int(tb.lanecfg, "bundle T%d lanecfg" % tid, 0, 0xFFFF)
            _require_int(tb.lanein0, "bundle T%d lanein0" % tid, 0, 0xFFFF)
            _require_int(tb.lanein1, "bundle T%d lanein1" % tid, 0, 0xFFFF)
        for idx, entry in enumerate(bundle.pinsel):
            if len(entry) != 4:
                raise ValueError("bundle.pinsel[%d] must have 4 elements" % idx)
            pin_idx, en, tid, lane = entry
            _require_int(pin_idx, "bundle pinsel[%d].pin_idx" % idx, 0, NUM_OUT_PINS - 1)
            pack_pinsel(en, tid, lane)
        if bundle.be_words:
            _validate_bank_range(0, len(bundle.be_words), BE_SRAM_DEPTH, "bundle Byte-Engine SRAM #3")
            for idx, w in enumerate(bundle.be_words):
                _require_int(w, "bundle be_words[%d]" % idx, 0, 0xFFFF)
        for crc_idx, cfg, poly, init in bundle.crcs:
            _require_int(crc_idx, "bundle crc_idx", 0, 1)
            _require_int(cfg, "bundle crc cfg", 0, 0xFFFF)
            _require_int(poly, "bundle crc poly", 0, 0xFFFFFFFF)
            _require_int(init, "bundle crc init", 0, 0xFFFFFFFF)
        for idx, lut, in_cfg, cfg in bundle.clcs:
            _require_int(idx, "bundle clc idx", 0, NUM_CLCS - 1)
            _require_int(lut, "bundle clc lut", 0, 0xFFFF)
            _require_int(in_cfg, "bundle clc in_cfg", 0, 0xFFFF)
            _require_int(cfg, "bundle clc cfg", 0, 0xFFFF)
        for rule, val, mask, act in bundle.tcam_rules:
            _require_int(rule, "bundle tcam rule", 0, NUM_TCAM_RULES - 1)
            _require_int(val, "bundle tcam val", 0, 0xFFFF)
            _require_int(mask, "bundle tcam mask", 0, 0xFFFF)
            _require_int(act, "bundle tcam act", 0, 0xFFFF)
        if bundle.tcam_ctrl is not None:
            _require_int(bundle.tcam_ctrl, "bundle tcam_ctrl", 0, 0xFFFF)
        for csr_off, csr_val in getattr(bundle, "ext_csr_writes", ()):
            _require_int(csr_off, "bundle ext_csr offset", 0, 0x1FF)
            _require_int(csr_val, "bundle ext_csr value", 0, 0xFFFF)

    def _split_inert_ext_write(self, csr_off, csr_val):
        """Split an extension CSR write into `(inert_val, deferred_active_val)` for `start=False`."""
        if csr_off in (EXT2_DMA_CTRL, EXT2_DMA1_CTRL):
            # Withhold start (bit 0), xbar_trig_en (bit 7), and TXN_* trigger bits [11:8]
            inert_val = csr_val & ~(1 | (1 << 7) | 0x0F00)
            return inert_val, (csr_val if csr_val != inert_val else None)
        if csr_off == EXT2_XBAR_CTRL:
            # Withhold active crossbar actions while staged
            return 0, (csr_val if csr_val != 0 else None)
        if csr_off in (EXT3_CTRL, FUZZ_CTRL, LA_CTRL, DPLL0_CTRL, DPLL1_CTRL, PAIR_CTRL):
            # Withhold enable/arm bit 0 while staged
            inert_val = csr_val & ~1
            return inert_val, (csr_val if csr_val != inert_val else None)
        return csr_val, None

    def load_protocol(self, bundle, start=False, clean_state=True, verify_profile=False):
        """Load a `ProtocolBundle` or `CompiledProtocol` cleanly onto BRAAVOS v0.2/v0.4.1.

        Safety guarantees:
          1. Prevalidates the ENTIRE bundle before issuing the first SPI write.
          2. When `clean_state=True` (default), stops all threads/BE, disables TCAM/fuzzer/
             Ext3/DMA/CLCs, and clears any active stale `PINSEL[0..13]` and `CSR_PIN_OD_MASK`
             so replacement loads never inherit stale routing or open-drain masks.
          3. Guarantees zero power-on pin glitch by writing `T_LANECFG` (pre-loading idle
             `out`/`oe`) BEFORE enabling `G_PINSEL`.
          4. When `start=False`, strictly withholds ALL start/arm/TCAM-enable/DMA-start/
             XBAR-enable/Ext3-enable/DPLL-enable/Pair-enable/CLC-action writes so a staged
             bundle is 100% inert until `commit_staged_protocol()` is called.
        """
        start_b = _require_flag(start, "start")
        clean_b = _require_flag(clean_state, "clean_state")
        verify_b = _require_flag(verify_profile, "verify_profile")

        # 0. Prevalidate entire bundle BEFORE any SPI traffic!
        self._prevalidate_bundle(bundle)

        if verify_b:
            self.verify_profile(bundle)

        deferred_writes = []
        try:
            # 1. Stop all threads & Byte-Engine cleanly before reconfiguring
            self.invalidate_cache()
            self.stop_threads(0xF, stop_be=True)
            # Two-step TCAM disable then stat clear: on v0.4.1 silicon, clr_stat preserves
            # a simultaneous tcam_win hit on the disable cycle, so clear stat once tcam_en==0.
            self.configure_tcam_ctrl(en=False, clr_ovr=True, clr_stat=False)
            self.configure_tcam_ctrl(en=False, clr_ovr=True, clr_stat=True)

            if clean_b:
                # Abort any active/armed DMA channels and disable fuzzer/Ext3/Pair/XBAR/DPLL/CLCs/TCAM rules
                self.abort_dma(0)
                self.abort_dma(1)
                self.write_reg(CSR_BASE + FUZZ_CTRL, 0)
                # Ext3 disarm requires bit 1 (0x0002) in EXT3_CTRL; also clear trigger/pin masks
                self.write_reg(CSR_BASE + EXT3_CTRL, 1 << 1)
                self.write_reg(CSR_BASE + EXT3_CTRL + 1, 0)  # EXT3_TRIG_MASK
                self.write_reg(CSR_BASE + EXT3_CTRL + 2, 0)  # EXT3_PIN_MASK
                self.write_reg(CSR_BASE + EXT2_XBAR_CTRL, 0)
                self.write_reg(CSR_BASE + PAIR_CTRL, 0)
                self.write_reg(CSR_BASE + DPLL0_CTRL, 0)
                self.write_reg(CSR_BASE + DPLL1_CTRL, 0)
                for clc_i in range(NUM_CLCS):
                    self.configure_clc(clc_i, 0, 0, 0)
                self.clear_clc_latched(0xF)
                for rule_i in range(NUM_TCAM_RULES):
                    self.configure_tcam_rule(rule_i, 0, 0, 0)
                # Clear stale hardware open-drain mask before loading replacement bundle
                self.set_pin_od_mask(0)
                # Disable any currently active stale PINSEL[0..13] BEFORE mutating T_LANECFG
                # (on a cold chip all 14 entries are already 0, preserving cold glitch-free order!)
                cur_pinsel = self.read_words(CSR_BASE + PINSEL_BASE, NUM_OUT_PINS)
                for pin_i, cur_val in enumerate(cur_pinsel):
                    if cur_val != 0:
                        self.write_reg(CSR_BASE + PINSEL_BASE + pin_i, 0)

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
                if start_b:
                    self.configure_clc(idx, lut, in_cfg, cfg)
                else:
                    # Stage LUT/inputs inertly (cfg=0 -> no live IRQ/trap/edge events before commit)
                    self.configure_clc(idx, lut, in_cfg, 0)
                    if cfg != 0:
                        deferred_writes.append((CSR_BASE + CLC_BASE + idx * CLC_STRIDE + 2, cfg))
            for rule, val, mask, act in bundle.tcam_rules:
                self.configure_tcam_rule(rule, val, mask, act)
            if bundle.tcam_ctrl is not None:
                if start_b:
                    self.write_reg(CSR_BASE + TCAM_CTRL, bundle.tcam_ctrl)
                else:
                    # Strictly withhold TCAM enable bit 0 while start=False
                    inert_tcam = bundle.tcam_ctrl & ~1
                    if inert_tcam != 0:
                        self.write_reg(CSR_BASE + TCAM_CTRL, inert_tcam)
                    if bundle.tcam_ctrl & 1:
                        deferred_writes.append((CSR_BASE + TCAM_CTRL, bundle.tcam_ctrl))

            # 6b. Configure Wave 5 / Wave 7 / v0.4.1 extension CSRs (OD mask, Ext1, Ext2, Ext3, DPLL, Pair)
            for csr_off, csr_val in getattr(bundle, "ext_csr_writes", ()):
                if start_b:
                    self.write_reg(CSR_BASE + csr_off, csr_val)
                else:
                    inert_val, active_val = self._split_inert_ext_write(csr_off, csr_val)
                    self.write_reg(CSR_BASE + csr_off, inert_val)
                    if active_val is not None:
                        deferred_writes.append((CSR_BASE + csr_off, active_val))

            # 7. Launch threads (+ Byte-Engine) if start=True; else keep staged state 100% inert!
            if start_b:
                self.start_threads(bundle.thread_mask, start_be=bool(bundle.be_words))
            else:
                self._staged_commit_writes = deferred_writes
                self._staged_start_mask = int(bundle.thread_mask) & 0xF
                self._staged_start_be = bool(bundle.be_words)
        except Exception:
            self.invalidate_cache()
            raise

    def commit_staged_protocol(self):
        """Activate a bundle previously staged with `load_protocol(bundle, start=False)`."""
        for addr, val in self._staged_commit_writes:
            self.write_reg(addr, val)
        mask = self._staged_start_mask
        start_be = self._staged_start_be
        self._staged_commit_writes = []
        self._staged_start_mask = 0
        self._staged_start_be = False
        if mask or start_be:
            self.start_threads(mask, start_be=start_be)

    def load_lockstep_twins(
        self,
        source_bundle,
        *,
        primary_pins=None,
        shadow_pins=None,
        tx_words=None,
        arm_la=True,
        start=True,
        clean_state=True,
        reset_timer=True,
    ):
        """Build (if needed), load, and phase-lock-start a hardware Lockstep Twin pair.

        Accepts either a pre-built `LockstepTwinBundle` or any 1-thread (1- or 2-wire)
        `ProtocolBundle` / `CompiledProtocol`.
        """
        try:
            from v02.sw.lockstep_twins import (
                LockstepTwinBundle,
                build_twin_bundle,
                configure_twins_on_loader,
            )
        except ImportError:
            from lockstep_twins import (
                LockstepTwinBundle,
                build_twin_bundle,
                configure_twins_on_loader,
            )

        twin_bundle = (
            source_bundle
            if isinstance(source_bundle, LockstepTwinBundle)
            else build_twin_bundle(
                source_bundle,
                primary_pins=primary_pins,
                shadow_pins=shadow_pins,
                arm_la=arm_la,
            )
        )
        return configure_twins_on_loader(
            self,
            twin_bundle,
            tx_words=tx_words,
            arm_la=arm_la,
            start=start,
            clean_state=clean_state,
            reset_timer=reset_timer,
        )
