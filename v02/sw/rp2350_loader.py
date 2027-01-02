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
PAIR_STATUS = 0x151

# Host SPI service limits (docs/PHYSICAL_TIMING_AND_PMODS.md: 5 MHz default, 7.5 MHz max @ 60 MHz)
DEFAULT_HOST_SPI_HZ = 5_000_000
MAX_SAFE_HOST_SPI_HZ = 7_500_000

# M1: Explicit supported hardware revision map (reject unknown revisions & contradictory profiles)
KNOWN_HW_REV_CODES = {
    "v0.2": 0x0000,
    "v0.3": 0x0000,
    "v0.4": 0x0400,
    "v0.4.1": 0x0401,
}

# H11: Explicit supported launch strategies
LAUNCH_STRATEGY_STANDARD = "standard"
LAUNCH_STRATEGY_LOCKSTEP_TWINS = "lockstep_twins_phase_locked"
SUPPORTED_LAUNCH_STRATEGIES = (
    LAUNCH_STRATEGY_STANDARD,
    LAUNCH_STRATEGY_LOCKSTEP_TWINS,
)

# H1: Declared extension/peripheral CSRs allowed in `ext_csr_writes` and their exact legal bitmasks.
# Per-thread CSRs (0x000..0x07F), G_CTRL (0x080), G_ID (0x081), PINSEL (0x082..0x08F),
# CRC (0x090..0x0AF), MB/IRQ/BE_STAT (0x0B0..0x0B3), TDM wheel (0x0B4..0x0B6),
# timers/PIN_OBS (0x0B8..0x0BC), CLC (0x0C0..0x0CF), TCAM (0x0D0..0x0E9),
# FIFO_DROP_STAT (0x0F8), HW_REV (0x0FA), and read-only/unmapped CSRs are reserved/forbidden.
_ALLOWED_EXT_CSR_MASKS = {
    CSR_PIN_OD_MASK: 0x00FF,
    LA_CTRL: 0x007F,
    LA_TRIG: 0xFFFF,
    FUZZ_CTRL: 0xFFFF,
    FUZZ_DLY_LO: 0xFFFF,
    FUZZ_DLY_HI: 0x00FF,
    EXT1_BYPASS: 0x1FFF,
    EXT1_BYPASS + 1: 0x1FFF,   # EXT1_MAJ3_EN
    EXT1_BYPASS + 2: 0x1FFF,   # EXT1_DEGL_EN
    EXT1_BYPASS + 3: 0x7FFF,   # EXT1_THRESH0
    EXT1_BYPASS + 4: 0x7FFF,   # EXT1_THRESH1
    EXT1_BYPASS + 5: 0x01FF,   # EXT1_THRESH2
    EXT1_BYPASS + 6: 0xFFFF,   # EXT1_GLITCH_CNT
    EXT1_BYPASS + 7: 0x1FFF,   # EXT1_GLITCH_FLG (W1C)
    EXT2_XBAR_ROUTE: 0xFFFF,
    EXT2_XBAR_CTRL: 0x0FFF,
    EXT2_XBAR_STAT: 0x000F,    # W1C doorbell clear
    EXT2_DMA_CTRL: 0x0FFF,
    EXT2_DMA_BASE: 0x01FF,
    EXT2_DMA_LEN: 0x03FF,
    EXT2_DMA1_CTRL: 0x0FFF,
    EXT2_DMA1_BASE: 0x01FF,
    EXT2_DMA1_LEN: 0x03FF,
    EXT3_CTRL: 0x0FFF,
    EXT3_CTRL + 1: 0x03FF,     # EXT3_TRIG_MASK
    EXT3_CTRL + 2: 0xFFFF,     # EXT3_PIN_MASK
    EXT3_CTRL + 3: 0xFFFF,     # EXT3_DELAY
    EXT3_CTRL + 4: 0xFFFF,     # EXT3_WIDTH
    DPLL0_CTRL: 0x0FFF,
    DPLL0_CTRL + 1: 0xFFFF,    # DPLL0_STEP
    DPLL0_CTRL + 2: 0x3FFF,    # DPLL0_PINS
    DPLL0_CTRL + 3: 0xFFFF,    # DPLL0_PHASE
    DPLL1_CTRL: 0x0FFF,
    DPLL1_CTRL + 1: 0xFFFF,    # DPLL1_STEP
    DPLL1_CTRL + 2: 0x3FFF,    # DPLL1_PINS
    DPLL1_CTRL + 3: 0xFFFF,    # DPLL1_PHASE
    PAIR_CTRL: 0xFF01,
}

# H12: Peripheral groups for preserving exact deferred register-write ordering
_EXT_PERIPH_GROUPS = {
    CSR_PIN_OD_MASK: "pin_od",
    LA_CTRL: "la",
    LA_TRIG: "la",
    FUZZ_CTRL: "fuzz",
    FUZZ_DLY_LO: "fuzz",
    FUZZ_DLY_HI: "fuzz",
    EXT1_BYPASS: "ext1",
    EXT1_BYPASS + 1: "ext1",
    EXT1_BYPASS + 2: "ext1",
    EXT1_BYPASS + 3: "ext1",
    EXT1_BYPASS + 4: "ext1",
    EXT1_BYPASS + 5: "ext1",
    EXT1_BYPASS + 6: "ext1",
    EXT1_BYPASS + 7: "ext1",
    EXT2_XBAR_ROUTE: "xbar",
    EXT2_XBAR_CTRL: "xbar",
    EXT2_XBAR_STAT: "xbar",
    EXT2_DMA_CTRL: "dma0",
    EXT2_DMA_BASE: "dma0",
    EXT2_DMA_LEN: "dma0",
    EXT2_DMA1_CTRL: "dma1",
    EXT2_DMA1_BASE: "dma1",
    EXT2_DMA1_LEN: "dma1",
    EXT3_CTRL: "ext3",
    EXT3_CTRL + 1: "ext3",
    EXT3_CTRL + 2: "ext3",
    EXT3_CTRL + 3: "ext3",
    EXT3_CTRL + 4: "ext3",
    DPLL0_CTRL: "dpll0",
    DPLL0_CTRL + 1: "dpll0",
    DPLL0_CTRL + 2: "dpll0",
    DPLL0_CTRL + 3: "dpll0",
    DPLL1_CTRL: "dpll1",
    DPLL1_CTRL + 1: "dpll1",
    DPLL1_CTRL + 2: "dpll1",
    DPLL1_CTRL + 3: "dpll1",
    PAIR_CTRL: "pair",
}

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


def _require_pos_number(value, name):
    """Validate a strictly positive finite int or float (rejects bool, NaN, Inf, <= 0)."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError("%s must be a positive finite number, got %r (%s)" % (name, value, type(value).__name__))
    fval = float(value)
    if fval != fval or fval <= 0.0 or fval == float("inf") or fval == float("-inf"):
        raise ValueError("%s must be a positive finite number, got %r" % (name, value))
    return fval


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

    def __init__(self, spi=None, csn=None, spi_id=0, baudrate=None,
                 sck_pin=TT_DBV3_SCK_PIN, mosi_pin=TT_DBV3_MOSI_PIN,
                 miso_pin=TT_DBV3_MISO_PIN, cs_pin=TT_DBV3_CS_PIN, csn_pin=None):
        eff_cs_pin = csn_pin if csn_pin is not None else cs_pin
        if baudrate is None:
            spi_baud = getattr(spi, "baudrate", None) if spi is not None else None
            if spi_baud is not None and not isinstance(spi_baud, bool) and isinstance(spi_baud, int) and spi_baud > 0:
                eff_baudrate = spi_baud
            else:
                eff_baudrate = DEFAULT_HOST_SPI_HZ
        else:
            eff_baudrate = _require_int(baudrate, "baudrate", 1)

        if csn is None:
            csn = Pin(eff_cs_pin, Pin.OUT, value=1)
        if spi is None:
            # Tiny Tapeout Demo Board v3 routes ui[7]=SCK to GPIO 24, which cannot be
            # RP2350 hardware SPI SCK. Use SoftSPI by default (achieves lower effective
            # SCLK than nominal baudrate; pass a PIO SPI adapter via `spi=` for full 5 MHz).
            spi = SoftSPI(
                baudrate=eff_baudrate,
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
        self.baudrate = eff_baudrate
        self.sck_pin = sck_pin
        self.mosi_pin = mosi_pin
        self.miso_pin = miso_pin
        self.cs_pin = eff_cs_pin
        self.csn_pin = eff_cs_pin
        self._last_la_mode_4ch = False
        self._dma_cfg = {}
        self._staged_state = "idle"
        self._staged_launch_strategy = LAUNCH_STRATEGY_STANDARD
        self._staged_wheel = None
        self._staged_clc_writes = []
        self._staged_tcam_writes = []
        self._staged_ext_writes = []
        self._staged_commit_writes = []
        self._staged_start_mask = 0
        self._staged_start_be = False
        self._staged_reset_timer = False
        self._staged_fail_error = None

    @property
    def staged_state(self):
        """Current staged commit lifecycle state: 'idle', 'staged', 'committed', or 'failed'."""
        return self._staged_state

    def clear_staged_state(self):
        """Public helper (A12): clear any pending or failed staged commit plan cleanly."""
        self._staged_state = "idle"
        self._staged_launch_strategy = LAUNCH_STRATEGY_STANDARD
        self._staged_wheel = None
        self._staged_clc_writes = []
        self._staged_tcam_writes = []
        self._staged_ext_writes = []
        self._staged_commit_writes = []
        self._staged_start_mask = 0
        self._staged_start_be = False
        self._staged_reset_timer = False
        self._staged_fail_error = None

    def stage_commit_plan(
        self,
        commit_writes=(),
        start_mask=0,
        start_be=False,
        launch_strategy=LAUNCH_STRATEGY_STANDARD,
        wheel=None,
        clc_writes=(),
        tcam_writes=(),
        ext_writes=(),
        reset_timer=False,
    ):
        """Public helper (A12): stage an explicit commit plan for `commit_staged_protocol()`."""
        if launch_strategy not in SUPPORTED_LAUNCH_STRATEGIES:
            raise ValueError(
                "Unsupported launch_strategy %r (expected one of %r)"
                % (launch_strategy, SUPPORTED_LAUNCH_STRATEGIES)
            )
        mask_v = _require_int(start_mask, "start_mask", 0, 0xF)
        sbe_b = bool(_require_flag(start_be, "start_be"))
        rtmr_b = bool(_require_flag(reset_timer, "reset_timer"))
        self._staged_launch_strategy = launch_strategy
        self._staged_wheel = list(wheel) if wheel is not None else None
        self._staged_clc_writes = list(clc_writes)
        self._staged_tcam_writes = list(tcam_writes)
        self._staged_ext_writes = list(ext_writes)
        self._staged_commit_writes = list(commit_writes)
        self._staged_start_mask = mask_v
        self._staged_start_be = sbe_b
        self._staged_reset_timer = rtmr_b
        self._staged_fail_error = None
        self._staged_state = "staged"

    def recover_failed_commit(self, stop_all=True):
        """Quiesce hardware and clear a failed mid-commit state (L13)."""
        if _require_flag(stop_all, "stop_all"):
            self.stop_threads(0xF, stop_be=True)
        self.invalidate_cache()

    def invalidate_cache(self):
        """Invalidate all cached driver state (DMA configs, staged commit queue)."""
        self._dma_cfg.clear()
        self.clear_staged_state()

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
        """Verify connected silicon satisfies a compiled image's `release_profile` (M1).

        Checks:
          1. Known `hw_rev` revision map (`v0.2`, `v0.3`, `v0.4`, `v0.4.1`); rejects unknown labels.
          2. Contradiction guard: explicit `min_hw_rev_code` must be >= both `KNOWN_HW_REV_CODES[hw_rev]`
             and any v0.4/v0.4.1 feature requirements in the profile/bundle.
          3. `G_ID` (`0x8081`) == `profile["chip_id"]` (default `0xC402`).
          4. `CSR_HW_REV` (`0x80FA`) >= required `min_hw_rev_code`.
        Raises `ValueError` on unknown/contradictory profiles BEFORE SPI reads, and
        `RuntimeError` if connected silicon is incompatible.
        """
        orig_obj = profile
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

        has_hw_rev = ("hw_rev" in prof and prof["hw_rev"] is not None)
        has_min_code = ("min_hw_rev_code" in prof and prof["min_hw_rev_code"] is not None)
        if not has_hw_rev and not has_min_code:
            raise ValueError("profile must declare a known 'hw_rev' or 'min_hw_rev_code'")

        rev_required_code = 0x0000
        if has_hw_rev:
            hw_rev_label = prof["hw_rev"]
            if not isinstance(hw_rev_label, str) or hw_rev_label not in KNOWN_HW_REV_CODES:
                raise ValueError(
                    "Unknown hardware revision %r in profile (supported: %s)"
                    % (hw_rev_label, ", ".join(sorted(KNOWN_HW_REV_CODES.keys())))
                )
            rev_required_code = KNOWN_HW_REV_CODES[hw_rev_label]

        # Derive feature-implied minimum silicon revision code
        feature_required_code = 0x0000
        req_feats = prof.get("required_features") or prof.get("features")
        if isinstance(req_feats, (list, tuple, set)):
            for feat in req_feats:
                fstr = str(feat).lower()
                if fstr in ("pin_od_mask", "csr_pin_od_mask", "hw_od_mask", "fifo_drop_stat", "csr_fifo_drop_stat", "hw_rev", "csr_hw_rev"):
                    if feature_required_code < 0x0401:
                        feature_required_code = 0x0401
                elif fstr in ("txn_dma", "dma_txn", "dpll", "pair_compare"):
                    if feature_required_code < 0x0400:
                        feature_required_code = 0x0400
        if prof.get("requires_hw_od_mask") or prof.get("uses_v041_csr"):
            if feature_required_code < 0x0401:
                feature_required_code = 0x0401
        if not isinstance(orig_obj, dict):
            for csr_off, csr_val in getattr(orig_obj, "ext_csr_writes", ()) or ():
                if (csr_off == CSR_PIN_OD_MASK and csr_val != 0) or csr_off == CSR_FIFO_DROP_STAT:
                    if feature_required_code < 0x0401:
                        feature_required_code = 0x0401

        required_floor = rev_required_code if rev_required_code >= feature_required_code else feature_required_code
        if has_min_code:
            explicit_min = _require_int(prof["min_hw_rev_code"], "profile min_hw_rev_code", 0, 0xFFFF)
            if explicit_min < required_floor:
                raise ValueError(
                    "Contradictory profile: explicit min_hw_rev_code=0x%04X is below required 0x%04X "
                    "for hw_rev=%r / declared features"
                    % (explicit_min, required_floor, prof.get("hw_rev"))
                )
            min_rev = explicit_min
        else:
            min_rev = required_floor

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

    def verify_host_service(self, bundle, allow_host_spi_override=False):
        """Verify bundle `host_service` SPI rate assumptions against this loader's baudrate (H3).

        Rejects images whose `metadata["host_service"]` (or `rtc_admission["host_service"]` /
        `release_profile["host_service"]`) requires a Host SPI clock exceeding this loader's
        configured `baudrate` or BRAAVOS's documented `7.5 MHz` ceiling, unless
        `allow_host_spi_override=True` is explicitly passed.
        """
        override_b = bool(_require_flag(allow_host_spi_override, "allow_host_spi_override"))
        meta = getattr(bundle, "metadata", None)
        if not isinstance(meta, dict):
            return {"active": False, "required_spi_hz": None, "loader_baudrate_hz": self.baudrate}

        hs = meta.get("host_service")
        if hs is None and isinstance(meta.get("rtc_admission"), dict):
            hs = meta["rtc_admission"].get("host_service")
        if hs is None and isinstance(meta.get("release_profile"), dict):
            hs = meta["release_profile"].get("host_service")
        if hs is None:
            return {"active": False, "required_spi_hz": None, "loader_baudrate_hz": self.baudrate}
        if not isinstance(hs, dict):
            raise ValueError("bundle metadata 'host_service' must be a dict, got %s" % type(hs).__name__)

        has_rate_key = any(k in hs and hs[k] is not None for k in ("host_spi_hz", "required_spi_hz", "spi_hz", "spi_half_clks"))
        active_raw = hs.get("active", has_rate_key)
        active = bool(_require_flag(active_raw, "host_service.active"))
        if not active:
            return {"active": False, "required_spi_hz": None, "loader_baudrate_hz": self.baudrate}

        req_hz = None
        for key in ("host_spi_hz", "required_spi_hz", "spi_hz"):
            if key in hs and hs[key] is not None:
                req_hz = _require_pos_number(hs[key], "host_service.%s" % key)
                break
        if req_hz is None and "spi_half_clks" in hs and hs["spi_half_clks"] is not None:
            half_clks = _require_int(hs["spi_half_clks"], "host_service.spi_half_clks", 1)
            clk_hz = _require_pos_number(
                hs.get("clock_hz", getattr(bundle, "clock_hz", 60_000_000)),
                "host_service.clock_hz",
            )
            req_hz = clk_hz / (2.0 * float(half_clks))
        if req_hz is None:
            req_hz = float(DEFAULT_HOST_SPI_HZ)

        exceeds_max = req_hz > float(MAX_SAFE_HOST_SPI_HZ)
        exceeds_loader = req_hz > float(self.baudrate)
        if exceeds_max or exceeds_loader:
            reasons = []
            if exceeds_max:
                reasons.append("exceeds BRAAVOS v0.4.1 max supported Host SPI rate (%d Hz)" % MAX_SAFE_HOST_SPI_HZ)
            if exceeds_loader:
                reasons.append("exceeds loader configured SPI baudrate (%d Hz)" % self.baudrate)
            msg = (
                "Incompatible host_service SPI rate: image requires %.0f Hz, which %s "
                "(pass allow_host_spi_override=True to override)"
                % (req_hz, " and ".join(reasons))
            )
            if not override_b:
                raise ValueError(msg)
            _emit_warning("allow_host_spi_override=True: %s" % msg)

        return {
            "active": True,
            "required_spi_hz": req_hz,
            "loader_baudrate_hz": self.baudrate,
            "overridden": bool(override_b and (exceeds_max or exceeds_loader)),
        }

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

    _DMA_PULSE_ONLY_WORDS = (
        EXT2_DMA_TXN_HOLD,
        EXT2_DMA_TXN_KEEP,
        EXT2_DMA_TXN_UNDO,
        1 | EXT2_DMA_TXN_RESUME,
        EXT2_DMA_TXN_UNDO | EXT2_DMA_TXN_RESUME,
    )

    def _resolve_dma_dir_tid(self, channel, direction=None, tid=None):
        """Resolve `(direction, tid)` by cross-checking live hardware `DMA_CTRL` CSR."""
        dir_bit = None if direction is None else _parse_dma_dir(direction)
        eff_tid = None if tid is None else _require_int(tid, "DMA tid", 0, NUM_THREADS - 1)
        # Always cross-check live hardware DMA_CTRL whenever direction or tid was not explicitly supplied
        if dir_bit is None or eff_tid is None:
            ctrl_reg = self._dma_regs(channel)[0]
            ctrl = self.read_reg(ctrl_reg)
            cached = self._dma_cfg.get(channel)
            if cached is not None and (ctrl in self._DMA_PULSE_ONLY_WORDS or ctrl == 0):
                hw_dir = cached["direction"]
                hw_tid = cached["tid"]
            else:
                hw_dir = (ctrl >> 2) & 1
                hw_tid = (ctrl >> 3) & 0x3
            if dir_bit is None:
                dir_bit = hw_dir
            if eff_tid is None:
                eff_tid = hw_tid
        return dir_bit, eff_tid

    def _read_live_dma_channel_state(self, channel):
        """Read live hardware DMA_CTRL/DMA_STAT and combine with cached ownership state."""
        ctrl_reg, _, _, stat_reg, _ = self._dma_regs(channel)
        ctrl = self.read_reg(ctrl_reg)
        stat = self.read_reg(stat_reg)
        cached = self._dma_cfg.get(channel)
        if cached is not None and (ctrl in self._DMA_PULSE_ONLY_WORDS or ctrl == 0):
            hw_dir = cached["direction"]
            hw_tid = cached["tid"]
        else:
            hw_dir = (ctrl >> 2) & 1
            hw_tid = (ctrl >> 3) & 0x3
        hw_busy = bool((stat >> 15) & 1)
        hw_armed = bool((stat >> 13) & 1)
        hw_held = bool((stat >> 12) & 1) or bool((ctrl >> 8) & 1)
        hw_undone = bool((stat >> 11) & 1) or bool((ctrl >> 10) & 1)
        return {
            "tid": hw_tid,
            "direction": hw_dir,
            "busy": hw_busy,
            "armed_xbar": hw_armed,
            "held": hw_held,
            "undone": hw_undone,
            "reserved": hw_busy or hw_armed or hw_held or hw_undone,
        }

    def _is_live_pair_mode_enabled(self):
        """Check live hardware `braavos_pair` enabled state (`PAIR_STATUS[2]` or mock `PAIR_CTRL[0]`)."""
        p_stat = self.read_reg(CSR_BASE + PAIR_STATUS)
        if (p_stat >> 2) & 1:
            return True
        p_ctrl = self.read_reg(CSR_BASE + PAIR_CTRL)
        return bool(p_ctrl & 1)

    def _validate_dma_ownership(self, channel, tid, dir_bit, pair_mode=False, check_self_held=False, action="configure"):
        """Enforce M17 DMA ownership across active, armed, HOLD, UNDO, and RESUME."""
        pair_b = _require_flag(pair_mode, "pair_mode")
        dir_str = "RX" if dir_bit == 1 else "TX"

        # 1. Static pair_mode check BEFORE any SPI reads
        if pair_b and dir_bit == 1 and tid in (0, 1):
            raise ValueError(
                "RX DMA on T%d is illegal when pair_mode is enabled — "
                "braavos_pair lockstep comparator owns Thread 0/1 RX FIFOs and masks core_dma_rx_flush[1:0]"
                % (tid,)
            )

        # 2. Cached same-channel HOLD/UNDO guard on reassignment/reconfiguration (ZERO SPI writes)
        if check_self_held:
            self_cfg = self._dma_cfg.get(channel)
            if self_cfg is not None and (self_cfg.get("held") or self_cfg.get("undone")):
                sdir = "RX" if self_cfg["direction"] == 1 else "TX"
                raise ValueError(
                    "DMA CH%d has a held/undone transaction on T%d %s FIFO — "
                    "call dma_txn_keep(%d) or abort_dma(%d) before reassigning/reconfiguring"
                    % (channel, self_cfg["tid"], sdir, channel, channel)
                )

        # 3. Cached peer-channel same-(tid, direction) conflict (active, armed, held, or undone)
        other_ch = 1 - channel
        other_cfg = self._dma_cfg.get(other_ch)
        if other_cfg is not None:
            other_reserved = bool(
                other_cfg.get("active", True) or other_cfg.get("held") or other_cfg.get("undone")
            )
            if other_reserved and other_cfg["tid"] == tid and other_cfg["direction"] == dir_bit:
                state_desc = "held/undone" if (other_cfg.get("held") or other_cfg.get("undone")) else "active"
                raise ValueError(
                    "DMA CH%d cannot %s T%d %s FIFO: conflicts with %s CH%d — "
                    "dual-channel same-(tid, direction) sharing causes cross-channel FIFO push/pop & TXN_UNDO flush clobber "
                    "(call dma_txn_keep(%d) or abort_dma(%d) first)"
                    % (channel, action, tid, dir_str, state_desc, other_ch, other_ch, other_ch)
                )

        # 4. Live hardware checks: self held/undone (on reassignment), peer live state, and live pair_mode
        if check_self_held:
            live_self = self._read_live_dma_channel_state(channel)
            if live_self["held"] or live_self["undone"]:
                sdir = "RX" if live_self["direction"] == 1 else "TX"
                raise ValueError(
                    "DMA CH%d has a live hardware HOLD/UNDO checkpoint on T%d %s FIFO — "
                    "call dma_txn_keep(%d) or abort_dma(%d) before reassigning/reconfiguring"
                    % (channel, live_self["tid"], sdir, channel, channel)
                )

        live_peer = self._read_live_dma_channel_state(other_ch)
        if live_peer["reserved"] and live_peer["tid"] == tid and live_peer["direction"] == dir_bit:
            state_desc = "held/undone" if (live_peer["held"] or live_peer["undone"]) else "active/armed"
            raise ValueError(
                "DMA CH%d cannot %s T%d %s FIFO: conflicts with live %s peer CH%d — "
                "call dma_txn_keep(%d) or abort_dma(%d) first"
                % (channel, action, tid, dir_str, state_desc, other_ch, other_ch, other_ch)
            )

        if dir_bit == 1 and tid in (0, 1) and self._is_live_pair_mode_enabled():
            raise ValueError(
                "RX DMA on T%d cannot %s while live hardware pair_mode is enabled — "
                "braavos_pair lockstep comparator owns Thread 0/1 RX FIFOs"
                % (tid, action)
            )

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
          2. Rejects RX DMA on `tid in (0, 1)` when `pair_mode=True` or live `braavos_pair` is enabled.
          3. Rejects dual-channel same-`(tid, direction)` sharing across CH0 & CH1 (active, armed,
             HOLD, or UNDO) and requires `KEEP` or `ABORT` before reusing a held channel.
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

        self._validate_dma_ownership(
            channel=channel,
            tid=tid,
            dir_bit=dir_bit,
            pair_mode=pair_b,
            check_self_held=True,
            action="configure",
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
            "active": bool(start_b or xbar_b),
            "held": bool(hold_b),
            "undone": False,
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
        """Immediately abort an active, armed, or held DMA channel and release its ownership."""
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
        """Pulse v0.4 `TXN_HOLD` and mark the channel's `(tid, direction)` as reserved/held (M17)."""
        ctrl_reg = self._dma_regs(channel)[0]
        prev_cfg = self._dma_cfg.get(channel)
        if prev_cfg is not None:
            saved = dict(prev_cfg)
        else:
            dir_bit, eff_tid = self._resolve_dma_dir_tid(channel)
            saved = {"tid": eff_tid, "direction": dir_bit, "active": True}
        self.write_reg(ctrl_reg, EXT2_DMA_TXN_HOLD)
        saved["held"] = True
        saved["undone"] = False
        self._dma_cfg[channel] = saved

    def dma_txn_keep(self, channel):
        """Pulse v0.4 `TXN_KEEP` releasing checkpoint; releases reservation if channel is idle (M17)."""
        ctrl_reg, _, _, stat_reg, _ = self._dma_regs(channel)
        prev_cfg = self._dma_cfg.get(channel)
        saved = dict(prev_cfg) if prev_cfg is not None else None
        self.write_reg(ctrl_reg, EXT2_DMA_TXN_KEEP)
        stat = self.read_reg(stat_reg)
        still_active = bool((stat >> 15) & 1) or bool((stat >> 13) & 1)
        if still_active and saved is not None:
            saved["held"] = False
            saved["undone"] = False
            saved["active"] = True
            self._dma_cfg[channel] = saved
        else:
            self._dma_cfg.pop(channel, None)

    def dma_txn_resume(self, channel, pair_mode=False):
        """Validate live peer & pair-mode state, then pulse v0.4 `start | TXN_RESUME` (M17)."""
        ctrl_reg = self._dma_regs(channel)[0]
        pair_b = _require_flag(pair_mode, "pair_mode")
        prev_cfg = self._dma_cfg.get(channel)
        dir_bit, eff_tid = self._resolve_dma_dir_tid(channel)
        self._validate_dma_ownership(
            channel=channel,
            tid=eff_tid,
            dir_bit=dir_bit,
            pair_mode=pair_b,
            check_self_held=False,
            action="resume",
        )
        saved = dict(prev_cfg) if prev_cfg is not None else {"tid": eff_tid, "direction": dir_bit}
        self.write_reg(ctrl_reg, 1 | EXT2_DMA_TXN_RESUME)
        saved["tid"] = eff_tid
        saved["direction"] = dir_bit
        saved["active"] = True
        saved["undone"] = False
        saved["held"] = bool(saved.get("held", False))
        self._dma_cfg[channel] = saved

    def dma_txn_undo(
        self,
        channel,
        direction=None,
        tid=None,
        quiesce_thread=True,
        restart_thread=False,
    ):
        """Pulse v0.4 `TXN_UNDO` (1-cycle atomic rollback + stale FIFO flush) while retaining ownership (M17).

        When `quiesce_thread=True` (default) and the channel is TX-direction (`direction == 0`),
        cross-checks live hardware `DMA_CTRL` and stops/quiesces the target VLIW thread via
        `G_CTRL` BEFORE pulsing `TXN_UNDO` (`flush_i`), preventing same-cycle FWFT
        `TX_PULL && flush_i` wire duplication.
        """
        ctrl_reg = self._dma_regs(channel)[0]
        quiesce_b = _require_flag(quiesce_thread, "quiesce_thread")
        restart_b = _require_flag(restart_thread, "restart_thread")
        prev_cfg = self._dma_cfg.get(channel)
        was_running = False
        need_quiesce = False
        dir_bit = None
        eff_tid = None
        if quiesce_b:
            dir_bit, eff_tid = self._resolve_dma_dir_tid(channel, direction=direction, tid=tid)
            if dir_bit == 0:
                need_quiesce = True
                if restart_b:
                    was_running = bool((self.read_running_mask() >> eff_tid) & 1)
                self.stop_threads(1 << eff_tid)
        elif direction is not None or tid is not None:
            dir_bit, eff_tid = self._resolve_dma_dir_tid(channel, direction=direction, tid=tid)
        elif prev_cfg is not None:
            dir_bit = prev_cfg["direction"]
            eff_tid = prev_cfg["tid"]

        saved = dict(prev_cfg) if prev_cfg is not None else (
            {"tid": eff_tid, "direction": dir_bit} if (eff_tid is not None and dir_bit is not None) else None
        )
        self.write_reg(ctrl_reg, EXT2_DMA_TXN_UNDO)
        if saved is not None:
            if eff_tid is not None:
                saved["tid"] = eff_tid
            if dir_bit is not None:
                saved["direction"] = dir_bit
            saved["active"] = False
            saved["held"] = True
            saved["undone"] = True
            self._dma_cfg[channel] = saved
        if need_quiesce and restart_b and was_running:
            self.start_threads(1 << eff_tid)

    def dma_txn_undo_resume(
        self,
        channel,
        direction=None,
        tid=None,
        quiesce_thread=True,
        restart_thread=False,
        pair_mode=False,
    ):
        """Validate live peer & pair-mode state, then pulse v0.4 `TXN_UNDO | TXN_RESUME` (M17).

        When `quiesce_thread=True` (default) and the channel is TX-direction (`direction == 0`),
        cross-checks live hardware `DMA_CTRL` and stops/quiesces the target VLIW thread via
        `G_CTRL` BEFORE pulsing `TXN_UNDO | TXN_RESUME`, preventing same-cycle FWFT
        `TX_PULL && flush_i` wire duplication.
        """
        ctrl_reg = self._dma_regs(channel)[0]
        quiesce_b = _require_flag(quiesce_thread, "quiesce_thread")
        restart_b = _require_flag(restart_thread, "restart_thread")
        pair_b = _require_flag(pair_mode, "pair_mode")
        prev_cfg = self._dma_cfg.get(channel)
        dir_bit, eff_tid = self._resolve_dma_dir_tid(channel, direction=direction, tid=tid)
        self._validate_dma_ownership(
            channel=channel,
            tid=eff_tid,
            dir_bit=dir_bit,
            pair_mode=pair_b,
            check_self_held=False,
            action="undo/resume",
        )
        was_running = False
        need_quiesce = False
        if quiesce_b and dir_bit == 0:
            need_quiesce = True
            if restart_b:
                was_running = bool((self.read_running_mask() >> eff_tid) & 1)
            self.stop_threads(1 << eff_tid)
        saved = dict(prev_cfg) if prev_cfg is not None else {"tid": eff_tid, "direction": dir_bit}
        self.write_reg(ctrl_reg, EXT2_DMA_TXN_UNDO | EXT2_DMA_TXN_RESUME)
        saved["tid"] = eff_tid
        saved["direction"] = dir_bit
        saved["active"] = True
        saved["held"] = True
        saved["undone"] = False
        self._dma_cfg[channel] = saved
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
    def _resolve_launch_strategy(self, bundle):
        """Resolve and validate `bundle.metadata["launch_strategy"]` (H11)."""
        meta = getattr(bundle, "metadata", None)
        if not isinstance(meta, dict) or "launch_strategy" not in meta or meta["launch_strategy"] is None:
            return LAUNCH_STRATEGY_STANDARD
        strategy = meta["launch_strategy"]
        if not isinstance(strategy, str) or strategy not in SUPPORTED_LAUNCH_STRATEGIES:
            raise ValueError(
                "Unsupported launch_strategy %r (expected one of %r)"
                % (strategy, SUPPORTED_LAUNCH_STRATEGIES)
            )
        return strategy

    def _prevalidate_bundle(self, bundle, allow_host_spi_override=False):
        """Validate EVERY field of `bundle` BEFORE issuing the first SPI write (H1, H3, H11, M13)."""
        launch_strategy = self._resolve_launch_strategy(bundle)
        self.verify_host_service(bundle, allow_host_spi_override=allow_host_spi_override)

        pack_wheel(bundle.wheel)
        if not isinstance(bundle.threads, dict):
            raise ValueError("bundle.threads must be a dict")

        if launch_strategy == LAUNCH_STRATEGY_LOCKSTEP_TWINS:
            w = list(bundle.wheel)
            if len(w) < 2 or len(w) > 8 or (len(w) % 2) != 0:
                raise ValueError(
                    "launch_strategy='lockstep_twins_phase_locked' requires an even twin wheel of length 2..8, got %r"
                    % (w,)
                )
            p_tid, s_tid = w[0], w[1]
            if p_tid is None or s_tid is None or p_tid == s_tid:
                raise ValueError(
                    "launch_strategy='lockstep_twins_phase_locked' requires two distinct twin TIDs in wheel, got %r"
                    % (w,)
                )
            for i in range(0, len(w), 2):
                if w[i] != p_tid or w[i + 1] != s_tid:
                    raise ValueError(
                        "launch_strategy='lockstep_twins_phase_locked' requires alternating [%d, %d, ...] wheel, got %r"
                        % (p_tid, s_tid, w)
                    )
            if p_tid not in bundle.threads or s_tid not in bundle.threads:
                raise ValueError(
                    "launch_strategy='lockstep_twins_phase_locked' requires both twin threads T%d and T%d in bundle.threads"
                    % (p_tid, s_tid)
                )

        for tid, tb in sorted(bundle.threads.items()):
            _require_int(tid, "bundle thread tid", 0, NUM_THREADS - 1)
            n_words = len(tb.words32)
            _validate_bank_range(0, n_words, THREAD_CODE, "bundle T%d VLIW" % tid)
            for idx, w in enumerate(tb.words32):
                _require_int(w, "bundle T%d words32[%d]" % (tid, idx), 0, 0xFFFFFFFF)
            _require_int(tb.start_pc, "bundle T%d start_pc" % tid, 0, THREAD_CODE - 1)
            _require_int(tb.trap_pc, "bundle T%d trap_pc" % tid, 0, THREAD_CODE - 1)
            # M13: Require start_pc within initialized instruction range [0, len(words32))
            if n_words == 0:
                raise ValueError("bundle T%d has empty words32 (start_pc=%d is uninitialized)" % (tid, tb.start_pc))
            if tb.start_pc >= n_words:
                raise ValueError(
                    "bundle T%d start_pc=%d is outside initialized program range [0, %d)"
                    % (tid, tb.start_pc, n_words)
                )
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

        trap_tids = set()
        for rule, val, mask, act in bundle.tcam_rules:
            _require_int(rule, "bundle tcam rule", 0, NUM_TCAM_RULES - 1)
            _require_int(val, "bundle tcam val", 0, 0xFFFF)
            _require_int(mask, "bundle tcam mask", 0, 0xFFFF)
            _require_int(act, "bundle tcam act", 0, 0xFFFF)
            if ((act >> 15) & 1) and ((act >> 11) & 1):
                trap_tids.add((act >> 12) & 0x3)
        if bundle.tcam_ctrl is not None:
            _require_int(bundle.tcam_ctrl, "bundle tcam_ctrl", 0, 0xFFFF)

        # H1: Strict ext_csr_writes allowlist, legal bitmasks, and DMA/pair consistency check
        dma_sim = {
            0: {"base": None, "length": None, "active": False, "tid": None, "direction": None},
            1: {"base": None, "length": None, "active": False, "tid": None, "direction": None},
        }
        pair_enabled = False
        xbar_route = 0
        raw_ext_writes = getattr(bundle, "ext_csr_writes", ()) or ()
        for idx, item in enumerate(raw_ext_writes):
            if not isinstance(item, (tuple, list)) or len(item) != 2:
                raise ValueError("bundle.ext_csr_writes[%d] must be a (csr_off, csr_val) pair" % idx)
            csr_off, csr_val = item
            _require_int(csr_off, "bundle ext_csr_writes[%d] offset" % idx, 0, 0x1FF)
            _require_int(csr_val, "bundle ext_csr_writes[%d] value" % idx, 0, 0xFFFF)
            if csr_off not in _ALLOWED_EXT_CSR_MASKS:
                raise ValueError(
                    "Forbidden or reserved CSR offset 0x%03X in ext_csr_writes[%d]: "
                    "G_CTRL, TDM wheel, PINSEL, per-thread, CRC, CLC, TCAM, and RO CSRs are reserved for typed operations"
                    % (csr_off, idx)
                )
            legal_mask = _ALLOWED_EXT_CSR_MASKS[csr_off]
            illegal_bits = csr_val & ~legal_mask
            if illegal_bits != 0:
                raise ValueError(
                    "Illegal bit(s) 0x%04X in ext_csr_writes[%d] for CSR 0x%03X (legal bitmask 0x%04X)"
                    % (illegal_bits, idx, csr_off, legal_mask)
                )
            if csr_off in (EXT2_DMA_LEN, EXT2_DMA1_LEN) and csr_val > 512:
                raise ValueError(
                    "bundle ext_csr_writes[%d] DMA length=%d exceeds 512" % (idx, csr_val)
                )

            if csr_off == EXT2_XBAR_ROUTE:
                xbar_route = csr_val
            elif csr_off == EXT2_XBAR_CTRL:
                for tgt_tid in range(NUM_THREADS):
                    act_code = (csr_val >> (4 + 2 * tgt_tid)) & 0x3
                    routed = ((xbar_route >> (4 * tgt_tid)) & 0xF) != 0
                    sw_evt = ((csr_val >> tgt_tid) & 1) != 0
                    if act_code == 2 and (routed or sw_evt):
                        trap_tids.add(tgt_tid)
            elif csr_off == PAIR_CTRL:
                pair_enabled = bool(csr_val & 1)
            elif csr_off == EXT2_DMA_BASE:
                dma_sim[0]["base"] = csr_val
            elif csr_off == EXT2_DMA_LEN:
                dma_sim[0]["length"] = csr_val
            elif csr_off == EXT2_DMA1_BASE:
                dma_sim[1]["base"] = csr_val
            elif csr_off == EXT2_DMA1_LEN:
                dma_sim[1]["length"] = csr_val
            elif csr_off in (EXT2_DMA_CTRL, EXT2_DMA1_CTRL):
                ch = 0 if csr_off == EXT2_DMA_CTRL else 1
                is_abort = bool((csr_val >> 1) & 1)
                is_start = bool(csr_val & 1)
                is_xbar = bool((csr_val >> 7) & 1)
                is_txn = bool(csr_val & 0x0F00)
                if is_abort:
                    dma_sim[ch]["active"] = False
                elif is_start or is_xbar:
                    keep_cfg = bool(csr_val & (EXT2_DMA_TXN_RESUME | EXT2_DMA_TXN_UNDO))
                    if not keep_cfg:
                        d_dir = (csr_val >> 2) & 1
                        d_tid = (csr_val >> 3) & 0x3
                        d_wrap = bool((csr_val >> 6) & 1)
                        if dma_sim[ch]["base"] is not None and dma_sim[ch]["length"] is not None:
                            validate_dma_bounds(dma_sim[ch]["base"], dma_sim[ch]["length"], wrap=d_wrap)
                        dma_sim[ch]["direction"] = d_dir
                        dma_sim[ch]["tid"] = d_tid
                    dma_sim[ch]["active"] = True
                elif is_txn:
                    if (csr_val & EXT2_DMA_TXN_KEEP) and not dma_sim[ch]["active"]:
                        dma_sim[ch]["active"] = False

        # Validate joint DMA ownership & pair_mode compatibility across ext_csr_writes
        if (
            dma_sim[0]["active"]
            and dma_sim[1]["active"]
            and dma_sim[0]["tid"] is not None
            and dma_sim[0]["tid"] == dma_sim[1]["tid"]
            and dma_sim[0]["direction"] == dma_sim[1]["direction"]
        ):
            raise ValueError(
                "bundle ext_csr_writes configures both DMA CH0 and CH1 on T%d %s FIFO"
                % (dma_sim[0]["tid"], "RX" if dma_sim[0]["direction"] == 1 else "TX")
            )
        if pair_enabled:
            for ch in (0, 1):
                if dma_sim[ch]["active"] and dma_sim[ch]["direction"] == 1 and dma_sim[ch]["tid"] in (0, 1):
                    raise ValueError(
                        "bundle ext_csr_writes enables RX DMA CH%d on T%d while PAIR_CTRL is enabled"
                        % (ch, dma_sim[ch]["tid"])
                    )

        # M13: Validate trap_pc for every trap-referenced thread and any explicit non-zero trap_pc
        for t_tid in sorted(trap_tids):
            if t_tid not in bundle.threads:
                raise ValueError(
                    "bundle references trap on T%d via TCAM/XBAR, but T%d is not loaded in bundle.threads"
                    % (t_tid, t_tid)
                )
            tb = bundle.threads[t_tid]
            if tb.trap_pc >= len(tb.words32):
                raise ValueError(
                    "bundle T%d trap_pc=%d (referenced by TCAM/XBAR trap) is outside initialized program range [0, %d)"
                    % (t_tid, tb.trap_pc, len(tb.words32))
                )
        for tid, tb in sorted(bundle.threads.items()):
            if tb.trap_pc != 0 and tb.trap_pc >= len(tb.words32):
                raise ValueError(
                    "bundle T%d trap_pc=%d is outside initialized program range [0, %d)"
                    % (tid, tb.trap_pc, len(tb.words32))
                )

        return launch_strategy

    def _split_inert_ext_write(self, csr_off, csr_val):
        """Split an extension CSR write into `(inert_val, deferred_active_val)` for `start=False`."""
        if csr_off in (EXT2_DMA_CTRL, EXT2_DMA1_CTRL):
            # Withhold start (bit 0), xbar_trig_en (bit 7), and TXN_* trigger bits [11:8]
            inert_val = csr_val & ~(1 | (1 << 7) | 0x0F00)
            return inert_val, (csr_val if csr_val != inert_val else None)
        if csr_off == EXT2_XBAR_CTRL:
            # Withhold active crossbar actions & sw_evt pulses while staged
            return 0, (csr_val if csr_val != 0 else None)
        if csr_off == EXT3_CTRL:
            # Withhold arm (bit 0) AND sw_trig_hit (bit 9) while staged
            inert_val = csr_val & ~((1 << 0) | (1 << 9))
            return inert_val, (csr_val if csr_val != inert_val else None)
        if csr_off == LA_CTRL:
            # Withhold arm (bit 0) and stop (bit 1) while staged
            inert_val = csr_val & ~0x3
            return inert_val, (csr_val if csr_val != inert_val else None)
        if csr_off in (FUZZ_CTRL, DPLL0_CTRL, DPLL1_CTRL, PAIR_CTRL):
            # Withhold enable/arm bit 0 while staged
            inert_val = csr_val & ~1
            return inert_val, (csr_val if csr_val != inert_val else None)
        return csr_val, None

    def load_protocol(
        self,
        bundle,
        start=False,
        clean_state=True,
        verify_profile=False,
        allow_host_spi_override=False,
    ):
        """Load a `ProtocolBundle` or `CompiledProtocol` cleanly onto BRAAVOS v0.2/v0.4.1.

        Safety guarantees:
          1. Prevalidates the ENTIRE bundle (wheel, threads, start_pc/trap_pc, pinsel,
             ext_csr_writes allowlist/bitmasks, DMA ownership, host_service rate, and
             launch_strategy) BEFORE issuing the first SPI write (H1, H3, H11, M13).
          2. M3 hot-reload electrical safety: when `clean_state=True`, keeps the existing
             `CSR_PIN_OD_MASK` clamp active while disconnecting stale `PINSEL[0..13]` routes
             and clearing stale thread/override state; programs replacement `CSR_PIN_OD_MASK`
             ONLY AFTER stale routes are disconnected and BEFORE connecting new outputs.
          3. Zero power-on pin glitch: writes `T_LANECFG` (idle `out`/`oe`) BEFORE `G_PINSEL`.
          4. H11/H12: When `start=False` (or `launch_strategy="lockstep_twins_phase_locked"`),
             stages all peripherals 100% inertly and preserves exact command/write ordering
             in the deferred commit queue until `commit_staged_protocol()` is called.
        """
        start_b = _require_flag(start, "start")
        clean_b = _require_flag(clean_state, "clean_state")
        verify_b = _require_flag(verify_profile, "verify_profile")
        override_b = _require_flag(allow_host_spi_override, "allow_host_spi_override")

        # 0. Prevalidate entire bundle BEFORE any SPI traffic!
        launch_strategy = self._prevalidate_bundle(bundle, allow_host_spi_override=bool(override_b))

        if verify_b:
            self.verify_profile(bundle)

        raw_ext_writes = list(getattr(bundle, "ext_csr_writes", ()) or ())
        od_indices = [i for i, (off, _) in enumerate(raw_ext_writes) if off == CSR_PIN_OD_MASK]
        preapplied_od_idx = None
        if od_indices:
            replacement_od_mask = raw_ext_writes[od_indices[0]][1] & 0xFF
            preapplied_od_idx = od_indices[0]
        elif clean_b:
            replacement_od_mask = 0
        else:
            replacement_od_mask = None

        defer_active = (not start_b) or (launch_strategy == LAUNCH_STRATEGY_LOCKSTEP_TWINS)
        deferred_clc_writes = []
        deferred_tcam_writes = []
        deferred_ext_writes = []
        deferred_all_writes = []
        deferred_groups = set()

        try:
            # 1. Stop all threads & Byte-Engine cleanly while existing CSR_PIN_OD_MASK stays active (M3)
            self.invalidate_cache()
            self.stop_threads(0xF, stop_be=True)

            if clean_b:
                # M3: Disconnect active stale PINSEL[0..13] FIRST while existing CSR_PIN_OD_MASK
                # clamp is still active (on a cold chip all 14 entries are 0 -> 0 PINSEL writes).
                cur_pinsel = self.read_words(CSR_BASE + PINSEL_BASE, NUM_OUT_PINS)
                for pin_i, cur_val in enumerate(cur_pinsel):
                    if cur_val != 0:
                        self.write_reg(CSR_BASE + PINSEL_BASE + pin_i, 0)

                # Two-step TCAM disable then stat clear (with stale routes already disconnected)
                self.configure_tcam_ctrl(en=False, clr_ovr=True, clr_stat=False)
                self.configure_tcam_ctrl(en=False, clr_ovr=True, clr_stat=True)

                # Abort any active/armed/held DMA channels and disable fuzzer/Ext3/Pair/XBAR/DPLL/CLCs/TCAM rules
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
                # Clear stale T_LANECFG on unused threads so no stale out/oe persists
                for tid_i in range(NUM_THREADS):
                    if tid_i not in bundle.threads:
                        self.write_reg(self._tcsr(tid_i, T_LANECFG), 0)
            else:
                # Two-step TCAM disable then stat clear
                self.configure_tcam_ctrl(en=False, clr_ovr=True, clr_stat=False)
                self.configure_tcam_ctrl(en=False, clr_ovr=True, clr_stat=True)

            # M3: Program replacement CSR_PIN_OD_MASK AFTER stale routes & thread state are cleared
            # and strictly BEFORE connecting new PINSEL outputs!
            if replacement_od_mask is not None:
                self.set_pin_od_mask(replacement_od_mask)

            # 2. Configure TDM wheel
            if launch_strategy == LAUNCH_STRATEGY_LOCKSTEP_TWINS:
                # H11: Keep wheel disabled (wheel_en=0) until phase-locked commit resets wheel_idx=0
                tdm_cfg_en, w0, w1 = pack_wheel(bundle.wheel)
                self.write_words(CSR_BASE + TDM_WHEEL0, (w0, w1))
                self.write_reg(CSR_BASE + TDM_CFG, tdm_cfg_en & ~(1 << 3))
            else:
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

            # 4. Enable output crossbar pins AFTER replacement CSR_PIN_OD_MASK and T_LANECFG are latched!
            self.configure_pinsel(bundle.pinsel)

            # 5. Load Byte-Engine image into SRAM #3 if present
            if bundle.be_words:
                self.reset_byte_engine()
                self.load_byte_engine(bundle.be_words, origin=0)

            # 6. Configure CRC units, Pin-CLCs, and Wildcard TCAM rules
            for crc_idx, cfg, poly, init in bundle.crcs:
                self.configure_crc(crc_idx, cfg, poly, init)
            for idx, lut, in_cfg, cfg in bundle.clcs:
                if not defer_active:
                    self.configure_clc(idx, lut, in_cfg, cfg)
                else:
                    # Stage LUT/inputs inertly (cfg=0 -> no live IRQ/trap/edge events before commit)
                    self.configure_clc(idx, lut, in_cfg, 0)
                    if cfg != 0:
                        w_pair = (CSR_BASE + CLC_BASE + idx * CLC_STRIDE + 2, cfg)
                        deferred_clc_writes.append(w_pair)
                        deferred_all_writes.append(w_pair)
            for rule, val, mask, act in bundle.tcam_rules:
                self.configure_tcam_rule(rule, val, mask, act)
            if bundle.tcam_ctrl is not None:
                if not defer_active:
                    self.write_reg(CSR_BASE + TCAM_CTRL, bundle.tcam_ctrl)
                else:
                    # Strictly withhold TCAM enable bit 0 while staged
                    inert_tcam = bundle.tcam_ctrl & ~1
                    if inert_tcam != 0:
                        self.write_reg(CSR_BASE + TCAM_CTRL, inert_tcam)
                    if bundle.tcam_ctrl & 1:
                        w_pair = (CSR_BASE + TCAM_CTRL, bundle.tcam_ctrl)
                        deferred_tcam_writes.append(w_pair)
                        deferred_all_writes.append(w_pair)

            # 6b. Configure Wave 5 / Wave 7 / v0.4.1 extension CSRs preserving exact write order (H12)
            for idx, (csr_off, csr_val) in enumerate(raw_ext_writes):
                if idx == preapplied_od_idx:
                    # Already programmed in M3-safe position before PINSEL
                    continue
                if not defer_active:
                    self.write_reg(CSR_BASE + csr_off, csr_val)
                else:
                    grp = _EXT_PERIPH_GROUPS.get(csr_off, csr_off)
                    if grp in deferred_groups:
                        # H12: Peripheral already has a deferred active command; preserve exact order!
                        w_pair = (CSR_BASE + csr_off, csr_val)
                        deferred_ext_writes.append(w_pair)
                        deferred_all_writes.append(w_pair)
                    else:
                        inert_val, active_val = self._split_inert_ext_write(csr_off, csr_val)
                        self.write_reg(CSR_BASE + csr_off, inert_val)
                        if active_val is not None:
                            deferred_groups.add(grp)
                            w_pair = (CSR_BASE + csr_off, active_val)
                            deferred_ext_writes.append(w_pair)
                            deferred_all_writes.append(w_pair)

            # 7. Launch or stage commit plan according to launch_strategy (H11)
            mask = int(bundle.thread_mask) & 0xF
            start_be = bool(bundle.be_words)
            if launch_strategy == LAUNCH_STRATEGY_LOCKSTEP_TWINS:
                self.stage_commit_plan(
                    commit_writes=deferred_all_writes,
                    start_mask=mask,
                    start_be=start_be,
                    launch_strategy=LAUNCH_STRATEGY_LOCKSTEP_TWINS,
                    wheel=bundle.wheel,
                    clc_writes=deferred_clc_writes,
                    tcam_writes=deferred_tcam_writes,
                    ext_writes=deferred_ext_writes,
                    reset_timer=True,
                )
                if start_b:
                    self.commit_staged_protocol()
            else:
                if start_b:
                    self.start_threads(mask, start_be=start_be)
                else:
                    self.stage_commit_plan(
                        commit_writes=deferred_all_writes,
                        start_mask=mask,
                        start_be=start_be,
                        launch_strategy=LAUNCH_STRATEGY_STANDARD,
                        wheel=bundle.wheel,
                        clc_writes=deferred_clc_writes,
                        tcam_writes=deferred_tcam_writes,
                        ext_writes=deferred_ext_writes,
                        reset_timer=False,
                    )
        except Exception:
            if self._staged_state != "failed":
                self.invalidate_cache()
            raise

    def commit_staged_protocol(self):
        """Activate a bundle previously staged with `load_protocol(bundle, start=False)` (H11, H12, L13).

        Supports both `"standard"` and `"lockstep_twins_phase_locked"` launch strategies.
        If a transport exception occurs mid-commit, marks staged state as `"failed"` and
        clears the queue so a retry cannot silently replay already-executed pulses (L13).
        """
        if self._staged_state == "failed":
            raise RuntimeError(
                "Staged commit previously failed mid-execution (%s); "
                "quiesce hardware and call recover_failed_commit() / invalidate_cache() or reload before committing"
                % (self._staged_fail_error,)
            )
        if self._staged_state != "staged":
            return

        strategy = self._staged_launch_strategy
        wheel = self._staged_wheel
        clc_writes = list(self._staged_clc_writes)
        tcam_writes = list(self._staged_tcam_writes)
        ext_writes = list(self._staged_ext_writes)
        commit_writes = list(self._staged_commit_writes)
        mask = self._staged_start_mask
        start_be = self._staged_start_be
        reset_timer = self._staged_reset_timer

        # Clear queues BEFORE issuing SPI writes so no retry can replay already-executed commands
        self._staged_clc_writes = []
        self._staged_tcam_writes = []
        self._staged_ext_writes = []
        self._staged_commit_writes = []
        self._staged_start_mask = 0
        self._staged_start_be = False
        self._staged_reset_timer = False
        self._staged_wheel = None

        try:
            if strategy == LAUNCH_STRATEGY_LOCKSTEP_TWINS:
                # H11: Exact phase-locked Lockstep Twins launch sequence:
                #   TDM_CFG(en=0) -> G_CTRL(start both twins) -> CLC/TCAM/LA arm -> TDM_CFG(en=1)
                tdm_cfg_en, _, _ = pack_wheel(wheel)
                tdm_cfg_dis = tdm_cfg_en & ~(1 << 3)
                self.write_reg(CSR_BASE + TDM_CFG, tdm_cfg_dis)
                self.start_threads(mask, start_be=start_be, reset_timer=reset_timer)
                self.clear_clc_latched(0xF)
                for addr, val in clc_writes:
                    self.write_reg(addr, val)
                for addr, val in tcam_writes:
                    self.write_reg(addr, val)
                for addr, val in ext_writes:
                    self.write_reg(addr, val)
                self.write_reg(CSR_BASE + TDM_CFG, tdm_cfg_en)
            else:
                for addr, val in commit_writes:
                    self.write_reg(addr, val)
                if mask or start_be:
                    self.start_threads(mask, start_be=start_be, reset_timer=reset_timer)
        except Exception as exc:
            self._staged_state = "failed"
            self._staged_fail_error = "%s: %s" % (type(exc).__name__, exc)
            raise

        self._staged_state = "committed"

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
