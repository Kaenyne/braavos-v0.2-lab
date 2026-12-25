# Attribution: Imported from upstream/codex/bus-protocol-checker
# (test/protocol-checker/, Pair 3 standalone SPI & I2C bus protocol checkers).
# Package prefix adapted from `protocols.*` to `checkers.*` for verif_factory.
"""
SPI reference model (edge level), modes 0-3.

Built only from the SPI definition (CPOL / CPHA), not from any RTL, so it can
later act as the "expected behavior" in a cocotb scoreboard.

Definitions used:
  CPOL = clock level while idle (0 = low, 1 = high)
  CPHA = 0: sample on the leading edge, shift on the trailing edge
         (first bit must already be on the line before the first edge)
  CPHA = 1: shift on the leading edge, sample on the trailing edge
  Leading edge  = first clock edge of each bit (idle level -> opposite level)
  Trailing edge = second clock edge of each bit (back to the idle level)

Run this file directly to execute all tests:  python spi_model.py
"""
from dataclasses import dataclass
from typing import List, Optional


# ---------------------------------------------------------------- bit helpers
def to_bits(value: int, nbits: int = 8, msb_first: bool = True) -> List[int]:
    """Bits of `value` in the order they travel on the wire.
    to_bits(0xA5) -> [1, 0, 1, 0, 0, 1, 0, 1]
    """
    if not 0 <= value < 2 ** nbits:
        raise ValueError(f"{value} does not fit in {nbits} bits")
    text = format(value, f"0{nbits}b")      # 0xA5 -> "10100101" (MSB first)
    bits = [int(ch) for ch in text]
    return bits if msb_first else bits[::-1]


def from_bits(bits: List[int], msb_first: bool = True) -> int:
    """Inverse of to_bits: rebuild the number from bits in wire order."""
    if not msb_first:
        bits = bits[::-1]
    return int("".join(str(b) for b in bits), 2)


# ---------------------------------------------------------------- data types
@dataclass
class Edge:
    index: int                # 0 .. 2*nbits-1
    name: str                 # "leading" or "trailing"
    clk: int                  # clock level AFTER this edge
    action: str               # "sample" or "shift"
    mosi: Optional[int]       # MOSI level just after this edge (None = not driven yet)
    miso: Optional[int]       # MISO level just after this edge


@dataclass
class Transfer:
    mode: int
    cpol: int
    cpha: int
    initial_clk: int                  # clock level right after nCS falls
    initial_mosi: Optional[int]       # line levels right after nCS falls
    initial_miso: Optional[int]
    edges: List[Edge]

    def sampled_mosi(self) -> List[int]:
        """Bits the PERIPHERAL captures from MOSI, in order."""
        return [e.mosi for e in self.edges if e.action == "sample"]

    def sampled_miso(self) -> List[int]:
        """Bits the CONTROLLER captures from MISO, in order."""
        return [e.miso for e in self.edges if e.action == "sample"]


# ---------------------------------------------------------------- the model
def spi_transfer(mode: int, mosi_byte: int, miso_byte: int,
                 nbits: int = 8, msb_first: bool = True) -> Transfer:
    """Model one SPI transfer: controller sends mosi_byte, peripheral sends miso_byte."""
    if mode not in (0, 1, 2, 3):
        raise ValueError("mode must be 0, 1, 2 or 3")

    # Mode -> (CPOL, CPHA), straight from the standard table.
    cpol = 1 if mode in (2, 3) else 0
    cpha = 1 if mode in (1, 3) else 0

    mosi_bits = to_bits(mosi_byte, nbits, msb_first)
    miso_bits = to_bits(miso_byte, nbits, msb_first)

    idle = cpol          # clock level when idle
    active = 1 - cpol    # clock level after a leading edge

    # Right after nCS falls: with CPHA=0 the first bit is already on the lines.
    # With CPHA=1 nothing is driven until the first (leading) edge shifts it out.
    if cpha == 0:
        mosi, miso = mosi_bits[0], miso_bits[0]
    else:
        mosi, miso = None, None
    initial_mosi, initial_miso = mosi, miso

    edges: List[Edge] = []
    for i in range(nbits):
        # ---- leading edge
        if cpha == 0:
            action = "sample"                      # lines hold bit i, just read them
        else:
            action = "shift"                       # bit i appears now
            mosi, miso = mosi_bits[i], miso_bits[i]
        edges.append(Edge(2 * i, "leading", active, action, mosi, miso))

        # ---- trailing edge
        if cpha == 0:
            action = "shift"                       # move on to bit i+1
            if i + 1 < nbits:                      # after the last bit there is no next bit
                mosi, miso = mosi_bits[i + 1], miso_bits[i + 1]
        else:
            action = "sample"                      # lines hold bit i, just read them
        edges.append(Edge(2 * i + 1, "trailing", idle, action, mosi, miso))

    return Transfer(mode, cpol, cpha, idle, initial_mosi, initial_miso, edges)


# ---------------------------------------------------------------------- tests
def test_figure_mode0_0xA5_0xBA():
    """Matches Figure 2 of the Analog Devices article (mode 0, 0xA5 / 0xBA)."""
    t = spi_transfer(0, 0xA5, 0xBA)
    assert t.sampled_mosi() == [1, 0, 1, 0, 0, 1, 0, 1]
    assert t.sampled_miso() == [1, 0, 1, 1, 1, 0, 1, 0]


def test_sample_edge_polarity_matches_mode_table():
    """Mode 0/3 sample on a rising edge (clock goes to 1); mode 1/2 on a falling edge."""
    expected_clk_after_sample = {0: 1, 1: 0, 2: 0, 3: 1}
    for mode, level in expected_clk_after_sample.items():
        t = spi_transfer(mode, 0xA5, 0xBA)
        for e in t.edges:
            if e.action == "sample":
                assert e.clk == level, f"mode {mode}: wrong sample edge"
            else:
                assert e.clk == 1 - level, f"mode {mode}: wrong shift edge"


def test_round_trip():
    """Every mode, both bit orders, several word lengths: sampled data == sent data."""
    for mode in range(4):
        for msb_first in (True, False):
            for nbits in (4, 8, 16):
                top = 2 ** nbits - 1
                values = set(range(0, top + 1, max(1, (top + 1) // 256))) | {0, top}
                for a in values:
                    b = top - a
                    t = spi_transfer(mode, a, b, nbits, msb_first)
                    assert from_bits(t.sampled_mosi(), msb_first) == a
                    assert from_bits(t.sampled_miso(), msb_first) == b


def test_clock_idle_level_and_edge_count():
    for mode in range(4):
        for nbits in (1, 8, 16):
            t = spi_transfer(mode, 1, 0, nbits)
            assert t.initial_clk == t.cpol
            assert t.edges[-1].clk == t.cpol          # returns to idle at the end
            assert len(t.edges) == 2 * nbits
            for e in t.edges:                          # clock alternates every edge
                expected = 1 - t.cpol if e.name == "leading" else t.cpol
                assert e.clk == expected


def test_lines_stable_at_sample_edges():
    """Core SPI rule: data never changes on the edge where it is sampled."""
    for mode in range(4):
        t = spi_transfer(mode, 0xA5, 0xBA)
        prev_mosi, prev_miso = t.initial_mosi, t.initial_miso
        for e in t.edges:
            if e.action == "sample":
                assert (e.mosi, e.miso) == (prev_mosi, prev_miso), \
                    f"mode {mode}: line changed at sample edge {e.index}"
            prev_mosi, prev_miso = e.mosi, e.miso


def test_cpha0_first_bit_driven_before_first_edge():
    for mode in (0, 2):
        t = spi_transfer(mode, 0xA5, 0xBA)
        assert t.initial_mosi == 1 and t.initial_miso == 1
    for mode in (1, 3):
        t = spi_transfer(mode, 0xA5, 0xBA)
        assert t.initial_mosi is None and t.initial_miso is None


def test_bad_inputs_rejected():
    for bad in (
        lambda: spi_transfer(4, 0, 0),
        lambda: spi_transfer(0, 256, 0),
        lambda: spi_transfer(0, 0, -1),
    ):
        try:
            bad()
        except ValueError:
            continue
        raise AssertionError("expected ValueError")


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in tests:
        fn()
        print(f"PASS  {fn.__name__}")
    print(f"\nAll {len(tests)} tests passed.")

    # Print the figure's transfer so you can compare it by eye.
    t = spi_transfer(0, 0xA5, 0xBA)
    print("\nMode 0, MOSI=0xA5, MISO=0xBA")
    print(f"{'edge':>4} {'name':<9} {'clk':>3} {'action':<7} {'MOSI':>4} {'MISO':>4}")
    for e in t.edges:
        print(f"{e.index:>4} {e.name:<9} {e.clk:>3} {e.action:<7} {e.mosi!s:>4} {e.miso!s:>4}")
