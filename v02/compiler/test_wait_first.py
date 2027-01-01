"""Live RTL regression: ops preceding `pull_wait` or `wait_tx; pull` must commit before stalling."""
import sys
import tempfile
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1]), str(HERE.parent / "sw")]
import v02_defs as D  # noqa: E402
from test_superopt import run_compiled_on_live_rtl  # noqa: E402
from v02.compiler import compile_file  # noqa: E402

PINS = "a: uio[0] push_pull init=0; b: uio[1] push_pull init=hiz; s: uio[3] open_drain init=hiz; c: ui[0] input;"


def _run_before_wait(body: str):
    """Return (rx_fill, oe_mask, driven_high_mask) while stalled on an empty TX FIFO."""
    with tempfile.TemporaryDirectory() as d:
        f = Path(d) / "p.bproto"
        f.write_text(
            "protocol P { clock 60 MHz; pins { %s } "
            "thread t [mode=txrx, bits=8, order=msb] { %s halt; } }" % (PINS, body)
        )
        r = run_compiled_on_live_rtl(
            compile_file(f),
            run_clks=2000,
            read_addrs=[D.thr_csr(0, D.T_TXDATA)],
            trace_mask=0xFF,
        )
    _, level, oe = r["trace"][-1]
    return r["reads"][0][1] & 7, oe, level & oe


@pytest.mark.parametrize("wait", ["pull_wait;", "wait_tx; pull;"])
@pytest.mark.parametrize(
    "before, want",
    [
        ("", (0, 0, 0)),
        ("shift_in c; push;", (1, 0, 0)),
        ("drive a=1;", (0, 1, 1)),
        ("enable_oe b;", (0, 2, 0)),
        ("drive b=1; enable_oe b;", (0, 2, 2)),
        ("drive s=0;", (0, 8, 0)),
    ],
)
def test_ops_before_pull_wait_commit_prior_to_stall(before, want, wait):
    assert _run_before_wait(before + wait) == want


def test_tristate_on_open_drain_rejected():
    from v02.compiler import compile_protocol
    from v02.compiler.errors import PinSafetyError

    src = (
        "protocol P { clock 60 MHz; pins { s: uio[0] open_drain init=hiz; } "
        "thread t [mode=tx, bits=8] { tristate s; drive s=0; halt; } }"
    )
    with pytest.raises(PinSafetyError, match="tristate"):
        compile_protocol(src)
