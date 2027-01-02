"""
Comprehensive hardening regression tests for BRAAVOS v0.4.1 compiler, JSON image
serialization/deserialization, atomic save, deterministic isolation seeding, and CI config.

Covers:
  1. Frontend duplicate singleton & conflicting rate rejection citing BOTH source lines.
  2. Strict CompiledProtocol JSON deserialization validation (schema format/version,
     no bool/float coercion for ints, finite numbers only, wheel/thread/CSR bounds & consistency).
  3. Lossless JSON round-trip preserving exact timing_reports (e.g. uart_fd & eth_10baset_fd
     2 -> 2), warnings, release_profile, checked_properties, rtc_admission, and source_locations.
  4. Atomic save_json() preserving any existing target file intact on serialization/validation error.
  5. Process-independent deterministic sha256 seeding in test_solo_vs_4way_isolation_v0312.py
     across distinct PYTHONHASHSEED values.
"""

from __future__ import annotations

import copy
import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

_COMPILER_DIR = Path(__file__).resolve().parent
_V02_DIR = _COMPILER_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_EXAMPLES_DIR = _COMPILER_DIR / "examples"

for _p in (str(_REPO_ROOT), str(_V02_DIR / "sw"), str(_V02_DIR / "verif")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from v02.compiler.backend import (  # noqa: E402
    CompiledProtocol,
    SCHEMA_FORMAT,
    SCHEMA_VERSION,
    compile_file,
    compile_protocol,
)
from v02.compiler.errors import ParseError  # noqa: E402
from v02.compiler.frontend import parse_bproto  # noqa: E402
from v02.compiler.rtc_admission import analyze_compiled_protocol  # noqa: E402


# =============================================================================
# 1. Frontend Duplicate Singleton & Conflicting Rate Rejection (Both Line Numbers)
# =============================================================================
def test_frontend_rejects_duplicate_clock_with_both_lines() -> None:
    src = "\n".join(
        [
            "protocol DUP_CLK {",       # line 1
            "    clock 60 MHz;",        # line 2
            "    clock 48 MHz;",        # line 3
            "    pins { p0: uio[0] push_pull; }",
            "    thread t0 { halt; }",
            "}",
        ]
    )
    with pytest.raises(ParseError) as exc:
        parse_bproto(src)
    msg = str(exc.value)
    assert "clock" in msg
    assert "line 2" in msg and "line 3" in msg, msg


def test_frontend_rejects_duplicate_wheel_with_both_lines() -> None:
    src = "\n".join(
        [
            "protocol DUP_WHEEL {",     # line 1
            "    clock 60 MHz;",        # line 2
            "    wheel = [0, 1, 2, 3];",  # line 3
            "    pins { p0: uio[0] push_pull; }",  # line 4
            "    wheel = [0, 0, 1, 1];",  # line 5
            "    thread t0 { halt; }",
            "}",
        ]
    )
    with pytest.raises(ParseError) as exc:
        parse_bproto(src)
    msg = str(exc.value)
    assert "wheel" in msg
    assert "line 3" in msg and "line 5" in msg, msg


@pytest.mark.parametrize(
    ("first_decl", "second_decl", "first_line", "second_line"),
    [
        ("bitrate 1 Mbps;", "bitrate 2 Mbps;", 3, 4),
        ("bit_time 1000 ns;", "bit_time 500 ns;", 3, 4),
        ("bitrate 1 Mbps;", "bit_time 500 ns;", 3, 4),
        ("bit_time 1000 ns;", "bitrate 2 Mbps;", 3, 4),
        ("bitrate 1 Mbps;", "bit_time 1000 ns;", 3, 4),
    ],
)
def test_frontend_rejects_duplicate_or_conflicting_rates_with_both_lines(
    first_decl: str,
    second_decl: str,
    first_line: int,
    second_line: int,
) -> None:
    src = "\n".join(
        [
            "protocol DUP_RATE {",      # line 1
            "    clock 60 MHz;",        # line 2
            f"    {first_decl}",        # line 3
            f"    {second_decl}",       # line 4
            "    pins { p0: uio[0] push_pull; }",
            "    thread t0 { halt; }",
            "}",
        ]
    )
    with pytest.raises(ParseError) as exc:
        parse_bproto(src)
    msg = str(exc.value)
    assert f"line {first_line}" in msg and f"line {second_line}" in msg, msg


def test_frontend_rejects_duplicate_thread_and_peripheral_attributes() -> None:
    bad_cases = [
        # Duplicate thread mode
        (
            "\n".join(
                [
                    "protocol P {",
                    "  clock 60 MHz;",
                    "  pins { p0: uio[0] push_pull; }",
                    "  thread t0 [mode=tx,",    # line 4
                    "             mode=rx] {",  # line 5
                    "    halt;",
                    "  }",
                    "}",
                ]
            ),
            4,
            5,
        ),
        # Conflicting bits + tx_bits
        (
            "\n".join(
                [
                    "protocol P {",
                    "  clock 60 MHz;",
                    "  pins { p0: uio[0] push_pull; }",
                    "  thread t0 [bits=8,",       # line 4
                    "             tx_bits=16] {", # line 5
                    "    halt;",
                    "  }",
                    "}",
                ]
            ),
            4,
            5,
        ),
        # Duplicate DPLL unit across bracket & brace
        (
            "\n".join(
                [
                    "protocol P {",
                    "  clock 60 MHz;",
                    "  pins { rx: ui[0] input; }",
                    "  dpll d0 [unit=0] {",  # line 4
                    "    unit = 1;",         # line 5
                    "    pin = rx;",
                    "  }",
                    "  thread t0 { halt; }",
                    "}",
                ]
            ),
            4,
            5,
        ),
        # Duplicate DMA base
        (
            "\n".join(
                [
                    "protocol P {",
                    "  clock 60 MHz;",
                    "  pins { p0: uio[0] push_pull; }",
                    "  dma d0 [ch=0] {",
                    "    thread = t0;",
                    "    dir = sram_to_tx;",
                    "    base = 0;",    # line 7
                    "    base = 16;",   # line 8
                    "    len = 4;",
                    "  }",
                    "  thread t0 { halt; }",
                    "}",
                ]
            ),
            7,
            8,
        ),
        # Duplicate pair_compare
        (
            "\n".join(
                [
                    "protocol P {",
                    "  clock 60 MHz;",
                    "  pins { p0: uio[0] input; }",
                    "  pair_compare { enable = true; }",  # line 4
                    "  pair_compare { enable = false; }", # line 5
                    "  thread t0 { halt; }",
                    "  thread t1 { halt; }",
                    "}",
                ]
            ),
            4,
            5,
        ),
    ]
    for src, l1, l2 in bad_cases:
        with pytest.raises(ParseError) as exc:
            parse_bproto(src)
        msg = str(exc.value)
        assert f"line {l1}" in msg and f"line {l2}" in msg, msg


def test_all_example_bproto_files_compile_cleanly() -> None:
    examples = sorted(_EXAMPLES_DIR.glob("*.bproto"))
    assert len(examples) >= 10
    for path in examples:
        comp = compile_file(str(path))
        assert comp.total_vliw_insns > 0
        reloaded = CompiledProtocol.deserialize(comp.serialize())
        assert reloaded.wheel == comp.wheel
        assert reloaded.csr_writes == comp.csr_writes
        assert reloaded.timing_reports == comp.timing_reports


# =============================================================================
# 2. Strict JSON Deserialization Validation
# =============================================================================
def _base_valid_dict() -> dict:
    comp = compile_file(str(_EXAMPLES_DIR / "uart_fd.bproto"))
    return comp.to_dict()


def test_deserialize_rejects_bad_format_and_version() -> None:
    base = _base_valid_dict()
    assert base["format"] == SCHEMA_FORMAT
    assert base["version"] == SCHEMA_VERSION

    for mutate in (
        lambda d: d.pop("format"),
        lambda d: d.__setitem__("format", "wrong-format"),
        lambda d: d.__setitem__("format", 123),
        lambda d: d.pop("version"),
        lambda d: d.__setitem__("version", 1),
        lambda d: d.__setitem__("version", 3),
        lambda d: d.__setitem__("version", True),
        lambda d: d.__setitem__("version", 2.0),
        lambda d: d.__setitem__("version", "2"),
    ):
        bad = copy.deepcopy(base)
        mutate(bad)
        with pytest.raises(ValueError):
            CompiledProtocol.deserialize(bad)


def test_deserialize_rejects_bad_wheel_floats_bools_and_ranges() -> None:
    base = _base_valid_dict()
    for bad_wheel in (
        [],
        [0, 1, 2, 3, 0, 1, 2, 3, 0],  # len 9 > 8
        [4, 1, 2, 3],                 # thread id 4 out of range 0..3
        [-1, 0, 1, 2],
        [0.9, 1, 2, 3],               # float MUST NOT coerce to 0
        [0.0, 1, 2, 3],               # float MUST NOT coerce to int
        [True, 1, 2, 3],              # bool MUST NOT coerce to int
        ["0", 1, 2, 3],               # str not allowed in wheel
    ):
        bad = copy.deepcopy(base)
        bad["wheel"] = bad_wheel
        with pytest.raises(ValueError):
            CompiledProtocol.deserialize(bad)


def test_deserialize_rejects_nonfinite_numbers_and_bool_as_int() -> None:
    base = _base_valid_dict()

    for bad_clk in (float("nan"), float("inf"), float("-inf"), 0.0, -60e6, True, "60000000"):
        bad = copy.deepcopy(base)
        bad["clock_hz"] = bad_clk
        with pytest.raises(ValueError):
            CompiledProtocol.deserialize(bad)

    # Raw JSON NaN / Infinity tokens must also fail in from_json()
    raw_valid = json.dumps(base)
    raw_nan = raw_valid.replace(f'"clock_hz": {base["clock_hz"]}', '"clock_hz": NaN')
    with pytest.raises(ValueError):
        CompiledProtocol.from_json(raw_nan)

    raw_inf = raw_valid.replace(f'"clock_hz": {base["clock_hz"]}', '"clock_hz": Infinity')
    with pytest.raises(ValueError):
        CompiledProtocol.from_json(raw_inf)

    # Bool as integer inside thread CSR fields
    for field in ("tid", "div", "shift", "lanecfg", "lanein0", "lanein1", "start_pc", "trap_pc"):
        bad = copy.deepcopy(base)
        bad["threads"]["0"][field] = True
        with pytest.raises(ValueError):
            CompiledProtocol.deserialize(bad)


def test_deserialize_rejects_duplicate_normalized_threads_and_csr_mismatch() -> None:
    base = _base_valid_dict()

    # Duplicate normalized thread keys ("0" and "00")
    bad_dup = copy.deepcopy(base)
    bad_dup["threads"]["00"] = copy.deepcopy(bad_dup["threads"]["0"])
    with pytest.raises(ValueError):
        CompiledProtocol.deserialize(bad_dup)

    # Duplicate raw JSON key in threads
    raw_dup_json = json.dumps(base).replace('"threads": {', '"threads": {"0": {}, ', 1)
    with pytest.raises(ValueError):
        CompiledProtocol.from_json(raw_dup_json)

    # Mismatched csr_writes vs typed fields (tamper T_DIV in csr_writes)
    bad_csr = copy.deepcopy(base)
    bad_csr["csr_writes"][0][1] = "0xBEEF"
    with pytest.raises(ValueError, match="csr_writes"):
        CompiledProtocol.deserialize(bad_csr)

    # Bad tuple arity & out-of-range CSR offset
    bad_pinsel = copy.deepcopy(base)
    bad_pinsel["pinsel"] = [[0, 1, 0]]  # 3 elements instead of 4
    with pytest.raises(ValueError):
        CompiledProtocol.deserialize(bad_pinsel)

    bad_off = copy.deepcopy(base)
    bad_off["ext_csr_writes"] = [["0x999", "0x0001"]]
    with pytest.raises(ValueError):
        CompiledProtocol.deserialize(bad_off)


# =============================================================================
# 3. Lossless JSON Round-Trip (Timing Reports + All Metadata)
# =============================================================================
@pytest.mark.parametrize("example_name", ["uart_fd.bproto", "eth_10baset_fd.bproto"])
def test_json_roundtrip_preserves_exact_timing_reports_and_metadata(
    example_name: str,
    tmp_path: Path,
) -> None:
    comp = compile_file(str(_EXAMPLES_DIR / example_name))
    rtc = analyze_compiled_protocol(comp, hw_rev="v0.4")
    comp.metadata["hw_rev"] = "v0.4"
    comp.metadata["rtc_admission"] = rtc.to_dict()
    comp.metadata["release_profile"] = {
        "hw_rev": "v0.4",
        "min_hw_rev_code": 0x0400,
        "chip_id": 0xC402,
        "sys_clk_hz": 60_000_000,
    }
    comp.metadata["warnings"] = ["synthetic audit warning for round-trip test"]

    assert len(comp.timing_reports) == 2, f"Expected 2 timing reports on {example_name}"

    # 1. serialize() -> deserialize()
    rt_dict = CompiledProtocol.deserialize(comp.serialize())
    assert len(rt_dict.timing_reports) == 2
    assert rt_dict.timing_reports == comp.timing_reports

    # 2. save_json() -> load_json()
    img_path = tmp_path / f"{example_name}.json"
    comp.save_json(str(img_path))
    rt_file = CompiledProtocol.load_json(str(img_path))

    assert len(rt_file.timing_reports) == 2
    assert rt_file.timing_reports == comp.timing_reports
    assert rt_file.wheel == comp.wheel
    assert rt_file.csr_writes == comp.csr_writes
    assert rt_file.ext_csr_writes == comp.ext_csr_writes
    assert rt_file.wheel_rationale == comp.wheel_rationale
    assert rt_file.clc_summaries == comp.clc_summaries
    assert rt_file.tcam_summaries == comp.tcam_summaries
    assert rt_file.ext_summaries == comp.ext_summaries
    assert rt_file.metadata["warnings"] == comp.metadata["warnings"]
    assert rt_file.metadata["release_profile"] == comp.metadata["release_profile"]
    assert rt_file.metadata["checked_properties"] == comp.metadata["checked_properties"]
    assert rt_file.metadata["rtc_admission"] == comp.metadata["rtc_admission"]
    assert rt_file.metadata["source_locations"] == comp.metadata["source_locations"]
    assert rt_file.metadata["source_locations"]["filename"] == example_name


# =============================================================================
# 4. Atomic save_json() Preserves Prior File Intact on Error
# =============================================================================
def test_atomic_save_json_preserves_existing_file_on_error(tmp_path: Path) -> None:
    good = compile_file(str(_EXAMPLES_DIR / "arm_swd.bproto"))
    target = tmp_path / "image.json"
    good.save_json(str(target))
    original_bytes = target.read_bytes()

    # Case A: Non-finite float in clock_hz
    bad_nan = copy.deepcopy(good)
    bad_nan.clock_hz = float("nan")
    with pytest.raises(ValueError):
        bad_nan.save_json(str(target))
    assert target.read_bytes() == original_bytes

    # Case B: Out-of-range wheel caught by pre-write validation
    bad_wheel = copy.deepcopy(good)
    bad_wheel.wheel = [4, 1, 2, 3]
    with pytest.raises(ValueError):
        bad_wheel.save_json(str(target))
    assert target.read_bytes() == original_bytes

    # Case C: Non-JSON-serializable object inside metadata
    bad_meta = copy.deepcopy(good)
    bad_meta.metadata["unserializable"] = object()
    with pytest.raises(TypeError):
        bad_meta.save_json(str(target))
    assert target.read_bytes() == original_bytes

    # Ensure no lingering temp files left behind
    leftover = [p.name for p in tmp_path.iterdir() if p.name != target.name]
    assert leftover == [], f"Leftover temporary files after failed atomic save: {leftover}"


# =============================================================================
# 5. Deterministic sha256 Seeding Across PYTHONHASHSEED & CI Workflow Guard
# =============================================================================
def test_isolation_harness_sha256_seeds_stable_across_pythonhashseed() -> None:
    probe_code = "\n".join(
        [
            "import json, sys",
            "sys.path.insert(0, 'v02/verif')",
            "sys.path.insert(0, 'v02/sw')",
            "import test_solo_vs_4way_isolation_v0312 as iso",
            "out = {}",
            "for t in iso.TASK_CATALOG:",
            "    tid = t['id']",
            "    inst = iso.build_task_instance(tid, tid=1, seed=3)",
            "    out[tid] = [",
            "        iso.deterministic_task_seed(tid, 1, 3),",
            "        inst.expected_tx_bytes,",
            "        inst.expected_rx_bytes,",
            "        inst.expected_reply_bytes,",
            "        inst.crc_cfg['expected'] if inst.crc_cfg else None,",
            "    ]",
            "print(json.dumps(out, sort_keys=True))",
        ]
    )
    outputs = []
    for hash_seed in ("0", "1", "42", "999999", "314159265"):
        env = os.environ.copy()
        env["PYTHONHASHSEED"] = hash_seed
        res = subprocess.check_output(
            [sys.executable, "-c", probe_code],
            cwd=str(_REPO_ROOT),
            env=env,
            text=True,
        ).strip()
        outputs.append(res)
    assert len(set(outputs)) == 1, "Task seeds/payloads drifted across PYTHONHASHSEED!"


def test_ci_workflow_honest_signoff_name_and_hardening_tests() -> None:
    wf = (_REPO_ROOT / ".github" / "workflows" / "v02_verify.yaml").read_text(encoding="utf-8")
    assert "Sign-Off Audit Parser Fixture Regression (archived v0.3 CSV)" in wf
    assert "v02/compiler/test_v04_edge_guards.py" in wf
    assert "v02/compiler/test_v041_compiler_hardening.py" in wf


def test_cli_lockstep_twins_roundtrip_and_atomic_failure(tmp_path: Path) -> None:
    from v02.compiler import cli
    from v02.compiler.backend import CompiledProtocol

    bproto = _REPO_ROOT / "v02" / "compiler" / "examples" / "ws2812b.bproto"
    out_json = tmp_path / "ws2812b_twins.json"
    rc = cli.main([str(bproto), "--lockstep-twins", "--no-rtc", "--json", str(out_json)])
    assert rc == 0
    assert out_json.exists()
    loaded = CompiledProtocol.from_json(out_json.read_text(encoding="utf-8"))
    assert loaded.wheel == [0, 1, 0, 1]
    assert sorted(loaded.threads.keys()) == [0, 1]
    assert loaded.metadata.get("lockstep_twins", {}).get("enabled") is True
    assert loaded.metadata.get("release_profile", {}).get("hw_rev") == "v0.4"
    assert len(loaded.timing_reports) == 2
    assert all(r.status == "PASS" and r.d_min == 2 and r.d_max == 2 for r in loaded.timing_reports)
    assert loaded.threads[0].wheel_period == 2 and loaded.threads[0].step_clks == 2
    assert loaded.threads[1].wheel_period == 2 and loaded.threads[1].step_clks == 2
    assert loaded.metadata.get("checked_properties", {}).get("execution_image_sha256")

    # Atomic failure check: invalid multi-thread --lockstep-twins must leave existing JSON intact and leak no .tmp
    multi_bproto = _REPO_ROOT / "v02" / "compiler" / "examples" / "eth_10baset_fd.bproto"
    sentinel = out_json.read_bytes()
    rc_bad = cli.main([str(multi_bproto), "--lockstep-twins", "--no-rtc", "--json", str(out_json)])
    assert rc_bad != 0
    assert out_json.read_bytes() == sentinel
    assert [p.name for p in tmp_path.iterdir()] == [out_json.name]


def test_loader_load_lockstep_twins_package_import() -> None:
    sw_dir = str(_REPO_ROOT / "v02" / "sw")
    saved_sys_path = list(sys.path)
    try:
        sys.path = [p for p in sys.path if os.path.abspath(p or ".") != os.path.abspath(sw_dir)]
        from v02.compiler import compile_file
        from v02.sw.rp2350_loader import BraavosV02Loader, SoftSPI

        writes = []

        def _mock_handler(tx: bytes) -> bytes:
            if tx and tx[0] == 0x02 and len(tx) >= 5:
                writes.append((tx[1] << 8) | tx[2])
            return bytes(len(tx))

        loader = BraavosV02Loader(spi=SoftSPI(handler=_mock_handler))
        bproto = _REPO_ROOT / "v02" / "compiler" / "examples" / "ws2812b.bproto"
        compiled = compile_file(str(bproto), wheel_override=[0, 1, 0, 1])
        info = loader.load_lockstep_twins(compiled, start=False, arm_la=True)
        assert info["wire_count"] == 1
        assert len(info["pin_pairs"]) == 1
        assert info["started"] is False
        assert len(writes) > 0
    finally:
        sys.path = saved_sys_path

