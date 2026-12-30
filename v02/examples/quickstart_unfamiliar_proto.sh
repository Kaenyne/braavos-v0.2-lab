#!/usr/bin/env bash
# BRAAVOS v0.4.1 — 2-Minute Unfamiliar Protocol Quickstart
# Compiles arm_swd.bproto with v0.4 RTC admission into a SHA-256-hashed JSON image,
# verifies lossless JSON round-trip, loads THAT EXACT image into live RTL iverilog
# simulation, and verifies external wire traces with unmodified sigrok-cli positive
# and --spoil negative controls.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"

TMP_DIR="$(mktemp -d "${TMPDIR:-/tmp}/braavos_quickstart.XXXXXX")"
cleanup() {
    rm -rf "${TMP_DIR}"
}
trap cleanup EXIT

IMG_JSON="${TMP_DIR}/arm_swd_compiled.json"
USER_OUT="${1:-}"
if [[ -n "${USER_OUT}" ]]; then
    OUT_JSON="${USER_OUT}"
else
    OUT_JSON="${TMP_DIR}/quickstart_results.json"
fi

cd "${REPO_ROOT}"

echo "==> [1/3] Verify RTL tree parity (v02/rtl/ == src/) and compute RTL fingerprint"
echo "    Proves: active RTL sources in v02/rtl/ and src/ are byte-identical before simulation."
python3 - <<'PY'
import hashlib, pathlib, subprocess

root = pathlib.Path(".")
v02_rtl = sorted((root / "v02" / "rtl").glob("*.v")) + sorted((root / "v02" / "rtl").glob("*.vh"))
h = hashlib.sha256()
checked = 0
for p in v02_rtl:
    src_p = root / "src" / p.name
    if src_p.exists():
        b1 = p.read_bytes()
        b2 = src_p.read_bytes()
        if b1 != b2:
            raise SystemExit(f"ERROR: RTL parity mismatch between {p} and {src_p}!")
        h.update(p.name.encode("utf-8") + b"\0" + b1)
        checked += 1
git_head = "unknown"
try:
    git_head = subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], text=True).strip()
except Exception:
    pass
print(f"OK: {checked} shared RTL files byte-identical between v02/rtl/ and src/ (HEAD={git_head}, rtl_sha256={h.hexdigest()[:16]}...)")
PY

echo
echo "==> [2/3] Compile v02/compiler/examples/arm_swd.bproto (--hw-rev v0.4 --rtc --json)"
echo "    Proves: frontend syntax/singleton checks, VLIW schedule, static safety, v0.4 RTC admission,"
echo "            atomic JSON emission, and lossless serialize/deserialize round-trip."
python3 -m v02.compiler.cli v02/compiler/examples/arm_swd.bproto \
    --hw-rev v0.4 \
    --rtc \
    --json "${IMG_JSON}" \
    --report

IMG_SHA256="$(python3 - "${IMG_JSON}" <<'PY'
import hashlib, json, pathlib, sys
from v02.compiler.backend import CompiledProtocol

img_path = pathlib.Path(sys.argv[1])
raw_bytes = img_path.read_bytes()
digest = hashlib.sha256(raw_bytes).hexdigest()

loaded = CompiledProtocol.load_json(str(img_path))
rt = CompiledProtocol.deserialize(loaded.serialize())
rt_json = CompiledProtocol.from_json(loaded.to_json())

assert rt.wheel == loaded.wheel, "round-trip wheel mismatch"
assert rt.csr_writes == loaded.csr_writes, "round-trip csr_writes mismatch"
assert rt.timing_reports == loaded.timing_reports, "round-trip timing_reports mismatch"
assert rt.metadata == loaded.metadata, "round-trip metadata mismatch"
assert rt_json.threads[0].words32 == loaded.threads[0].words32, "round-trip words32 mismatch"
assert rt_json.metadata == loaded.metadata, "from_json(to_json()) metadata mismatch"

payload = json.loads(raw_bytes.decode("utf-8"))
checked = payload.get("checked_properties", {})
rtc = payload.get("rtc_admission") or payload.get("metadata", {}).get("rtc_admission") or {}
print(f"IMG_SHA256={digest}")
print(f"OK: Compiled image SHA-256 : {digest}", file=sys.stderr)
print(f"OK: checked_properties     : {json.dumps(checked, sort_keys=True)}", file=sys.stderr)
print(f"OK: rtc_admission          : admitted={rtc.get('admitted')} hw_rev={rtc.get('hw_rev')}", file=sys.stderr)
print("OK: JSON round-trip        : deserialize(serialize()) and from_json(to_json()) exact match", file=sys.stderr)
PY
)"
IMG_SHA256="${IMG_SHA256#IMG_SHA256=}"

echo
echo "==> [3/3] Load EXACT Step-2 Image (SHA-256 verified) -> Live RTL Sim -> Unmodified sigrok-cli + --spoil"
echo "    Proves: the exact hashed JSON image from Step 2 executes cleanly on live RTL (0 OD viols,"
echo "            0 bus contention), decodes as valid ARM SWD DPIDR 0x2BA01477 in unmodified sigrok-cli,"
echo "            and a 1-bit wire corruption (--spoil negative control) is reliably rejected."
python3 - "${IMG_JSON}" "${IMG_SHA256}" "${OUT_JSON}" "${TMP_DIR}" <<'PY'
import hashlib, json, pathlib, subprocess, sys

repo = pathlib.Path(".").resolve()
pack_dir = repo / "v02" / "verif" / "sigrok_50_pack"
for p in (str(repo), str(pack_dir), str(repo / "v02" / "verif"), str(repo / "v02" / "sw")):
    if p not in sys.path:
        sys.path.insert(0, p)

from v02.compiler.backend import CompiledProtocol
import catalog_50 as CAT
import test_sigrok_50_pack as S50

img_path = pathlib.Path(sys.argv[1])
expected_sha256 = sys.argv[2]
out_json = pathlib.Path(sys.argv[3])
work_dir = pathlib.Path(sys.argv[4]) / "rtl_run"
work_dir.mkdir(parents=True, exist_ok=True)

actual_sha256 = hashlib.sha256(img_path.read_bytes()).hexdigest()
if actual_sha256 != expected_sha256:
    raise SystemExit(f"ERROR: Image SHA-256 drift between Step 2 ({expected_sha256}) and Step 3 ({actual_sha256})!")

proto = CompiledProtocol.load_json(str(img_path))
swd_spec = next(p for p in CAT.PROTOCOLS if p.id == "arm_swd_dpidr")

vvp_path = S50.ensure_vvp_compiled(work_dir / "sim_build")
cmd_path = work_dir / "cmds.hex"
trace_path = work_dir / "trace.txt"
S50.build_spi_command_file(cmd_path, proto, swd_spec)

rp = subprocess.run(
    ["vvp", str(vvp_path), f"+CMDS={cmd_path}", f"+TRACE={trace_path}"],
    cwd=work_dir,
    capture_output=True,
    text=True,
    timeout=60,
)
if rp.returncode != 0 or not trace_path.exists():
    raise SystemExit(f"ERROR: live RTL vvp failed (rc={rp.returncode}): {rp.stdout[-400:]} {rp.stderr[-400:]}")

events, summary = S50.parse_trace_file(trace_path)
if summary["od_viol"] != 0:
    raise SystemExit(f"ERROR: Open-drain violations detected: {summary['od_viol']}")
if summary["contention"] != 0:
    raise SystemExit(f"ERROR: Bus contention cycles detected: {summary['contention']}")
if not summary["halted"]:
    raise SystemExit("ERROR: RTL thread did not halt cleanly")

rows = S50.materialize_rows(
    events,
    swd_spec.channels,
    sample_div=swd_spec.sample_div,
    pad_samples=swd_spec.pad_samples,
    source_idx=swd_spec.trace_source_idx,
)
col_names = [c[0] for c in swd_spec.channels]
eff_sr = (S50.SYS_CLK_HZ // swd_spec.sample_div) // swd_spec.scale_factor

csv_pos = work_dir / "arm_swd_pos.csv"
S50.write_sigrok_csv(csv_pos, col_names, rows)
pos_lines = S50.run_sigrok(csv_pos, swd_spec.sigrok_spec, swd_spec.sigrok_annotations, eff_sr)
pos_ok, pos_detail = swd_spec.verify_fn(pos_lines)
if not pos_ok:
    raise SystemExit(f"ERROR: sigrok-cli positive decode failed: {pos_detail}\nlines={pos_lines[:20]}")

# Negative control (--spoil): corrupt a DPIDR data bit on the EXACT captured trace and verify rejection!
spoiled_rows, spoil_desc = swd_spec.spoil_fn(rows, eff_sr)
csv_neg = work_dir / "arm_swd_spoil.csv"
S50.write_sigrok_csv(csv_neg, col_names, spoiled_rows)
neg_lines = S50.run_sigrok(csv_neg, swd_spec.sigrok_spec, swd_spec.sigrok_annotations, eff_sr)
neg_pos_ok, neg_detail = swd_spec.verify_fn(neg_lines)
spoil_pass = not neg_pos_ok
if not spoil_pass:
    raise SystemExit(f"ERROR: --spoil negative control FAILED (decoder still passed spoiled trace!): {neg_lines[:15]}")

result = {
    "source_bproto": "v02/compiler/examples/arm_swd.bproto",
    "compiled_image_sha256": actual_sha256,
    "image_hash_verified_step2_to_step3": True,
    "vliw_words": proto.total_vliw_insns,
    "wheel": list(proto.wheel),
    "checked_properties": proto.metadata.get("checked_properties", {}),
    "rtc_admission": proto.metadata.get("rtc_admission"),
    "rtl_cycles": summary["cycles"],
    "halted": bool(summary["halted"]),
    "open_drain_violations": summary["od_viol"],
    "contention_events": summary["contention"],
    "decoder_tool": "sigrok-cli",
    "decoder_spec": swd_spec.sigrok_spec,
    "positive_control": {"pass": True, "detail": pos_detail, "lines": pos_lines},
    "negative_control_spoil": {
        "pass": True,
        "mutation": spoil_desc,
        "spoiled_accepted": bool(neg_pos_ok),
        "detail": neg_detail,
    },
}
out_json.parent.mkdir(parents=True, exist_ok=True)
out_json.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")

print("Exact-Image End-to-End Verification Summary:")
print(f"  * Source / Image  : v02/compiler/examples/arm_swd.bproto (sha256={actual_sha256[:16]}...)")
print(f"  * Compiled Stats  : {proto.total_vliw_insns} VLIW words, wheel={proto.wheel}, {summary['cycles']} RTL clks")
print(f"  * Safety Checks   : halted={summary['halted']}, od_violations={summary['od_viol']}, contention={summary['contention']}")
print(f"  * Positive Control: PASS — sigrok-cli ({swd_spec.decoder_id}): {pos_detail}")
print(f"  * Negative Control: PASS — --spoil ({spoil_desc}) rejected (spoiled_accepted={neg_pos_ok})")
PY

if [[ -n "${USER_OUT}" ]]; then
    echo "Saved quickstart report to: ${OUT_JSON}"
fi

