#!/usr/bin/env bash
# BRAAVOS v0.4 — 2-Minute Unfamiliar Protocol Quickstart
# Compiles .bproto specifications with v0.4 RTC admission, executes live frozen-RTL
# iverilog simulations, and verifies external wire traces with unmodified sigrok-cli + --spoil controls.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
OUT_JSON="${1:-/tmp/braavos_quickstart.json}"

cd "${REPO_ROOT}"

echo "==> [1/3] Verify frozen v0.4 silicon RTL identity (commit bfd2169)"
if git rev-parse --is-inside-work-tree >/dev/null 2>&1 && git cat-file -e bfd2169^{commit} 2>/dev/null; then
    DIFF_OUT="$(git diff bfd2169 -- src/ v02/rtl/ src/config.json info.yaml)"
    if [[ -n "${DIFF_OUT}" ]]; then
        echo "ERROR: RTL/config differs from frozen v0.4 silicon commit bfd2169!" >&2
        exit 1
    fi
    echo "OK: src/, v02/rtl/, src/config.json, and info.yaml are byte-identical to frozen v0.4 commit bfd2169."
else
    echo "SKIP: git history for bfd2169 not present in this checkout."
fi

echo
echo "==> [2/3] Compile bidirectional ARM SWD .bproto specification (--hw-rev v0.4 --rtc)"
python3 -m v02.compiler.cli v02/compiler/examples/arm_swd.bproto --hw-rev v0.4 --rtc --report

echo
echo "==> [3/3] Compile -> Live Frozen-RTL Sim -> Unmodified sigrok-cli + --spoil"
echo "    Protocols: arm_swd_dpidr (bidirectional 2.5 MHz SWD) & dmx512a_lighting (250 kbaud DMX512-A)"
python3 v02/verif/sigrok_50_pack/test_sigrok_50_pack.py \
    --only arm_swd_dpidr dmx512a_lighting \
    --spoil \
    --workers 2 \
    --out "${OUT_JSON}"

python3 - "${OUT_JSON}" <<'PY'
import json, sys
data = json.load(open(sys.argv[1]))
print("\nDecoded External Traces & Negative Controls:")
for p in data["protocols"]:
    aud = p["payload_bitflip_audit"]
    print(f"  * {p['id']} ({p['name']}, 1x_rt={p['realtime_1x']}, {p['vliw_words']} VLIW words, {p['rtl_cycles']} clks)")
    print(f"      sigrok-cli ({p['decoder_id']}): {p['positive_detail']}")
    print(f"      --spoil control : PASS ({p['spoil_detail'].split('->')[0].strip()})")
    print(f"      bit-flip audit  : {aud['caught']}/{aud['total']} single-bit payload flips caught")
PY
