#!/usr/bin/env python3
"""Cryptographically verifiable public drand blind protocol draw.

Procedure:
  1. Compute SHA-256 pre-commitment hash of `catalog.json` FIRST.
  2. Fetch live public randomness beacon from `https://api.drand.sh/public/latest`
     (League of Entropy default mainnet chain) and record exact `round`,
     `randomness`, and BLS `signature`.
  3. Combine pre-commitment and beacon randomness via:
         seed_hex = sha256(f"{catalog_sha256}:{randomness}")
  4. Deterministically sample 5 unique protocols from the 24-protocol catalog
     using unbiased rejection sampling on `sha256(f"{seed_hex}:{step}")[:4]`.
  5. Persist immutable receipt to `draw_receipt.json`. Refuses to overwrite an
     existing receipt (no re-rolling).

Run `--verify` to re-verify `draw_receipt.json` against `catalog.json` and the
public drand archive endpoint `https://api.drand.sh/public/<round>`.
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import sys
import urllib.request
from typing import Any, Dict, List, Tuple

PACK_DIR = Path(__file__).resolve().parent
CATALOG_PATH = PACK_DIR / "catalog.json"
RECEIPT_PATH = PACK_DIR / "draw_receipt.json"
DRAND_LATEST_URL = "https://api.drand.sh/public/latest"
DRAND_INFO_URL = "https://api.drand.sh/info"
DRAND_ROUND_URL_TMPL = "https://api.drand.sh/public/{round}"
DRAW_COUNT = 5


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def fetch_json(url: str, timeout: int = 15) -> Dict[str, Any]:
    req = urllib.request.Request(
        url,
        headers={"User-Agent": "braavos-drand-blind-verif/1.0", "Accept": "application/json"},
    )
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def deterministic_sample_indices(
    catalog_sha256: str,
    randomness: str,
    n_items: int,
    k: int,
) -> Tuple[str, List[int], List[Dict[str, Any]]]:
    """Deterministically sample `k` unique indices from `range(n_items)` without bias."""
    seed_input = f"{catalog_sha256}:{randomness}"
    seed_hex = hashlib.sha256(seed_input.encode("utf-8")).hexdigest()

    pool = list(range(n_items))
    drawn: List[int] = []
    trace: List[Dict[str, Any]] = []
    step = 0
    while len(drawn) < k:
        digest = hashlib.sha256(f"{seed_hex}:{step}".encode("utf-8")).digest()
        u32 = int.from_bytes(digest[:4], "big")
        pool_len = len(pool)
        limit = (1 << 32) - ((1 << 32) % pool_len)
        accepted = u32 < limit
        entry: Dict[str, Any] = {
            "step": step,
            "u32": u32,
            "pool_len": pool_len,
            "accepted": accepted,
        }
        step += 1
        if not accepted:
            trace.append(entry)
            continue
        pick = u32 % pool_len
        chosen_idx = pool.pop(pick)
        entry["pool_pos"] = pick
        entry["chosen_catalog_index"] = chosen_idx
        trace.append(entry)
        drawn.append(chosen_idx)
    return seed_hex, drawn, trace


def perform_draw() -> Dict[str, Any]:
    if RECEIPT_PATH.exists():
        raise SystemExit(
            f"ERROR: {RECEIPT_PATH} already exists. Re-rolling is forbidden! "
            f"Run with --verify to audit the existing draw."
        )

    # Step 1: Pre-commitment hash BEFORE contacting drand
    catalog_sha256 = sha256_file(CATALOG_PATH)
    catalog = json.loads(CATALOG_PATH.read_text(encoding="utf-8"))
    protocols = catalog["protocols"]
    if len(protocols) != 24:
        raise SystemExit(f"ERROR: Expected 24 protocols in catalog.json, found {len(protocols)}")

    # Step 2: Fetch live public drand beacon
    chain_info = fetch_json(DRAND_INFO_URL)
    beacon = fetch_json(DRAND_LATEST_URL)
    drand_round = int(beacon["round"])
    randomness = str(beacon["randomness"])
    signature = str(beacon["signature"])
    previous_signature = beacon.get("previous_signature")

    # Step 3 & 4: Deterministic sampling
    seed_hex, drawn_indices, trace = deterministic_sample_indices(
        catalog_sha256, randomness, len(protocols), DRAW_COUNT
    )
    drawn_protocols = [
        {
            "draw_order": i + 1,
            "catalog_index": idx,
            "id": protocols[idx]["id"],
            "name": protocols[idx]["name"],
            "standard": protocols[idx]["standard"],
            "bitrate_bps": protocols[idx]["bitrate_bps"],
            "line_coding": protocols[idx]["line_coding"],
        }
        for i, idx in enumerate(drawn_indices)
    ]

    verify_url = DRAND_ROUND_URL_TMPL.format(round=drand_round)
    receipt = {
        "schema_version": "1.0",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "catalog_file": "catalog.json",
        "catalog_protocol_count": len(protocols),
        "catalog_sha256": catalog_sha256,
        "drand": {
            "endpoint": DRAND_LATEST_URL,
            "verify_url": verify_url,
            "verify_curl": f"curl -sS {verify_url}",
            "chain_hash": chain_info.get("hash"),
            "public_key": chain_info.get("public_key"),
            "scheme_id": chain_info.get("schemeID"),
            "round": drand_round,
            "randomness": randomness,
            "signature": signature,
            "previous_signature": previous_signature,
        },
        "sampling": {
            "seed_formula": "sha256(catalog_sha256 + ':' + drand.randomness)",
            "seed_sha256": seed_hex,
            "algorithm": "unbiased_rejection_sampling_u32_be(sha256(seed_sha256 + ':' + step)[:4])",
            "draw_count": DRAW_COUNT,
            "drawn_indices": drawn_indices,
            "trace": trace,
        },
        "drawn_protocols": drawn_protocols,
    }

    RECEIPT_PATH.write_text(json.dumps(receipt, indent=2) + "\n", encoding="utf-8")
    return receipt


def verify_draw(online: bool = True) -> None:
    if not RECEIPT_PATH.exists():
        raise SystemExit(f"ERROR: {RECEIPT_PATH} does not exist.")
    receipt = json.loads(RECEIPT_PATH.read_text(encoding="utf-8"))
    catalog_sha256 = sha256_file(CATALOG_PATH)
    assert catalog_sha256 == receipt["catalog_sha256"], (
        f"Catalog SHA-256 mismatch: disk={catalog_sha256} vs receipt={receipt['catalog_sha256']}"
    )
    catalog = json.loads(CATALOG_PATH.read_text(encoding="utf-8"))
    protocols = catalog["protocols"]

    drand_info = receipt["drand"]
    drand_round = int(drand_info["round"])
    randomness = str(drand_info["randomness"])
    signature = str(drand_info["signature"])

    if online:
        live = fetch_json(DRAND_ROUND_URL_TMPL.format(round=drand_round))
        assert int(live["round"]) == drand_round
        assert str(live["randomness"]) == randomness, "drand randomness mismatch!"
        assert str(live["signature"]) == signature, "drand BLS signature mismatch!"

    seed_hex, drawn_indices, _ = deterministic_sample_indices(
        catalog_sha256, randomness, len(protocols), int(receipt["sampling"]["draw_count"])
    )
    assert seed_hex == receipt["sampling"]["seed_sha256"], "Seed SHA-256 mismatch!"
    assert drawn_indices == receipt["sampling"]["drawn_indices"], "Drawn indices mismatch!"
    drawn_ids = [protocols[i]["id"] for i in drawn_indices]
    receipt_ids = [p["id"] for p in receipt["drawn_protocols"]]
    assert drawn_ids == receipt_ids, "Drawn protocol IDs mismatch!"
    print(f"VERIFIED OK: round={drand_round}, catalog_sha256={catalog_sha256[:16]}..., drawn={drawn_ids}")


def main() -> int:
    ap = argparse.ArgumentParser(description="Cryptographic drand blind protocol draw")
    ap.add_argument("--verify", action="store_true", help="Verify existing draw_receipt.json")
    ap.add_argument("--offline", action="store_true", help="Skip live drand HTTP fetch during --verify")
    args = ap.parse_args()

    if args.verify:
        verify_draw(online=not args.offline)
        return 0

    receipt = perform_draw()
    print(f"Catalog SHA-256 : {receipt['catalog_sha256']}")
    print(f"drand round     : {receipt['drand']['round']}")
    print(f"drand randomness: {receipt['drand']['randomness']}")
    print(f"Verify command  : {receipt['drand']['verify_curl']}")
    print("Drawn 5 protocols:")
    for p in receipt["drawn_protocols"]:
        print(f"  {p['draw_order']}. [{p['catalog_index']:2d}] {p['id']} — {p['name']} ({p['standard']})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
