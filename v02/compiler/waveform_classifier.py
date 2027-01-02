#!/usr/bin/env python3
"""
BRAAVOS v0.4.1 Ambiguity Witness & Sparse-Sampling Waveform Alphabet Classifier.

Given a fixed-length binary waveform alphabet mapping symbol classes (e.g.,
`0`, `1`, `START`, `END`, or custom 2..8-symbol waveforms) to tick templates
(typically 12-16 ticks), this module:

  1. Expands every symbol class across exact alignment (`0`), `+/-max_shift`
     tick window shifts (default `+/-1`), and legal boundary bits (`any`,
     `idle_low`, `idle_high`, or `clamp`).
  2. Performs an exact branch-and-bound d-hitting-set search for the MINIMUM
     subset of tick sample positions guaranteeing pairwise inter-class Hamming
     distance >= `min_distance` (default `3`, guaranteeing single-sample error
     correction across all legal shifts and boundary bits).
  3. When NO feasible sample mask exists, emits a concrete `AmbiguityWitness`
     identifying the exact colliding shifted variants and an explicit received
     word lying at Hamming distance <= 1 from both distinct shifted classes
     (for example, `000000111111` equidistant at distance 1 from shifted
     `000001111111` and `000000011111`), and compiles a fail-closed
     Erasure/Abstention Guard that suppresses speculative replies rather than
     silently accepting a wrong symbol.
  4. Compiles feasible sparse-sampling classifiers directly into cycle-exact
     BRAAVOS v0.4.1 32-bit VLIW programs via `v02_asm` (level-synchronized
     ROBDD with fused `FLOW_JPIN` + `RX_SAMP_L0` + `DLY` bundles and online
     out-of-ball erasure/abstention guard) alongside a declarative `.bproto`
     protocol representation, verifying issue-slot feasibility, the 128-word
     per-thread IMEM budget, and bit-exact symbolic execution across all `2^k`
     sample vectors.
"""

from __future__ import annotations

from dataclasses import dataclass
import itertools
import os
import sys
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

_COMPILER_DIR = os.path.dirname(os.path.abspath(__file__))
_V02_DIR = os.path.dirname(_COMPILER_DIR)
_SPEC_DIR = os.path.join(_V02_DIR, "spec")
_SW_DIR = os.path.join(_V02_DIR, "sw")
for _p in (_SPEC_DIR, _SW_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import isa_spec as S  # noqa: E402
import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402


# Default hardware pin/lane mapping for standalone single-thread classifier
DEFAULT_WAVEFORM_UI_PIN = 0      # ui_in[0] -> src_vec[16] -> thread lane 0
DEFAULT_STROBE_UI_PIN = 1        # ui_in[1] -> src_vec[17] -> thread lane 1
DEFAULT_WHEEL: Tuple[int, ...] = (0, 1, 2, 3)
DEFAULT_SLOTS_PER_TICK = 2       # 2 slots/tick @ 4-slot wheel = 8 clks/tick (7.5 MHz @ 60 MHz)
IMEM_WORD_LIMIT = D.THREAD_CODE  # 128 x 32-bit VLIW words per hardware thread
MAX_THREAD_DIV = 511             # Matches rp2350_loader.MAX_THREAD_DIV supported range (0..511)

VALID_BOUNDARY_MODES = frozenset({"any", "idle_low", "idle_high", "clamp"})


def _require_int(value: Any, name: str, lo: int, hi: Optional[int] = None) -> int:
    """Validate that `value` is a strict integer (rejecting bools/floats) within `[lo, hi]`."""
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{name} must be an integer, got {value!r} ({type(value).__name__})")
    if value < lo or (hi is not None and value > hi):
        bound_str = f"{lo}..{hi}" if hi is not None else f">= {lo}"
        raise ValueError(f"{name} must be in {bound_str}, got {value}")
    return value


def _validate_wheel_slots(wheel: Sequence[int]) -> Tuple[int, ...]:
    """Validate TDM wheel length (`1..8`) and every slot thread ID (`0..3`, strict int)."""
    if isinstance(wheel, (str, bytes)) or not isinstance(wheel, Sequence):
        raise ValueError(f"wheel must be a sequence of thread IDs, got {type(wheel).__name__}")
    if not (1 <= len(wheel) <= D.WHEEL_MAX):
        raise ValueError(f"wheel length must be in 1..{D.WHEEL_MAX}, got {len(wheel)}")
    validated: List[int] = []
    for idx, entry in enumerate(wheel):
        validated.append(_require_int(entry, f"wheel[{idx}]", 0, D.NUM_THREADS - 1))
    return tuple(validated)


def _compute_circular_issue_gaps(wheel: Tuple[int, ...], tid: int) -> Tuple[int, ...]:
    """Compute exact circular clock gaps between consecutive slots of `tid` on `wheel`."""
    tid_slots = [idx for idx, w in enumerate(wheel) if w == tid]
    if not tid_slots:
        raise ValueError(f"Thread {tid} has no slots in wheel {wheel}")
    wheel_len = len(wheel)
    return tuple(
        ((tid_slots[(i + 1) % len(tid_slots)] - tid_slots[i]) % wheel_len) or wheel_len
        for i in range(len(tid_slots))
    )


def _validate_classifier_timing(
    *,
    tid: Any,
    wheel: Sequence[Any],
    t_div: Any,
    slots_per_tick: Any,
) -> Tuple[int, Tuple[int, ...], int, int, Tuple[int, ...], int, int, int]:
    """Validate classifier hardware timing inputs and return derived uniform-step timing."""
    tid_i = _require_int(tid, "tid", 0, D.NUM_THREADS - 1)
    slots_i = _require_int(slots_per_tick, "slots_per_tick", 2)
    div_i = _require_int(t_div, "t_div", 0, MAX_THREAD_DIV)
    wheel_t = _validate_wheel_slots(wheel)
    gaps = _compute_circular_issue_gaps(wheel_t, tid_i)
    if len(set(gaps)) != 1:
        raise ValueError(
            f"Non-uniform circular slot gaps {gaps} for thread {tid_i} on wheel {wheel_t} "
            f"are not supported by the uniform-tick waveform classifier"
        )
    slot_gap = gaps[0]
    step_clks = slot_gap * (1 + div_i)
    clks_per_tick = step_clks * slots_i
    return tid_i, wheel_t, div_i, slots_i, gaps, slot_gap, step_clks, clks_per_tick


def hamming_distance(a: str, b: str) -> int:
    """Exact Hamming distance between two equal-length binary strings."""
    if len(a) != len(b):
        raise ValueError(f"Mismatched bitstring lengths: {len(a)} vs {len(b)}")
    return sum(1 for ca, cb in zip(a, b) if ca != cb)


def bitstring_to_int(word: str) -> int:
    """Convert tick-indexed bitstring (word[t] = tick t) into integer bitmask (bit t = tick t)."""
    val = 0
    for idx, ch in enumerate(word):
        if ch == "1":
            val |= 1 << idx
        elif ch != "0":
            raise ValueError(f"Invalid bit character {ch!r} at tick {idx}")
    return val


def int_to_bitstring(bits: int, length: int) -> str:
    """Convert integer bitmask (bit t = tick t) back into tick-indexed bitstring."""
    return "".join("1" if ((bits >> t) & 1) else "0" for t in range(length))


def project_word(word: str, positions: Sequence[int]) -> str:
    """Project an L-tick word onto ordered sample positions."""
    return "".join(word[p] for p in positions)


def project_bits(bits: int, positions: Sequence[int]) -> int:
    """Project an L-bit integer onto ordered sample positions (index 0 -> MSB of k-bit int)."""
    out = 0
    for p in positions:
        out = (out << 1) | ((bits >> p) & 1)
    return out


def decode_vliw(word: int) -> Dict[str, int]:
    """Unpack a 32-bit BRAAVOS v0.2/v0.4.1 VLIW instruction word (inverse of `isa_spec.encode_vliw`)."""
    return {
        "tx": (word >> 28) & 0xF,
        "rx": (word >> 25) & 0x7,
        "oe": (word >> 22) & 0x7,
        "ss": (word >> 19) & 0x7,
        "crc": (word >> 17) & 0x3,
        "flow": (word >> 13) & 0xF,
        "dly": (word >> 10) & 0x7,
        "imm": word & 0x3FF,
    }


@dataclass(frozen=True)
class WaveformAlphabet:
    """Fixed-length binary waveform alphabet with shift and boundary semantics."""

    name: str
    symbols: Tuple[Tuple[str, str], ...]
    max_shift: int = 1
    boundary_mode: str = "any"
    min_distance: int = 3

    def __post_init__(self) -> None:
        if not self.name or not isinstance(self.name, str):
            raise ValueError("Alphabet name must be a non-empty string")
        if len(self.symbols) < 2:
            raise ValueError(f"Alphabet {self.name!r} must have at least 2 symbols")
        _require_int(self.max_shift, "max_shift", 0)
        if self.boundary_mode not in VALID_BOUNDARY_MODES:
            raise ValueError(
                f"Invalid boundary_mode {self.boundary_mode!r}; expected one of {sorted(VALID_BOUNDARY_MODES)}"
            )
        _require_int(self.min_distance, "min_distance", 1)

        seen_names = set()
        expected_len: Optional[int] = None
        for sym_name, template in self.symbols:
            if not sym_name or not isinstance(sym_name, str):
                raise ValueError(f"Invalid symbol name {sym_name!r}")
            if sym_name in seen_names:
                raise ValueError(f"Duplicate symbol name {sym_name!r} in alphabet {self.name!r}")
            seen_names.add(sym_name)
            if not isinstance(template, str) or len(template) < 3:
                raise ValueError(f"Symbol {sym_name!r} template must be a binary string of length >= 3")
            if any(ch not in ("0", "1") for ch in template):
                raise ValueError(f"Symbol {sym_name!r} template contains non-binary characters: {template!r}")
            if expected_len is None:
                expected_len = len(template)
            elif len(template) != expected_len:
                raise ValueError(
                    f"Inconsistent template length for {sym_name!r}: {len(template)} != {expected_len}"
                )
        if expected_len is not None and self.max_shift >= expected_len:
            raise ValueError(f"max_shift ({self.max_shift}) must be < tick_count ({expected_len})")

    @classmethod
    def from_dict(
        cls,
        name: str,
        symbols: Mapping[str, str],
        *,
        max_shift: int = 1,
        boundary_mode: str = "any",
        min_distance: int = 3,
    ) -> "WaveformAlphabet":
        return cls(
            name=name,
            symbols=tuple((str(k), str(v)) for k, v in symbols.items()),
            max_shift=max_shift,
            boundary_mode=boundary_mode,
            min_distance=min_distance,
        )

    @property
    def tick_count(self) -> int:
        return len(self.symbols[0][1])

    @property
    def num_classes(self) -> int:
        return len(self.symbols)

    @property
    def class_names(self) -> Tuple[str, ...]:
        return tuple(name for name, _ in self.symbols)

    @property
    def templates(self) -> Tuple[str, ...]:
        return tuple(tmpl for _, tmpl in self.symbols)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "tick_count": self.tick_count,
            "num_classes": self.num_classes,
            "max_shift": self.max_shift,
            "boundary_mode": self.boundary_mode,
            "min_distance": self.min_distance,
            "symbols": {k: v for k, v in self.symbols},
        }


@dataclass(frozen=True)
class ShiftedWord:
    """One concrete legal L-tick wire word produced by shifting a symbol template."""

    class_idx: int
    symbol_name: str
    template: str
    shift: int
    left_boundary: Optional[str]
    right_boundary: Optional[str]
    word: str
    bits: int

    def to_dict(self) -> Dict[str, Any]:
        return {
            "class_idx": self.class_idx,
            "symbol_name": self.symbol_name,
            "template": self.template,
            "shift": self.shift,
            "left_boundary": self.left_boundary,
            "right_boundary": self.right_boundary,
            "word": self.word,
        }


@dataclass(frozen=True)
class AmbiguityWitness:
    """Concrete proof that no sample mask can guarantee SEC separation across shifts."""

    class_a: str
    class_a_idx: int
    class_b: str
    class_b_idx: int
    variant_a: ShiftedWord
    variant_b: ShiftedWord
    hamming_distance: int
    diff_positions: Tuple[int, ...]
    witness_word: str
    dist_to_a: int
    dist_to_b: int
    reason: str

    def to_dict(self) -> Dict[str, Any]:
        return {
            "class_a": self.class_a,
            "class_a_idx": self.class_a_idx,
            "class_b": self.class_b,
            "class_b_idx": self.class_b_idx,
            "variant_a": self.variant_a.to_dict(),
            "variant_b": self.variant_b.to_dict(),
            "hamming_distance": self.hamming_distance,
            "diff_positions": list(self.diff_positions),
            "witness_word": self.witness_word,
            "dist_to_a": self.dist_to_a,
            "dist_to_b": self.dist_to_b,
            "reason": self.reason,
        }


@dataclass(frozen=True)
class SampleMaskSolution:
    """Result of exact minimal sample-mask synthesis or ambiguity-witness refutation."""

    feasible: bool
    positions: Tuple[int, ...]
    sample_count: int
    achieved_min_distance: int
    class_codewords: Dict[str, Tuple[str, ...]]
    truth_table: Tuple[Optional[int], ...]
    covered_vectors: int
    erasure_vectors: int
    witness: Optional[AmbiguityWitness]
    search_nodes_visited: int

    def to_dict(self) -> Dict[str, Any]:
        return {
            "feasible": self.feasible,
            "positions": list(self.positions),
            "sample_count": self.sample_count,
            "achieved_min_distance": self.achieved_min_distance,
            "class_codewords": {k: list(v) for k, v in self.class_codewords.items()},
            "covered_vectors": self.covered_vectors,
            "erasure_vectors": self.erasure_vectors,
            "witness": self.witness.to_dict() if self.witness is not None else None,
            "search_nodes_visited": self.search_nodes_visited,
        }


@dataclass(frozen=True)
class BudgetCheck:
    """Static BRAAVOS v0.4.1 IMEM, TDM wheel, issue-slot, and symbolic verification report."""

    imem_words: int
    imem_limit: int
    imem_feasible: bool
    wheel: Tuple[int, ...]
    t_div: int
    slots_per_tick: int
    clks_per_tick: int
    max_issue_slots_per_step: int
    issue_slot_feasible: bool
    peak_decision_slots: int
    symbolic_verified: bool

    def to_dict(self) -> Dict[str, Any]:
        return {
            "imem_words": self.imem_words,
            "imem_limit": self.imem_limit,
            "imem_feasible": self.imem_feasible,
            "wheel": list(self.wheel),
            "t_div": self.t_div,
            "slots_per_tick": self.slots_per_tick,
            "clks_per_tick": self.clks_per_tick,
            "max_issue_slots_per_step": self.max_issue_slots_per_step,
            "issue_slot_feasible": self.issue_slot_feasible,
            "peak_decision_slots": self.peak_decision_slots,
            "symbolic_verified": self.symbolic_verified,
        }


@dataclass
class CompiledWaveformClassifier:
    """Compiled BRAAVOS v0.4.1 VLIW waveform classifier or erasure/abstention guard."""

    alphabet: WaveformAlphabet
    solution: SampleMaskSolution
    mode: str  # "SPARSE_SEC_CLASSIFIER" or "ERASURE_ABSTENTION_GUARD"
    tid: int
    vliw_words: Tuple[int, ...]
    words_u16: Tuple[int, ...]
    labels: Dict[str, int]
    asm_listing: str
    bproto_source: str
    bproto_compiled_words: Optional[int]
    budget: BudgetCheck
    csr_init_ops: Tuple[Tuple[int, int], ...]

    def to_dict(self) -> Dict[str, Any]:
        return {
            "alphabet": self.alphabet.to_dict(),
            "solution": self.solution.to_dict(),
            "mode": self.mode,
            "tid": self.tid,
            "imem_words": len(self.vliw_words),
            "bproto_compiled_words": self.bproto_compiled_words,
            "budget": self.budget.to_dict(),
        }


# =============================================================================
# 1. Shifted Word Expansion & Concrete Ambiguity Witness Construction
# =============================================================================

def _boundary_bit_choices(boundary_mode: str, edge_bit: str, width: int) -> List[str]:
    if width == 0:
        return [""]
    if boundary_mode == "idle_low":
        return ["0" * width]
    if boundary_mode == "idle_high":
        return ["1" * width]
    if boundary_mode == "clamp":
        return [edge_bit * width]
    # "any": all 2^width boundary bit patterns
    return [format(v, f"0{width}b") for v in range(1 << width)]


def expand_shifted_words(alphabet: WaveformAlphabet) -> List[List[ShiftedWord]]:
    """Expand every symbol class across all legal shifts and boundary bits.

    Shift convention:
      - `shift == 0`: exact alignment (`word[t] = template[t]`).
      - `shift > 0` (late arrival / shifted right by `s` ticks):
        `word = left_boundary[0..s-1] + template[0..L-s-1]`.
      - `shift < 0` (early arrival / shifted left by `s = -shift` ticks):
        `word = template[s..L-1] + right_boundary[0..s-1]`.
    """
    L = alphabet.tick_count
    per_class: List[List[ShiftedWord]] = []
    for c_idx, (sym_name, tmpl) in enumerate(alphabet.symbols):
        seen_words: Dict[str, ShiftedWord] = {}
        # Visit shift=0 first, then +1, -1, +2, -2... for deterministic canonical provenance
        shifts = [0]
        for s in range(1, alphabet.max_shift + 1):
            shifts.append(s)
            shifts.append(-s)

        for delta in shifts:
            if delta == 0:
                w = tmpl
                if w not in seen_words:
                    seen_words[w] = ShiftedWord(
                        class_idx=c_idx,
                        symbol_name=sym_name,
                        template=tmpl,
                        shift=0,
                        left_boundary=None,
                        right_boundary=None,
                        word=w,
                        bits=bitstring_to_int(w),
                    )
            elif delta > 0:
                for lb in _boundary_bit_choices(alphabet.boundary_mode, tmpl[0], delta):
                    w = lb + tmpl[: L - delta]
                    if w not in seen_words:
                        seen_words[w] = ShiftedWord(
                            class_idx=c_idx,
                            symbol_name=sym_name,
                            template=tmpl,
                            shift=delta,
                            left_boundary=lb,
                            right_boundary=None,
                            word=w,
                            bits=bitstring_to_int(w),
                        )
            else:
                s = -delta
                for rb in _boundary_bit_choices(alphabet.boundary_mode, tmpl[-1], s):
                    w = tmpl[s:] + rb
                    if w not in seen_words:
                        seen_words[w] = ShiftedWord(
                            class_idx=c_idx,
                            symbol_name=sym_name,
                            template=tmpl,
                            shift=delta,
                            left_boundary=None,
                            right_boundary=rb,
                            word=w,
                            bits=bitstring_to_int(w),
                        )
        per_class.append(list(seen_words.values()))
    return per_class


def _build_witness_word(va: ShiftedWord, vb: ShiftedWord) -> Tuple[str, Tuple[int, ...], int, int]:
    """Construct an explicit received word at minimum distance to both `va` and `vb`."""
    wa = va.word
    wb = vb.word
    diffs = tuple(i for i, (ca, cb) in enumerate(zip(wa, wb)) if ca != cb)
    dist = len(diffs)
    if dist == 0:
        return wa, diffs, 0, 0
    if dist == 1:
        # Either word is distance 0 from one class and distance 1 from the other
        return wa, diffs, 0, 1
    # Flip half of the differing positions in wa -> equidistant midpoint word!
    chars = list(wa)
    flips = dist // 2
    for pos in diffs[:flips]:
        chars[pos] = "0" if chars[pos] == "1" else "1"
    mid = "".join(chars)
    return mid, diffs, hamming_distance(mid, wa), hamming_distance(mid, wb)


def find_ambiguity_witness(
    alphabet: WaveformAlphabet,
    expanded: Optional[List[List[ShiftedWord]]] = None,
) -> Optional[AmbiguityWitness]:
    """Find a concrete AmbiguityWitness if full-tick inter-class distance < min_distance."""
    if expanded is None:
        expanded = expand_shifted_words(alphabet)

    best_key: Optional[Tuple[int, int, int, str, str]] = None
    best_pair: Optional[Tuple[ShiftedWord, ShiftedWord, int]] = None

    num_c = len(expanded)
    for ca in range(num_c):
        for cb in range(ca + 1, num_c):
            for va in expanded[ca]:
                ba = va.bits
                for vb in expanded[cb]:
                    d = (ba ^ vb.bits).bit_count()
                    if d < alphabet.min_distance:
                        key = (
                            d,
                            abs(va.shift) + abs(vb.shift),
                            ca * num_c + cb,
                            va.word,
                            vb.word,
                        )
                        if best_key is None or key < best_key:
                            best_key = key
                            best_pair = (va, vb, d)

    if best_pair is None:
        return None

    va, vb, dist = best_pair
    witness_word, diffs, da, db = _build_witness_word(va, vb)

    if dist == 0:
        reason = (
            f"Exact shifted collision (d=0): {va.symbol_name} (shift={va.shift:+d}) and "
            f"{vb.symbol_name} (shift={vb.shift:+d}) both produce wire word {witness_word}."
        )
    elif dist == 1:
        reason = (
            f"Adjacent shifted classes (d=1 at tick {diffs[0]}): single bit flip turns "
            f"{vb.symbol_name} ({vb.word}, shift={vb.shift:+d}) into "
            f"{va.symbol_name} ({va.word}, shift={va.shift:+d}); witness={witness_word}."
        )
    elif dist == 2:
        reason = (
            f"Equidistant 1-flip ambiguity (d=2 at ticks {diffs}): received word {witness_word} "
            f"lies at Hamming distance 1 from shifted {va.symbol_name} ({va.word}, shift={va.shift:+d}) "
            f"AND distance 1 from shifted {vb.symbol_name} ({vb.word}, shift={vb.shift:+d})."
        )
    else:
        reason = (
            f"Insufficient separation (d={dist} < {alphabet.min_distance}): received word "
            f"{witness_word} lies at distance {da} from {va.symbol_name} ({va.word}) and "
            f"distance {db} from {vb.symbol_name} ({vb.word})."
        )

    return AmbiguityWitness(
        class_a=va.symbol_name,
        class_a_idx=va.class_idx,
        class_b=vb.symbol_name,
        class_b_idx=vb.class_idx,
        variant_a=va,
        variant_b=vb,
        hamming_distance=dist,
        diff_positions=diffs,
        witness_word=witness_word,
        dist_to_a=da,
        dist_to_b=db,
        reason=reason,
    )


# =============================================================================
# 2. Exact Minimum-Cardinality Sample-Mask Synthesizer (d-Hitting-Set B&B)
# =============================================================================

def _prune_dominated_xors(raw_xors: Sequence[int]) -> Tuple[int, ...]:
    """Keep only inclusion-minimal XOR difference bitmasks (smaller bitmask dominates superset)."""
    uniq = sorted(set(raw_xors), key=lambda x: (x.bit_count(), x))
    minimal: List[int] = []
    for x in uniq:
        dominated = False
        for m in minimal:
            if (x & m) == m:
                dominated = True
                break
        if not dominated:
            minimal.append(x)
    return tuple(minimal)


def _mask_score(
    mask_int: int,
    tick_count: int,
    constraints: Sequence[int],
) -> Tuple[int, int, int, int, Tuple[int, ...]]:
    """Deterministic tie-breaker among equal-cardinality valid sample masks.

    Lower tuple is better:
      1. Larger achieved minimum inter-class Hamming distance (negated)
      2. Fewer boundary ticks (`0` or `L-1`) sampled
      3. Smaller last-sample tick `p_{k-1}` (lower decode latency)
      4. Larger minimum adjacent spacing (negated; maximizes VLIW slot slack)
      5. Lexicographically smallest tuple of tick positions
    """
    positions = tuple(t for t in range(tick_count) if (mask_int >> t) & 1)
    min_d = min((c & mask_int).bit_count() for c in constraints)
    boundary_hits = int(0 in positions) + int((tick_count - 1) in positions)
    last_pos = positions[-1]
    min_gap = min((positions[i + 1] - positions[i] for i in range(len(positions) - 1)), default=tick_count)
    return (-min_d, boundary_hits, last_pos, -min_gap, positions)


def _build_sec_truth_table(
    alphabet: WaveformAlphabet,
    expanded: List[List[ShiftedWord]],
    positions: Tuple[int, ...],
) -> Tuple[Dict[str, Tuple[str, ...]], Tuple[Optional[int], ...], int, int]:
    """Build exact Hamming-r ball ECC + Erasure truth table for `2^k` projected vectors."""
    k = len(positions)
    num_vecs = 1 << k
    class_cw_ints: List[set[int]] = [set() for _ in range(alphabet.num_classes)]
    class_cw_strs: Dict[str, Tuple[str, ...]] = {}

    for c_idx, variants in enumerate(expanded):
        s_ints = {project_bits(v.bits, positions) for v in variants}
        class_cw_ints[c_idx] = s_ints
        class_cw_strs[alphabet.class_names[c_idx]] = tuple(sorted(format(x, f"0{k}b") for x in s_ints))

    # Populate closed Hamming-r balls where r = (min_distance - 1) // 2.
    # For any pair of classes with Hamming distance >= min_distance >= 2*r + 1,
    # closed balls of radius r are provably disjoint.
    radius = (alphabet.min_distance - 1) // 2
    max_err_w = min(radius, k)
    table: List[Optional[int]] = [None] * num_vecs
    owners: List[set[int]] = [set() for _ in range(num_vecs)]

    for c_idx, cw_set in enumerate(class_cw_ints):
        for cw in cw_set:
            for err_w in range(max_err_w + 1):
                for bit_combo in itertools.combinations(range(k), err_w):
                    err_mask = 0
                    for b in bit_combo:
                        err_mask |= 1 << b
                    owners[cw ^ err_mask].add(c_idx)

    covered = 0
    erased = 0
    for v in range(num_vecs):
        if len(owners[v]) == 1:
            table[v] = next(iter(owners[v]))
            covered += 1
        elif len(owners[v]) == 0:
            table[v] = None
            erased += 1
        else:
            raise AssertionError(
                f"Internal invariant violation: overlapping decoding balls at vector {v:0{k}b}: {owners[v]}"
            )
    return class_cw_strs, tuple(table), covered, erased


def synthesize_minimal_sample_mask(alphabet: WaveformAlphabet) -> SampleMaskSolution:
    """Find the exact minimum-cardinality sample mask guaranteeing inter-class distance >= min_distance.

    Returns a `SampleMaskSolution` with `feasible=True` and the optimal tick
    positions when solvable, or `feasible=False` with a concrete
    `AmbiguityWitness` when no sample mask exists.
    """
    expanded = expand_shifted_words(alphabet)
    witness = find_ambiguity_witness(alphabet, expanded)
    L = alphabet.tick_count
    d_req = alphabet.min_distance

    if witness is not None:
        return SampleMaskSolution(
            feasible=False,
            positions=(),
            sample_count=0,
            achieved_min_distance=witness.hamming_distance,
            class_codewords={
                alphabet.class_names[c]: tuple(sorted({v.word for v in expanded[c]}))
                for c in range(alphabet.num_classes)
            },
            truth_table=(),
            covered_vectors=0,
            erasure_vectors=0,
            witness=witness,
            search_nodes_visited=0,
        )

    # Collect all pairwise inter-class XOR difference bitmasks
    raw_xors: List[int] = []
    num_c = len(expanded)
    for ca in range(num_c):
        bits_a = sorted({v.bits for v in expanded[ca]})
        for cb in range(ca + 1, num_c):
            bits_b = sorted({v.bits for v in expanded[cb]})
            for ba in bits_a:
                for bb in bits_b:
                    raw_xors.append(ba ^ bb)

    constraints = _prune_dominated_xors(raw_xors)
    all_bits_mask = (1 << L) - 1

    # Lower bound on cardinality k from Hamming sphere-packing bound for d_req == 3
    min_k = d_req
    if d_req == 3:
        while (1 << min_k) < alphabet.num_classes * (1 + min_k):
            min_k += 1
        # Exact coding-theory tightness: A(4, 3) = 2 < 3
        if alphabet.num_classes >= 3 and min_k < 5:
            min_k = 5

    nodes_visited = 0
    best_mask: Optional[int] = None
    best_score: Optional[Tuple[int, int, int, int, Tuple[int, ...]]] = None

    # Exact iterative-deepening branch-and-bound d-hitting-set solver
    for target_k in range(min_k, L + 1):
        found_at_k: List[int] = []

        def dfs(chosen: int, avail: int, rem: int) -> None:
            nonlocal nodes_visited
            nodes_visited += 1

            # Find tightest unsatisfied constraint and check feasibility
            tightest_c = 0
            tightest_need = 0
            tightest_slack = L + 1
            for c in constraints:
                hit = (c & chosen).bit_count()
                if hit >= d_req:
                    continue
                need = d_req - hit
                if need > rem:
                    return
                possible = (c & avail).bit_count()
                if possible < need:
                    return
                slack = possible - need
                if slack < tightest_slack or (slack == tightest_slack and need > tightest_need):
                    tightest_slack = slack
                    tightest_need = need
                    tightest_c = c

            if tightest_c == 0:
                # All constraints satisfied! If rem == 0, record solution.
                if rem == 0:
                    found_at_k.append(chosen)
                return

            # Branch over candidate bits in tightest_c & avail:
            # We MUST pick at least `tightest_need` bits from `cand`, so we only
            # need to iterate over the first `possible - tightest_need + 1` bits
            # as the "next chosen bit from cand" (eliminating duplicate subsets!).
            cand = tightest_c & avail
            cand_bits: List[int] = []
            tmp = cand
            while tmp:
                lsb = tmp & -tmp
                cand_bits.append(lsb)
                tmp ^= lsb

            cur_avail = avail
            max_first = len(cand_bits) - tightest_need + 1
            for idx in range(max_first):
                bit = cand_bits[idx]
                cur_avail &= ~bit
                dfs(chosen | bit, cur_avail, rem - 1)

        dfs(0, all_bits_mask, target_k)
        if found_at_k:
            for m in set(found_at_k):
                sc = _mask_score(m, L, constraints)
                if best_score is None or sc < best_score:
                    best_score = sc
                    best_mask = m
            break

    assert best_mask is not None and best_score is not None
    positions = tuple(t for t in range(L) if (best_mask >> t) & 1)
    achieved_d = -best_score[0]
    class_codewords, truth_table, covered, erased = _build_sec_truth_table(alphabet, expanded, positions)

    return SampleMaskSolution(
        feasible=True,
        positions=positions,
        sample_count=len(positions),
        achieved_min_distance=achieved_d,
        class_codewords=class_codewords,
        truth_table=truth_table,
        covered_vectors=covered,
        erasure_vectors=erased,
        witness=None,
        search_nodes_visited=nodes_visited,
    )


# =============================================================================
# 3. Level-Synchronized ROBDD -> BRAAVOS v0.4.1 VLIW (`v02_asm` + `.bproto`)
# =============================================================================

@dataclass(frozen=True)
class _BddNode:
    nid: int
    level: int
    lo: int  # >=0 internal node id, <0 terminal leaf encoded as -(outcome + 2) where outcome=-1 is erasure
    hi: int


def _encode_leaf(outcome: Optional[int]) -> int:
    # outcome None (erasure) -> -1; class 0 -> -2; class 1 -> -3; ...
    if outcome is None:
        return -1
    return -(outcome + 2)


def _decode_leaf(code: int) -> Optional[int]:
    if code == -1:
        return None
    return -(code + 2)


def _is_leaf(code: int) -> bool:
    return code < 0


def _build_level_robdd(
    k: int,
    truth_table: Tuple[Optional[int], ...],
) -> Tuple[int, List[_BddNode]]:
    """Build a level-synchronized Reduced Ordered BDD over `k` sample bits.

    Nodes are merged ONLY at the same sample level `i` (preserving exact
    tick-synchronized timing across every path), while constant subtrees
    collapse immediately to terminal leaves (`LEAF(class_idx)` or `LEAF(None)`).
    """
    nodes: List[_BddNode] = []
    memo: Dict[Tuple[int, int, int], int] = {}

    def build(level: int, prefix: int) -> int:
        if level == k:
            return _encode_leaf(truth_table[prefix])
        lo = build(level + 1, (prefix << 1) | 0)
        hi = build(level + 1, (prefix << 1) | 1)
        # Constant leaf collapse (immediate early-exit to valid class or erasure!)
        if lo == hi and _is_leaf(lo):
            return lo
        key = (level, lo, hi)
        if key in memo:
            return memo[key]
        nid = len(nodes)
        nodes.append(_BddNode(nid=nid, level=level, lo=lo, hi=hi))
        memo[key] = nid
        return nid

    root = build(0, 0)
    return root, nodes


def _emit_delay_fallthrough(asm: V02Asm, slots: int, *, t_div: int = 0) -> None:
    """Emit minimal fall-through NOP delay consuming exactly `slots >= 1` divided steps."""
    assert slots >= 1
    step_mult = 1 + t_div
    max_steps = 1 + (7 // step_mult)
    max_dly = (max_steps - 1) * step_mult
    rem = slots
    while rem > max_steps:
        asm.insn(dly=max_dly)
        rem -= max_steps
    asm.insn(dly=(rem - 1) * step_mult)


def _emit_delay_jump(asm: V02Asm, slots: int, target: str, *, t_div: int = 0) -> None:
    """Emit minimal jump sequence consuming exactly `slots >= 1` divided steps before `target`."""
    assert slots >= 1
    step_mult = 1 + t_div
    max_steps = 1 + (7 // step_mult)
    max_dly = (max_steps - 1) * step_mult
    rem = slots
    while rem > max_steps:
        asm.insn(dly=max_dly)
        rem -= max_steps
    asm.jmp(target, dly=(rem - 1) * step_mult)


def _leaf_label(code: int) -> str:
    outcome = _decode_leaf(code)
    return "leaf_erasure" if outcome is None else f"leaf_cls_{outcome}"


def _node_label(nid: int) -> str:
    return f"bdd_n{nid}"


def _build_erasure_guard_asm() -> Tuple[V02Asm, List[str]]:
    """Build compact 4-word fail-closed Erasure/Abstention Guard VLIW program.

    Suppresses all speculative replies (`REPLY_VALID=0`, `RX_CLR`, 0 RX FIFO
    pushes) and asserts `ERASURE_ABSTAIN=1` on every incoming symbol strobe.
    """
    asm = V02Asm(origin=0)
    lines: List[str] = [
        "; BRAAVOS v0.4.1 Fail-Closed Erasure / Abstention Guard",
        "wait_start:",
        "  wait PIN_1 L1 tx=L2_0 ss=L3_0 rx=CLR [0]",
        "  jmp wait_end tx=L2_0 ss=L3_1 rx=CLR [0]",
        "wait_end:",
        "  wait PIN_0 L1 [0]",
        "  jmp wait_start tx=L2_0 ss=L3_0 rx=CLR [0]",
    ]
    asm.label("wait_start")
    asm.wait("WM_PIN_1", 1, tx="L2_0", ss="L3_0", rx="CLR", dly=0)
    asm.jmp("wait_end", tx="L2_0", ss="L3_1", rx="CLR", dly=0)
    asm.label("wait_end")
    asm.wait("WM_PIN_0", 1, dly=0)
    asm.jmp("wait_start", tx="L2_0", ss="L3_0", rx="CLR", dly=0)
    return asm, lines


def _build_sparse_classifier_asm(
    alphabet: WaveformAlphabet,
    solution: SampleMaskSolution,
    slots_per_tick: int,
    *,
    t_div: int = 0,
) -> Tuple[V02Asm, int]:
    """Emit cycle-exact level-synchronized ROBDD VLIW classifier using `V02Asm`."""
    positions = solution.positions
    k = len(positions)
    root, nodes = _build_level_robdd(k, solution.truth_table)
    gap_slots = [slots_per_tick * (positions[i + 1] - positions[i]) for i in range(k - 1)]
    step_mult = 1 + t_div
    max_steps = 1 + (7 // step_mult)
    max_dly = (max_steps - 1) * step_mult

    asm = V02Asm(origin=0)

    # Prologue: wait for SYM_STROBE == 1 on lane 1, clear REPLY_VALID/ERASURE/RSR,
    # then advance exactly (1 + slots_per_tick * p_0) divided steps to center of tick p_0.
    slots_to_p0 = 1 + slots_per_tick * positions[0]
    asm.label("wait_start")
    if slots_to_p0 <= max_steps:
        asm.wait("WM_PIN_1", 1, tx="L2_0", ss="L3_0", rx="CLR", dly=(slots_to_p0 - 1) * step_mult)
    else:
        asm.wait("WM_PIN_1", 1, tx="L2_0", ss="L3_0", rx="CLR", dly=max_dly)
        _emit_delay_fallthrough(asm, slots_to_p0 - max_steps, t_div=t_div)

    emitted: set[int] = set()
    delay_stubs: Dict[Tuple[int, int], str] = {}
    delay_stub_order: List[Tuple[int, int]] = []

    def get_stub(target_nid: int, rem_slots: int) -> str:
        key = (target_nid, rem_slots)
        if key not in delay_stubs:
            lbl = f"stub_n{target_nid}_d{rem_slots}"
            delay_stubs[key] = lbl
            delay_stub_order.append(key)
        return delay_stubs[key]

    def emit_node(nid: int) -> None:
        assert nid >= 0, f"emit_node called with leaf code {nid}"
        if nid in emitted:
            return
        emitted.add(nid)
        node = nodes[nid]
        asm.label(_node_label(nid))
        lvl = node.level
        lo, hi = node.lo, node.hi

        # Both children are terminal leaves (either last sample level or early-exit collapse)
        if _is_leaf(lo) and _is_leaf(hi):
            asm.jpin(0, 1, _leaf_label(hi), rx="SAMP_L0", dly=0)
            asm.jmp(_leaf_label(lo), dly=0)
            return

        gap = gap_slots[lvl]

        # Don't-care bit leading to internal child
        if lo == hi:
            if lo not in emitted:
                _emit_delay_fallthrough(asm, gap, t_div=t_div)
                emit_node(lo)
            else:
                _emit_delay_jump(asm, gap, _node_label(lo), t_div=t_div)
            return

        # One child is a terminal leaf, other is an internal node at lvl + 1
        if _is_leaf(lo) and not _is_leaf(hi):
            if gap <= max_steps and hi not in emitted:
                asm.jpin(0, 0, _leaf_label(lo), rx="SAMP_L0", dly=(gap - 1) * step_mult)
                emit_node(hi)
            else:
                asm.jpin(0, 0, _leaf_label(lo), rx="SAMP_L0", dly=0)
                if hi not in emitted:
                    _emit_delay_fallthrough(asm, gap - 1, t_div=t_div)
                    emit_node(hi)
                else:
                    _emit_delay_jump(asm, gap - 1, _node_label(hi), t_div=t_div)
            return

        if _is_leaf(hi) and not _is_leaf(lo):
            if gap <= max_steps and lo not in emitted:
                asm.jpin(0, 1, _leaf_label(hi), rx="SAMP_L0", dly=(gap - 1) * step_mult)
                emit_node(lo)
            else:
                asm.jpin(0, 1, _leaf_label(hi), rx="SAMP_L0", dly=0)
                if lo not in emitted:
                    _emit_delay_fallthrough(asm, gap - 1, t_div=t_div)
                    emit_node(lo)
                else:
                    _emit_delay_jump(asm, gap - 1, _node_label(lo), t_div=t_div)
            return

        # Both lo and hi are internal nodes at lvl + 1
        if gap <= max_steps and lo not in emitted:
            asm.jpin(0, 1, _node_label(hi), rx="SAMP_L0", dly=(gap - 1) * step_mult)
            emit_node(lo)
            emit_node(hi)
            return

        if gap <= max_steps and hi not in emitted:
            asm.jpin(0, 0, _node_label(lo), rx="SAMP_L0", dly=(gap - 1) * step_mult)
            emit_node(hi)
            emit_node(lo)
            return

        hi_stub = get_stub(hi, gap - 1)
        asm.jpin(0, 1, hi_stub, rx="SAMP_L0", dly=0)
        if lo not in emitted:
            _emit_delay_fallthrough(asm, gap - 1, t_div=t_div)
            emit_node(lo)
        else:
            _emit_delay_jump(asm, gap - 1, _node_label(lo), t_div=t_div)
        emit_node(hi)

    if _is_leaf(root):
        asm.jmp(_leaf_label(root), dly=0)
    else:
        emit_node(root)

    # Emit shared delay stubs
    for target_nid, rem_slots in delay_stub_order:
        asm.label(delay_stubs[(target_nid, rem_slots)])
        _emit_delay_jump(asm, rem_slots, _node_label(target_nid), t_div=t_div)

    # Emit terminal leaves: only emit leaves actually referenced
    used_leaves: set[int] = set()
    if _is_leaf(root):
        used_leaves.add(root)
    else:
        for nd in nodes:
            if _is_leaf(nd.lo):
                used_leaves.add(nd.lo)
            if _is_leaf(nd.hi):
                used_leaves.add(nd.hi)

    for c_idx in range(alphabet.num_classes):
        code = _encode_leaf(c_idx)
        if code not in used_leaves:
            continue
        asm.label(_leaf_label(code))
        if alphabet.num_classes > 4:
            asm.set_x(c_idx, dly=0)
        tx_b0 = "C1" if (c_idx & 1) else "C0"
        ss_b1 = "L1_1" if (c_idx & 2) else "L1_0"
        asm.insn(tx=tx_b0, ss=ss_b1, oe="L0_DRV", dly=0)
        asm.jmp("wait_end", tx="L2_1", ss="L3_0", rx="PUSH", dly=0)

    if _encode_leaf(None) in used_leaves:
        asm.label("leaf_erasure")
        if alphabet.num_classes > 4:
            asm.set_x(0x3FF, dly=0)
        asm.jmp("wait_end", tx="L2_0", ss="L3_1", rx="CLR", dly=0)

    # Wait for SYM_STROBE == 0, then clear outputs and loop back for next symbol
    asm.label("wait_end")
    asm.wait("WM_PIN_0", 1, dly=0)
    asm.jmp("wait_start", tx="L2_0", ss="L3_0", rx="CLR", dly=0)

    # Worst-case slot count from SYM_STROBE wake to leaf assertion
    peak_decision_slots = slots_to_p0 + sum(gap_slots) + (3 if alphabet.num_classes > 4 else 2)
    return asm, peak_decision_slots


def _format_asm_listing(words: Sequence[int], labels: Mapping[str, int]) -> str:
    """Format human-readable BRAAVOS v0.4.1 VLIW disassembly listing."""
    rev_lbl: Dict[int, List[str]] = {}
    for lbl, pc in labels.items():
        rev_lbl.setdefault(pc, []).append(lbl)

    tx_rev = {v: k for k, v in S.TX_OP.items()}
    rx_rev = {v: k for k, v in S.RX_OP.items()}
    oe_rev = {v: k for k, v in S.OE_OP.items()}
    ss_rev = {v: k for k, v in S.SS_OP.items()}
    crc_rev = {v: k for k, v in S.CRC_OP.items()}
    flow_rev = {v: k for k, v in S.FLOW_OP.items()}

    out: List[str] = []
    for pc, w in enumerate(words):
        for lbl in rev_lbl.get(pc, ()):
            out.append(f"{lbl}:")
        f = decode_vliw(w)
        parts: List[str] = [f"{flow_rev.get(f['flow'], f['flow'])}"]
        if f["tx"]:
            parts.append(f"tx={tx_rev.get(f['tx'], f['tx'])}")
        if f["rx"]:
            parts.append(f"rx={rx_rev.get(f['rx'], f['rx'])}")
        if f["oe"]:
            parts.append(f"oe={oe_rev.get(f['oe'], f['oe'])}")
        if f["ss"]:
            parts.append(f"ss={ss_rev.get(f['ss'], f['ss'])}")
        if f["crc"]:
            parts.append(f"crc={crc_rev.get(f['crc'], f['crc'])}")
        if f["imm"] or f["flow"] in (
            D.FLOW_JMP, D.FLOW_JPIN, D.FLOW_WAIT, D.FLOW_SET_X, D.FLOW_SET_Y
        ):
            parts.append(f"imm=0x{f['imm']:03x}")
        if f["dly"]:
            parts.append(f"dly={f['dly']}")
        out.append(f"  {pc:03d}: 0x{w:08x}  " + " ".join(parts))
    return "\n".join(out)


def _generate_bproto_source(
    alphabet: WaveformAlphabet,
    solution: SampleMaskSolution,
    *,
    mode: str,
    wheel: Sequence[int],
    t_div: int,
    slots_per_tick: int,
) -> str:
    """Emit a declarative BRAAVOS `.bproto` protocol specification for this classifier or guard."""
    safe_name = "".join(ch if ch.isalnum() or ch == "_" else "_" for ch in alphabet.name)
    if not safe_name or not safe_name[0].isalpha():
        safe_name = "WF_" + safe_name
    wheel_str = ", ".join(str(x) for x in wheel)

    header = [
        f"protocol {safe_name} {{",
        "    clock 60 MHz;",
        f"    wheel = [{wheel_str}];",
        "",
        "    pins {",
        "        wf_in:   ui[0] input;",
        "        strobe:  ui[1] input;",
        "        valid:   uo[2] push_pull init=0;",
        "        erasure: uo[3] push_pull init=0;",
        "    }",
        "",
        f"    thread classifier [mode=rx, bits=8, order=msb, div={t_div}] {{",
        "        counter cls_id [X] = 1023;",
        "        loop {",
        "            wait_high strobe;",
        "            drive valid = 0;",
        "            drive erasure = 0;",
        "            rx_clear;",
    ]

    body: List[str] = []
    if mode != "SPARSE_SEC_CLASSIFIER" or not solution.feasible:
        body.extend([
            "            // Ambiguity witness detected: fail-closed erasure/abstention guard",
            "            cls_id = 1023;",
            "            drive valid = 0;",
            "            drive erasure = 1;",
        ])
    else:
        positions = solution.positions
        k = len(positions)
        root, nodes = _build_level_robdd(k, solution.truth_table)
        p0_delay = slots_per_tick * positions[0]
        if p0_delay > 0:
            body.append(f"            delay {p0_delay} slots;")

        def emit_bproto_tree(code: int, indent: str) -> None:
            if _is_leaf(code):
                outcome = _decode_leaf(code)
                if outcome is None:
                    body.append(f"{indent}cls_id = 1023;")
                    body.append(f"{indent}drive valid = 0;")
                    body.append(f"{indent}drive erasure = 1;")
                    body.append(f"{indent}rx_clear;")
                else:
                    body.append(f"{indent}cls_id = {outcome};")
                    body.append(f"{indent}drive erasure = 0;")
                    body.append(f"{indent}drive valid = 1;")
                    body.append(f"{indent}push;")
                return

            nd = nodes[code]
            lvl = nd.level
            gap = slots_per_tick * (positions[lvl + 1] - positions[lvl]) if lvl + 1 < k else 0
            if nd.lo == nd.hi:
                if gap > 0:
                    body.append(f"{indent}delay {gap} slots;")
                emit_bproto_tree(nd.lo, indent)
                return

            body.append(f"{indent}if wf_in == 1 {{")
            body.append(f"{indent}    shift_in wf_in;")
            if gap > 0 and not _is_leaf(nd.hi):
                body.append(f"{indent}    delay {gap} slots;")
            emit_bproto_tree(nd.hi, indent + "    ")
            body.append(f"{indent}}} else {{")
            body.append(f"{indent}    shift_in wf_in;")
            if gap > 0 and not _is_leaf(nd.lo):
                body.append(f"{indent}    delay {gap} slots;")
            emit_bproto_tree(nd.lo, indent + "    ")
            body.append(f"{indent}}}")

        emit_bproto_tree(root, "            ")

    footer = [
        "            wait_low strobe;",
        "            drive valid = 0;",
        "            drive erasure = 0;",
        "        }",
        "    }",
        "}",
    ]
    return "\n".join(header + body + footer) + "\n"


def _build_csr_init_ops(
    words_u16: Sequence[int],
    *,
    tid: int,
    wheel: Sequence[int],
    t_div: int,
) -> Tuple[Tuple[int, int], ...]:
    """Build exact ordered Host SPI (addr, data) write sequence for `tt_um_lucasew0_braavos_v02`."""
    tid_i = _require_int(tid, "tid", 0, D.NUM_THREADS - 1)
    div_i = _require_int(t_div, "t_div", 0, MAX_THREAD_DIV)
    wheel_t = _validate_wheel_slots(wheel)
    _compute_circular_issue_gaps(wheel_t, tid_i)

    ops: List[Tuple[int, int]] = []
    # Stop all threads & reset timer; clear TCAM
    ops.append((D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9)))
    ops.append((D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5)))

    # Program TDM schedule wheel
    tdm_cfg, w0, w1 = D.pack_wheel(list(wheel_t))
    ops.append((D.csr_addr(D.TDM_WHEEL0), w0 & 0xFFFF))
    ops.append((D.csr_addr(D.TDM_WHEEL1), w1 & 0xFFFF))
    ops.append((D.csr_addr(D.TDM_CFG), tdm_cfg & 0xFFFF))

    # Load 32-bit VLIW instruction words into thread IMEM (16-bit lo/hi pairs)
    base_code = D.code_addr_lo(tid_i, 0)
    for idx_u16, u16 in enumerate(words_u16):
        u16_i = _require_int(u16, f"words_u16[{idx_u16}]", 0, 0xFFFF)
        ops.append((base_code + idx_u16, u16_i))

    # Thread context CSRs:
    #   T_PC_CFG  : start_pc=0, trap_pc=0
    #   T_DIV     : t_div
    #   T_SHIFT   : MSB-first (lsb=0), autopush=0, rx_bm1=7, tx_bm1=7 -> 0x077
    #   T_LANECFG : OE=4'b1111 (all 4 output lanes enabled), init out=4'b0000, push-pull
    #   T_LANEIN0 : lane0 = ui_in[0] (16), lane1 = ui_in[1] (17)
    #   T_LANEIN1 : lane2 = 0, lane3 = 0
    ops.append((D.thr_csr(tid_i, D.T_PC_CFG), 0x0000))
    ops.append((D.thr_csr(tid_i, D.T_DIV), div_i))
    ops.append((D.thr_csr(tid_i, D.T_SHIFT), 0x0077))
    ops.append((D.thr_csr(tid_i, D.T_LANECFG), 0x0F00))
    ops.append((D.thr_csr(tid_i, D.T_LANEIN0), ((16 + DEFAULT_STROBE_UI_PIN) << 8) | (16 + DEFAULT_WAVEFORM_UI_PIN)))
    ops.append((D.thr_csr(tid_i, D.T_LANEIN1), 0x0000))

    # Route thread lanes 0..3 -> uo_out[0..3] (PINSEL indices 8..11)
    for lane in range(4):
        ops.append((D.csr_addr(D.PINSEL_BASE + 8 + lane), D.pinsel_val(1, tid_i, lane)))

    # Start thread `tid`
    ops.append((D.csr_addr(D.G_CTRL), (1 << tid_i)))
    return tuple(ops)


def decode_and_verify_csr_init_ops(
    csr_init_ops: Sequence[Tuple[int, int]],
    *,
    tid: int,
    expected_wheel: Sequence[int],
    expected_t_div: int,
    expected_slots_per_tick: int,
    expected_clks_per_tick: int,
    expected_words_u16: Sequence[int],
) -> Dict[str, Any]:
    """Independently decode emitted CSR writes and verify agreement with certified timing budget."""
    tid_i = _require_int(tid, "tid", 0, D.NUM_THREADS - 1)
    exp_wheel = _validate_wheel_slots(expected_wheel)
    exp_div = _require_int(expected_t_div, "expected_t_div", 0, MAX_THREAD_DIV)
    exp_slots = _require_int(expected_slots_per_tick, "expected_slots_per_tick", 2)

    reg_map: Dict[int, int] = {}
    for addr, data in csr_init_ops:
        addr_i = _require_int(addr, "csr_addr", 0, 0xFFFF)
        data_i = _require_int(data, f"csr_data@0x{addr_i:04x}", 0, 0xFFFF)
        reg_map[addr_i] = data_i

    addr_w0 = D.csr_addr(D.TDM_WHEEL0)
    addr_w1 = D.csr_addr(D.TDM_WHEEL1)
    addr_cfg = D.csr_addr(D.TDM_CFG)
    addr_div = D.thr_csr(tid_i, D.T_DIV)
    addr_gctrl = D.csr_addr(D.G_CTRL)

    for name, addr in (
        ("TDM_WHEEL0", addr_w0),
        ("TDM_WHEEL1", addr_w1),
        ("TDM_CFG", addr_cfg),
        ("T_DIV", addr_div),
        ("G_CTRL", addr_gctrl),
    ):
        if addr not in reg_map:
            raise ValueError(f"Missing required CSR write {name} (0x{addr:04x}) in csr_init_ops")

    w0 = reg_map[addr_w0]
    w1 = reg_map[addr_w1]
    tdm_cfg = reg_map[addr_cfg]
    tdm_en = (tdm_cfg >> 3) & 0x1
    if tdm_en != 1:
        raise ValueError(f"Decoded TDM_CFG=0x{tdm_cfg:04x} does not enable TDM wheel (tdm_en={tdm_en})")
    decoded_len = (tdm_cfg & 0x7) + 1
    if not (1 <= decoded_len <= D.WHEEL_MAX):
        raise ValueError(f"Decoded TDM wheel length out of range: {decoded_len}")

    decoded_wheel_list: List[int] = []
    for i in range(decoded_len):
        nib = ((w0 >> (i * 4)) & 0xF) if i < 4 else ((w1 >> ((i - 4) * 4)) & 0xF)
        valid = (nib >> 2) & 0x1
        if valid != 1:
            raise ValueError(f"Decoded TDM slot {i} is disabled/idle (nibble=0x{nib:x}) in csr_init_ops")
        decoded_wheel_list.append(nib & 0x3)
    decoded_wheel = tuple(decoded_wheel_list)
    if decoded_wheel != exp_wheel:
        raise ValueError(f"Decoded CSR wheel {decoded_wheel} does not match certified budget wheel {exp_wheel}")

    decoded_t_div = reg_map[addr_div]
    if decoded_t_div > MAX_THREAD_DIV:
        raise ValueError(f"Decoded T_DIV={decoded_t_div} exceeds supported MAX_THREAD_DIV={MAX_THREAD_DIV}")
    if decoded_t_div != exp_div:
        raise ValueError(f"Decoded CSR T_DIV={decoded_t_div} does not match certified budget t_div={exp_div}")

    decoded_gaps = _compute_circular_issue_gaps(decoded_wheel, tid_i)
    if len(set(decoded_gaps)) != 1:
        raise ValueError(
            f"Decoded CSR wheel {decoded_wheel} produces non-uniform gaps {decoded_gaps} for thread {tid_i}"
        )
    decoded_slot_gap = decoded_gaps[0]
    decoded_step_clks = decoded_slot_gap * (1 + decoded_t_div)
    decoded_clks_per_tick = decoded_step_clks * exp_slots
    if decoded_clks_per_tick != expected_clks_per_tick:
        raise ValueError(
            f"Decoded CSR clks_per_tick={decoded_clks_per_tick} "
            f"(gap={decoded_slot_gap}, t_div={decoded_t_div}, slots_per_tick={exp_slots}) "
            f"does not match certified budget clks_per_tick={expected_clks_per_tick}"
        )

    base_code = D.code_addr_lo(tid_i, 0)
    for idx_u16, exp_u16 in enumerate(expected_words_u16):
        addr_c = base_code + idx_u16
        if addr_c not in reg_map or reg_map[addr_c] != (exp_u16 & 0xFFFF):
            raise ValueError(
                f"Decoded IMEM u16[{idx_u16}] at 0x{addr_c:04x} mismatch: "
                f"got {reg_map.get(addr_c)!r}, expected 0x{exp_u16 & 0xFFFF:04x}"
            )

    if (reg_map[addr_gctrl] & (1 << tid_i)) == 0:
        raise ValueError(
            f"Final G_CTRL write 0x{reg_map[addr_gctrl]:04x} does not start thread {tid_i}"
        )

    return {
        "csr_verified": True,
        "decoded_wheel": decoded_wheel,
        "decoded_t_div": decoded_t_div,
        "decoded_circular_gaps": decoded_gaps,
        "decoded_slot_gap": decoded_slot_gap,
        "decoded_step_clks": decoded_step_clks,
        "decoded_clks_per_tick": decoded_clks_per_tick,
    }


# =============================================================================
# 4. Exact Symbolic VLIW Machine-Word Verifier (Matches `braavos_v02_barrel_core.v`)
# =============================================================================

def verify_vliw_classifier_symbolic(compiled: CompiledWaveformClassifier) -> Dict[str, Any]:
    """Symbolically execute the assembled 32-bit VLIW words across ALL `2^k` sample vectors.

    Independently decodes the emitted CSR writes (`TDM_WHEEL0/1`, `TDM_CFG`, `T_DIV`,
    IMEM, `G_CTRL`), verifies exact cycle/slot alignment of every `FLOW_JPIN` sample
    instruction against the decoded hardware timing, exact `{ERASURE_ABSTAIN,
    REPLY_VALID, SYM_B1, SYM_B0}` output pins, and exact RX FIFO push/clear semantics.
    """
    csr_info = decode_and_verify_csr_init_ops(
        compiled.csr_init_ops,
        tid=compiled.tid,
        expected_wheel=compiled.budget.wheel,
        expected_t_div=compiled.budget.t_div,
        expected_slots_per_tick=compiled.budget.slots_per_tick,
        expected_clks_per_tick=compiled.budget.clks_per_tick,
        expected_words_u16=compiled.words_u16,
    )
    decoded_t_div = csr_info["decoded_t_div"]
    decoded_slot_gap = csr_info["decoded_slot_gap"]
    decoded_step_clks = csr_info["decoded_step_clks"]
    decoded_clks_per_tick = csr_info["decoded_clks_per_tick"]
    step_mult = 1 + decoded_t_div

    words = compiled.vliw_words
    sol = compiled.solution
    slots_per_tick = compiled.budget.slots_per_tick
    decoded = [decode_vliw(w) for w in words]

    def run_single_vector(wire_ticks: Sequence[int]) -> Dict[str, Any]:
        # Start at wait_start (PC=0); model SYM_STROBE rising at raw_slot 0 (cycle 0).
        pc = 0
        raw_slot = 0
        out = [0, 0, 0, 0]
        oe = [1, 1, 1, 1]
        rsr = 0
        xreg = 0
        rxf_pushes: List[int] = []
        sampled_ticks: List[int] = []
        sampled_slots: List[int] = []
        sampled_cycles: List[int] = []
        strobe_high = True
        decision_out: Optional[Tuple[int, int, int, int]] = None
        decision_slot: Optional[int] = None
        steps = 0

        while steps < 256:
            steps += 1
            f = decoded[pc]
            tx, rx, oe_op, ss = f["tx"], f["rx"], f["oe"], f["ss"]
            flow, dly, imm = f["flow"], f["dly"], f["imm"]

            cycle = raw_slot * decoded_slot_gap
            # Determine active wire bit at this exact cycle:
            # wait_start commits at cycle=0; tick p spans [step_clks + p*clks_per_tick, step_clks + (p+1)*clks_per_tick).
            tick_idx = (cycle - decoded_step_clks) // decoded_clks_per_tick if cycle >= decoded_step_clks else 0
            wf_bit = wire_ticks[tick_idx] if 0 <= tick_idx < len(wire_ticks) else 0
            lin = [wf_bit, 1 if strobe_high else 0, 0, 0]

            # Evaluate wait condition
            if flow == D.FLOW_WAIT:
                wm = (imm >> 7) & 7
                lane = imm & 3
                if wm == D.WM_PIN_1 and lin[lane] != 1:
                    raise AssertionError(f"Unexpected stall on WM_PIN_1 at PC={pc}, raw_slot={raw_slot}")
                if wm == D.WM_PIN_0 and lin[lane] != 0:
                    # Capture steady-state output pins before dropping strobe!
                    decision_out = (out[0], out[1], out[2], out[3])
                    decision_slot = raw_slot // step_mult
                    strobe_high = False
                    # Next divided step sees strobe == 0
                    raw_slot += step_mult
                    continue

            # Apply OE / TX / SS (matching braavos_v02_barrel_core.v)
            if oe_op == D.OE_L0_DRV:
                oe[0] = 1
            if tx == D.TX_C0:
                out[0] = 0
            elif tx == D.TX_C1:
                out[0] = 1
            elif tx == D.TX_L2_0:
                out[2] = 0
            elif tx == D.TX_L2_1:
                out[2] = 1

            if ss == D.SS_L1_0:
                out[1] = 0
                oe[1] = 1
            elif ss == D.SS_L1_1:
                out[1] = 1
                oe[1] = 1
            elif ss == D.SS_L3_0:
                out[3] = 0
                oe[3] = 1
            elif ss == D.SS_L3_1:
                out[3] = 1
                oe[3] = 1

            # Apply RX
            if rx == D.RX_SAMP_L0:
                rsr = ((rsr << 1) | lin[0]) & 0xFFFF
            elif rx == D.RX_PUSH:
                rxf_pushes.append(rsr)
                rsr = 0
            elif rx == D.RX_CLR:
                rsr = 0

            # Apply FLOW
            next_pc = pc + 1
            if flow == D.FLOW_JMP:
                next_pc = imm & 0x7F
            elif flow == D.FLOW_JPIN:
                lane = (imm >> 7) & 3
                pol = (imm >> 9) & 1
                assert raw_slot % step_mult == 0, (
                    f"JPIN sample at raw_slot={raw_slot} misaligned with step_mult={step_mult} (t_div={decoded_t_div})"
                )
                sampled_slots.append(raw_slot // step_mult)
                sampled_cycles.append(cycle)
                sampled_ticks.append(tick_idx)
                if lin[lane] == pol:
                    next_pc = imm & 0x7F
            elif flow == D.FLOW_SET_X:
                xreg = imm & 0x3FF
            elif flow == D.FLOW_WAIT:
                pass
            elif flow == D.FLOW_NEXT:
                pass
            else:
                raise AssertionError(f"Unsupported FLOW op {flow} at PC={pc}")

            # Exact RTL timing in braavos_v02_barrel_core.v:
            # t_dly_slots counts `dly` raw wheel slots, then t_div_cnt counts `t_div` raw wheel slots.
            raw_slot += step_mult + dly
            pc = next_pc

            if not strobe_high and pc == 0:
                break

        assert decision_out is not None and decision_slot is not None, "Classifier never reached wait_end"
        return {
            "sym_b0": decision_out[0],
            "sym_b1": decision_out[1],
            "reply_valid": decision_out[2],
            "erasure_abstain": decision_out[3],
            "xreg": xreg,
            "rxf_pushes": rxf_pushes,
            "sampled_slots": sampled_slots,
            "sampled_cycles": sampled_cycles,
            "sampled_ticks": sampled_ticks,
            "decision_slot": decision_slot,
            "cleared_after_strobe": (out[2] == 0 and out[3] == 0),
        }

    L = compiled.alphabet.tick_count
    if compiled.mode == "ERASURE_ABSTENTION_GUARD":
        # Verify guard abstains on all-zeros, all-ones, and concrete witness word
        probe_words = ["0" * L, "1" * L]
        if sol.witness is not None:
            probe_words.append(sol.witness.witness_word)
            probe_words.append(sol.witness.variant_a.word)
            probe_words.append(sol.witness.variant_b.word)
        for w in probe_words:
            res = run_single_vector([int(c) for c in w])
            assert res["reply_valid"] == 0, f"Erasure guard emitted speculative reply on {w}!"
            assert res["erasure_abstain"] == 1, f"Erasure guard failed to assert ERASURE_ABSTAIN on {w}!"
            assert len(res["rxf_pushes"]) == 0, f"Erasure guard pushed to RX FIFO on {w}!"
            assert res["cleared_after_strobe"], "Outputs failed to clear after strobe drop"
        return {
            "passed": True,
            "mode": compiled.mode,
            "vectors_checked": len(probe_words),
            "decoded_count": 0,
            "erasure_count": len(probe_words),
            "max_decision_slot": 3,
            **csr_info,
        }

    positions = sol.positions
    k = len(positions)
    decoded_cnt = 0
    erasure_cnt = 0
    max_dec_slot = 0

    for vec in range(1 << k):
        # Construct L-tick wire word placing vec bits at `positions` and adversarial noise elsewhere
        wire = [((vec + t) & 1) for t in range(L)]
        for i, p in enumerate(positions):
            wire[p] = (vec >> (k - 1 - i)) & 1

        res = run_single_vector(wire)
        max_dec_slot = max(max_dec_slot, res["decision_slot"])

        # Verify EVERY executed JPIN sample landed at the EXACT slot AND hardware clock cycle of its mask tick
        # (ROBDD don't-care nodes may skip a redundant tick while preserving exact alignment on all later ticks).
        pos_set = set(positions)
        prev_tick = -1
        for s_idx, (s_slot, s_cycle, s_tick) in enumerate(
            zip(res["sampled_slots"], res["sampled_cycles"], res["sampled_ticks"])
        ):
            exp_slot = 1 + slots_per_tick * s_tick
            exp_cycle = decoded_step_clks + s_tick * decoded_clks_per_tick
            assert (
                s_tick in pos_set
                and s_tick > prev_tick
                and s_slot == exp_slot
                and s_cycle == exp_cycle
            ), (
                f"Sample timing mismatch on vec={vec:0{k}b} step {s_idx}: "
                f"got slot={s_slot}/cycle={s_cycle}/tick={s_tick}, "
                f"expected tick in {positions} > {prev_tick} at slot={exp_slot}/cycle={exp_cycle}"
            )
            prev_tick = s_tick

        expected_cls = sol.truth_table[vec]
        if expected_cls is None:
            assert res["reply_valid"] == 0, f"Speculative reply emitted on erasure vec={vec:0{k}b}"
            assert res["erasure_abstain"] == 1, f"Missing ERASURE_ABSTAIN on vec={vec:0{k}b}"
            assert len(res["rxf_pushes"]) == 0, f"Spurious RX FIFO push on erasure vec={vec:0{k}b}"
            erasure_cnt += 1
        else:
            assert res["reply_valid"] == 1, f"Missing REPLY_VALID on valid vec={vec:0{k}b}"
            assert res["erasure_abstain"] == 0, f"Spurious ERASURE_ABSTAIN on valid vec={vec:0{k}b}"
            got_cls = res["xreg"] if compiled.alphabet.num_classes > 4 else (res["sym_b0"] | (res["sym_b1"] << 1))
            assert got_cls == expected_cls, (
                f"Misclassification on vec={vec:0{k}b}: got {got_cls}, expected {expected_cls}"
            )
            assert len(res["rxf_pushes"]) == 1, f"Expected 1 RX FIFO push on valid vec={vec:0{k}b}"
            decoded_cnt += 1
        assert res["cleared_after_strobe"], f"Outputs did not clear after strobe drop on vec={vec:0{k}b}"

    return {
        "passed": True,
        "mode": compiled.mode,
        "vectors_checked": 1 << k,
        "decoded_count": decoded_cnt,
        "erasure_count": erasure_cnt,
        "max_decision_slot": max_dec_slot,
        **csr_info,
    }


# =============================================================================
# 5. Top-Level Compilation Entry Point
# =============================================================================

def compile_waveform_classifier(
    alphabet: WaveformAlphabet,
    *,
    tid: int = 0,
    wheel: Sequence[int] = DEFAULT_WHEEL,
    t_div: int = 0,
    slots_per_tick: int = DEFAULT_SLOTS_PER_TICK,
    compile_bproto_check: bool = False,
) -> CompiledWaveformClassifier:
    """Synthesize minimal sample mask (or AmbiguityWitness) and compile to BRAAVOS v0.4.1 VLIW.

    Checks:
      - Exact `d >= min_distance` separation across all legal `+/-max_shift` shifts and boundaries
      - Strict integer validation of `tid` (`0..3`), `wheel` (`1..8` entries in `0..3`),
        `t_div` (`0..511`), `slots_per_tick >= 2`, and uniform circular issue-slot gaps
      - 128-word per-thread IMEM budget (`D.THREAD_CODE = 128`)
      - TDM wheel issue-slot budget (`slots_per_tick >= 2`, `d_min >= 3` zero-bubble wheel)
      - Independent CSR decoding and cycle-exact symbolic verification across all `2^k` vectors
    """
    tid_i, wheel_t, div_i, slots_i, _gaps, slot_gap, _step_clks, clks_per_tick = (
        _validate_classifier_timing(
            tid=tid,
            wheel=wheel,
            t_div=t_div,
            slots_per_tick=slots_per_tick,
        )
    )
    d_min = slot_gap
    issue_slot_feasible = (d_min >= 3) and (slots_i >= 2)

    solution = synthesize_minimal_sample_mask(alphabet)

    if solution.feasible:
        asm, peak_slots = _build_sparse_classifier_asm(alphabet, solution, slots_i, t_div=div_i)
        raw_words = asm.assemble() if len(asm._items) <= IMEM_WORD_LIMIT else []
        imem_words = len(asm._items)
        imem_feasible = (imem_words <= IMEM_WORD_LIMIT)
        if imem_feasible and issue_slot_feasible:
            mode = "SPARSE_SEC_CLASSIFIER"
            words = tuple(raw_words)
            words_u16 = tuple(asm.to_u16_words())
            labels = dict(asm.labels)
        else:
            # Fail-closed fallback to Erasure/Abstention Guard when IMEM or issue-slot budget exceeded
            guard_asm, _ = _build_erasure_guard_asm()
            mode = "ERASURE_ABSTENTION_GUARD"
            words = tuple(guard_asm.assemble())
            words_u16 = tuple(guard_asm.to_u16_words())
            labels = dict(guard_asm.labels)
            peak_slots = 3
    else:
        guard_asm, _ = _build_erasure_guard_asm()
        mode = "ERASURE_ABSTENTION_GUARD"
        words = tuple(guard_asm.assemble())
        words_u16 = tuple(guard_asm.to_u16_words())
        labels = dict(guard_asm.labels)
        imem_words = len(words)
        imem_feasible = (imem_words <= IMEM_WORD_LIMIT)
        peak_slots = 3

    asm_listing = _format_asm_listing(words, labels)
    bproto_source = _generate_bproto_source(
        alphabet,
        solution,
        mode=mode,
        wheel=wheel_t,
        t_div=div_i,
        slots_per_tick=slots_i,
    )

    bproto_compiled_words: Optional[int] = None
    if compile_bproto_check:
        try:
            from v02.compiler import compile_protocol

            compiled_bp = compile_protocol(bproto_source)
            bp_thr = next(iter(compiled_bp.threads.values()))
            bproto_compiled_words = len(bp_thr.words32)
        except Exception:
            # Unshared structured if/else in .bproto can exceed 128 words on deep k>=5 trees
            # where the DAG-shared V02Asm ROBDD fits comfortably inside 128 words.
            bproto_compiled_words = None

    csr_init_ops = _build_csr_init_ops(words_u16, tid=tid_i, wheel=wheel_t, t_div=div_i)

    budget = BudgetCheck(
        imem_words=imem_words,
        imem_limit=IMEM_WORD_LIMIT,
        imem_feasible=imem_feasible,
        wheel=wheel_t,
        t_div=div_i,
        slots_per_tick=slots_i,
        clks_per_tick=clks_per_tick,
        max_issue_slots_per_step=slots_i,
        issue_slot_feasible=issue_slot_feasible,
        peak_decision_slots=peak_slots,
        symbolic_verified=False,
    )

    compiled = CompiledWaveformClassifier(
        alphabet=alphabet,
        solution=solution,
        mode=mode,
        tid=tid_i,
        vliw_words=words,
        words_u16=words_u16,
        labels=labels,
        asm_listing=asm_listing,
        bproto_source=bproto_source,
        bproto_compiled_words=bproto_compiled_words,
        budget=budget,
        csr_init_ops=csr_init_ops,
    )

    # Run built-in exact symbolic VLIW verifier + independent CSR decode on assembled machine words
    sym = verify_vliw_classifier_symbolic(compiled)
    compiled.budget = BudgetCheck(
        imem_words=budget.imem_words,
        imem_limit=budget.imem_limit,
        imem_feasible=budget.imem_feasible,
        wheel=budget.wheel,
        t_div=budget.t_div,
        slots_per_tick=budget.slots_per_tick,
        clks_per_tick=budget.clks_per_tick,
        max_issue_slots_per_step=budget.max_issue_slots_per_step,
        issue_slot_feasible=budget.issue_slot_feasible,
        peak_decision_slots=budget.peak_decision_slots,
        symbolic_verified=bool(sym["passed"]),
    )
    return compiled
