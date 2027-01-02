#!/usr/bin/env python3
"""Regression tests for Phase 1 ECR fixes across BRAAVOS v0.4.1 optimizers & waveform classifier.

Covers:
  - H8: Waveform classifier strict input validation, exact circular wheel gaps,
        non-uniform wheel rejection, and independent CSR decode + sample-cycle verification
  - L4: Waveform classifier full error-correction radius enumeration (r = (d_min - 1) // 2)
  - M9: Fast parallel solver max_wheels validation and strict budget enforcement
  - M10: Fast parallel solver bounded feasibility vs exhaustive optimality telemetry
  - M11: Superoptimizer wheel enumeration & wheel_override constraint validation
  - L3: Advanced superoptimizer LaneSpec & front-door finite positive validation
  - L5: Advanced superoptimizer narrow exception handling & structured failure taxonomy
  - B1: Dead helper/parameter cleanup in fast_parallel_solver
"""

from __future__ import annotations

import inspect
import math
from unittest.mock import patch

import pytest

from v02.compiler import adv_superopt as A
from v02.compiler import fast_parallel_solver as FPS
from v02.compiler import waveform_classifier as W
from v02.compiler.superopt import enumerate_superopt_wheels
from v02.verif import bench_fasttri_native_v0312 as FT


# =============================================================================
# H8: Waveform Classifier Validation, Circular Gaps, and Independent CSR Decode
# =============================================================================

class TestH8WaveformClassifierTimingAndCSR:
    def _simple_alphabet(self) -> W.WaveformAlphabet:
        return W.WaveformAlphabet.from_dict("h8_probe", {"A": "000", "B": "111"}, max_shift=0)

    @pytest.mark.parametrize(
        "kwargs",
        [
            {"t_div": 65536},
            {"t_div": W.MAX_THREAD_DIV + 1},
            {"t_div": -1},
            {"t_div": True},
            {"t_div": False},
            {"t_div": 1.0},
            {"t_div": 0.5},
            {"wheel": [0, 1, 99]},
            {"wheel": [0, -1, 2]},
            {"wheel": [0, 4, 2]},
            {"wheel": [0, True, 2]},
            {"wheel": [0.0, 1, 2]},
            {"wheel": []},
            {"wheel": [0] * 9},
            {"wheel": [1, 2, 3]},  # tid=0 missing
            {"tid": 4},
            {"tid": -1},
            {"tid": True},
            {"tid": 0.0},
            {"slots_per_tick": 1},
            {"slots_per_tick": True},
            {"slots_per_tick": 2.0},
        ],
    )
    def test_h8_rejects_invalid_inputs_before_csr_packing(self, kwargs: dict) -> None:
        alph = self._simple_alphabet()
        with pytest.raises(ValueError):
            W.compile_waveform_classifier(alph, **kwargs)

    @pytest.mark.parametrize(
        "wheel",
        [
            [0, 1, 0, 2, 3],           # gaps (2, 3) for tid=0
            [0, 1, 2, 0, 1, 2, 3],     # gaps (3, 4) for tid=0
            [0, 0, 1, 2, 3],           # gaps (1, 4) for tid=0
        ],
    )
    def test_h8_rejects_non_uniform_circular_gaps(self, wheel: list) -> None:
        alph = self._simple_alphabet()
        with pytest.raises(ValueError, match="Non-uniform circular slot gaps"):
            W.compile_waveform_classifier(alph, wheel=wheel, t_div=0)

    def test_h8_circular_gap_budget_for_repeated_wheel(self) -> None:
        """For wheel=[0,1,2,0,1,2] at t_div=0, tid=0 has circular gap 3 clks -> 2 slots = 6 clks (not 12)."""
        alph = self._simple_alphabet()
        c = W.compile_waveform_classifier(alph, wheel=[0, 1, 2, 0, 1, 2], t_div=0, slots_per_tick=2)
        assert c.mode == "SPARSE_SEC_CLASSIFIER"
        assert c.budget.clks_per_tick == 6
        assert c.budget.issue_slot_feasible is True
        assert c.budget.symbolic_verified is True

        sym = W.verify_vliw_classifier_symbolic(c)
        assert sym["passed"] is True
        assert sym["csr_verified"] is True
        assert sym["decoded_wheel"] == (0, 1, 2, 0, 1, 2)
        assert sym["decoded_t_div"] == 0
        assert sym["decoded_circular_gaps"] == (3, 3)
        assert sym["decoded_slot_gap"] == 3
        assert sym["decoded_step_clks"] == 3
        assert sym["decoded_clks_per_tick"] == 6

    @pytest.mark.parametrize("t_div", [0, 1, 3, 7, 511])
    def test_h8_supported_dividers_verify_exact_sample_cycles(self, t_div: int) -> None:
        alph = self._simple_alphabet()
        c = W.compile_waveform_classifier(alph, wheel=[0, 1, 2, 0, 1, 2], t_div=t_div, slots_per_tick=2)
        assert c.mode == "SPARSE_SEC_CLASSIFIER"
        assert c.budget.t_div == t_div
        assert c.budget.clks_per_tick == 3 * (1 + t_div) * 2
        assert c.budget.symbolic_verified is True
        sym = W.verify_vliw_classifier_symbolic(c)
        assert sym["decoded_t_div"] == t_div
        assert sym["decoded_clks_per_tick"] == 3 * (1 + t_div) * 2

    def test_h8_independent_csr_decode_detects_tampering(self) -> None:
        alph = self._simple_alphabet()
        c = W.compile_waveform_classifier(alph, wheel=[0, 1, 2, 3], t_div=2, slots_per_tick=2)

        # Tamper T_DIV in csr_init_ops
        addr_div = W.D.thr_csr(0, W.D.T_DIV)
        tampered_div = tuple((a, (9 if a == addr_div else d)) for a, d in c.csr_init_ops)
        c.csr_init_ops = tampered_div
        with pytest.raises(ValueError, match="T_DIV"):
            W.verify_vliw_classifier_symbolic(c)

        # Tamper TDM_WHEEL0 in csr_init_ops
        c2 = W.compile_waveform_classifier(alph, wheel=[0, 1, 2, 3], t_div=0, slots_per_tick=2)
        addr_w0 = W.D.csr_addr(W.D.TDM_WHEEL0)
        c2.csr_init_ops = tuple((a, (0x4444 if a == addr_w0 else d)) for a, d in c2.csr_init_ops)
        with pytest.raises(ValueError, match="wheel"):
            W.verify_vliw_classifier_symbolic(c2)

    def test_h8_build_csr_init_ops_rejects_invalid_direct_calls(self) -> None:
        with pytest.raises(ValueError):
            W._build_csr_init_ops((0, 0), tid=0, wheel=[0, 1, 99], t_div=0)
        with pytest.raises(ValueError):
            W._build_csr_init_ops((0, 0), tid=0, wheel=[0, 1, 2, 3], t_div=65536)


# =============================================================================
# L4: Waveform Classifier Full Error-Correction Radius Enumeration
# =============================================================================

class TestL4WaveformCorrectionRadius:
    def test_l4_radius_3_covers_all_128_vectors(self) -> None:
        """Appendix A probe: min_distance=7 (r=3) on complementary 7-bit words covers all 128 vectors."""
        alph = W.WaveformAlphabet.from_dict("r3_probe", {"A": "0" * 7, "B": "1" * 7}, max_shift=0, min_distance=7)
        sol = W.synthesize_minimal_sample_mask(alph)
        assert sol.feasible is True
        assert sol.sample_count == 7
        assert sol.achieved_min_distance == 7
        assert sol.covered_vectors == 128
        assert sol.erasure_vectors == 0
        assert len(sol.truth_table) == 128

        # Exhaustively check every 7-bit vector against exact majority / Hamming-3 ball decoding
        for vec in range(128):
            expected_cls = 0 if vec.bit_count() <= 3 else 1
            assert sol.truth_table[vec] == expected_cls

    def test_l4_radius_2_covers_all_32_vectors(self) -> None:
        alph = W.WaveformAlphabet.from_dict("r2_probe", {"A": "0" * 5, "B": "1" * 5}, max_shift=0, min_distance=5)
        sol = W.synthesize_minimal_sample_mask(alph)
        assert sol.feasible is True
        assert sol.covered_vectors == 32
        assert sol.erasure_vectors == 0
        for vec in range(32):
            expected_cls = 0 if vec.bit_count() <= 2 else 1
            assert sol.truth_table[vec] == expected_cls

    def test_l4_preserves_single_error_min_distance_3_behavior(self) -> None:
        alph = W.WaveformAlphabet.from_dict(
            "r1_4sym",
            {
                "0": "0000000000000000",
                "1": "1111111110000000",
                "START": "0000001111111111",
                "END": "1111110001111111",
            },
            max_shift=1,
            min_distance=3,
        )
        sol = W.synthesize_minimal_sample_mask(alph)
        assert sol.feasible is True
        assert sol.sample_count == 5
        assert sol.covered_vectors == 24
        assert sol.erasure_vectors == 8


# =============================================================================
# M9, M10, B1: Fast Parallel Solver Budget, Optimality Telemetry, and Cleanup
# =============================================================================

class TestM9M10B1FastParallelSolver:
    @pytest.mark.parametrize("bad_budget", [0, -1, -100, True, False, 1.5, 0.0, "10"])
    def test_m9_rejects_invalid_max_wheels(self, bad_budget: object) -> None:
        """Appendix A probe: max_wheels=0, negative, bool, float must raise ValueError."""
        t0 = FT.MixedLaneTask("audit", 0)
        with pytest.raises(ValueError):
            FPS.solve_fast_parallel_group([t0], max_wheels=bad_budget)  # type: ignore[arg-type]
        with pytest.raises(ValueError):
            FPS.solve_subset([t0], [0], max_wheels=bad_budget)  # type: ignore[arg-type]

    def test_m9_honors_max_wheels_in_solve_subset_and_group(self) -> None:
        tasks4 = [FT.MixedLaneTask(f"m9_{i}", i) for i in range(4)]

        sub_lim = FPS.solve_subset(tasks4, [0, 1, 2, 3], max_wheels=12)
        assert sub_lim is not None
        assert len(sub_lim) == 6
        assert sub_lim.wheels_examined == 12
        assert sub_lim.budget_exhausted is True
        assert sub_lim.termination_reason == "budget_exhausted"
        assert sub_lim.optimality_status == "budget_bounded"

        grp_lim = FPS.solve_fast_parallel_group(tasks4, max_wheels=15)
        assert grp_lim.wheels_examined <= 15
        assert grp_lim.budget_exhausted is True
        assert grp_lim.termination_reason == "budget_exhausted"
        assert grp_lim.optimality_status == "budget_bounded"

        # Solo search with max_wheels=1 covers the entire 1-wheel solo space without exhaustion
        t_solo = FT.MixedLaneTask("solo_ok", 0)
        r_solo = FPS.solve_fast_parallel_group([t_solo], max_wheels=1)
        assert r_solo.wheels_examined == 1
        assert r_solo.budget_exhausted is False

    def test_m9_budget_bounded_fallback_subset_search(self) -> None:
        """Even when full group fails and triggers solo/subset fallback, total wheels stay <= max_wheels."""
        # Create a 3-lane group where lane 0 is impossible (1 ns period) so fallback triggers
        t_imp = FT.MixedLaneTask("imp", 10)
        t_imp.T = 1.0
        t_imp.feat = 1.0
        t1 = FT.MixedLaneTask("ok1", 1)
        t2 = FT.MixedLaneTask("ok2", 2)
        tasks = [t_imp, t1, t2]

        # 3-lane space has 1119 wheels; budget 1125 allows full (1119) + 3 solo (3) + 3 wheels of 2-lane subset
        res = FPS.solve_fast_parallel_group(tasks, max_wheels=1125)
        assert res.wheels_examined <= 1125
        assert res.budget_exhausted is True
        assert res.termination_reason == "budget_exhausted"
        assert res.optimality_status == "budget_bounded"

    def test_m10_preserves_canonical_wheel_counts(self) -> None:
        counts = [len(FPS._all_wheels_with_cgs(k, 8)[0]) for k in (1, 2, 3, 4)]
        assert counts == [1, 77, 1119, 6620]

    def test_m10_distinguishes_early_stop_from_exhaustive_optimality(self) -> None:
        dpll_tasks = [
            t
            for i in range(60)
            for t in [FT.MixedLaneTask(f"m10_{i}", i)]
            if FPS._is_dpll_eligible(t) and t.T >= 120.0
        ][:2]
        assert len(dpll_tasks) == 2

        r_fast = FPS.solve_fast_parallel_group(dpll_tasks, exhaustive=False, early_stop_margin_ns=10.0)
        r_exh = FPS.solve_fast_parallel_group(dpll_tasks, exhaustive=True)

        assert r_fast.whole_group_solved is True
        assert r_fast.termination_reason == "early_stop_margin"
        assert r_fast.optimality_status == "feasible_early_stop"
        assert r_fast.budget_exhausted is False

        assert r_exh.whole_group_solved is True
        assert r_exh.termination_reason == "exhaustive_complete"
        assert r_exh.optimality_status == "exhaustive_optimal"
        assert r_exh.budget_exhausted is False
        assert r_exh.wheels_examined > r_fast.wheels_examined

        # Exhaustive solution must have rank >= bounded early-stop solution
        fast_min_m = min(r_fast.margins_ns.values())
        exh_min_m = min(r_exh.margins_ns.values())
        assert exh_min_m >= fast_min_m - 1e-6

    def test_m10_infeasible_status_on_empty_tasks(self) -> None:
        res = FPS.solve_fast_parallel_group([])
        assert res.whole_group_solved is False
        assert res.compiled is None
        assert res.wheels_examined == 0
        assert res.budget_exhausted is False
        assert res.termination_reason == "no_feasible_wheel"
        assert res.optimality_status == "infeasible"

    def test_b1_dead_helper_and_param_removed(self) -> None:
        assert not hasattr(FPS, "_generate_wheels_for_group")
        assert "allow_wait60" not in inspect.signature(FPS._emit_step_words).parameters


# =============================================================================
# M11: Superoptimizer Wheel Enumeration & Override Validation
# =============================================================================

class TestM11SuperoptWheelValidation:
    def test_m11_appendix_a_probes_raise_value_error(self) -> None:
        with pytest.raises(ValueError, match="active_tids"):
            enumerate_superopt_wheels([4])
        with pytest.raises(ValueError, match="exact int"):
            enumerate_superopt_wheels([0], wheel_override=[0.9])  # type: ignore[list-item]
        with pytest.raises(ValueError, match="explicit_max_gap"):
            enumerate_superopt_wheels([0, 1], wheel_override=[0, 0, 1], explicit_max_gap={1: 2})

    @pytest.mark.parametrize(
        "args,kwargs,match_pat",
        [
            (([True],), {}, "exact int"),
            (([0.0],), {}, "exact int"),
            (([-1],), {}, "0..3"),
            (([0],), {"wheel_override": [True]}, "exact int"),
            (([0],), {"wheel_override": [4]}, "0..3"),
            (([0],), {"wheel_override": []}, "wheel length"),
            (([0],), {"wheel_override": [0] * 9}, "wheel length"),
            (([0, 1],), {"wheel_override": [0, 0, 0]}, "missing"),
            (([0, 1],), {"wheel_override": [0, 0, 0, 1], "explicit_shares": {1: 0.5}}, "explicit_shares"),
            (([0, 1],), {"wheel_override": [0, 1, 2, 3], "max_len": 3}, "wheel length"),
        ],
    )
    def test_m11_rejects_invalid_tids_and_overrides_with_reason(
        self, args: tuple, kwargs: dict, match_pat: str
    ) -> None:
        with pytest.raises(ValueError, match=match_pat):
            enumerate_superopt_wheels(*args, **kwargs)

    def test_m11_accepts_valid_override_satisfying_all_constraints(self) -> None:
        got = enumerate_superopt_wheels(
            [0, 1],
            wheel_override=[0, 1],
            explicit_shares={0: 0.5, 1: 0.5},
            explicit_max_gap={0: 2, 1: 2},
        )
        assert got == [[0, 1]]


# =============================================================================
# L3 & L5: Advanced Superoptimizer Finite Inputs & Narrow Exception Handling
# =============================================================================

class TestL3AndL5AdvSuperopt:
    @pytest.mark.parametrize("bad_period", [float("nan"), float("inf"), float("-inf"), 0, 0.0, -10.0, True, False])
    def test_l3_lane_spec_rejects_nonfinite_nonpositive_or_bool_period(self, bad_period: object) -> None:
        """Appendix A probe: LaneSpec('async', 'tx', float('nan')) must raise ValueError before shortest_ns."""
        with pytest.raises(ValueError):
            A.LaneSpec("async", "tx", bad_period)  # type: ignore[arg-type]

    @pytest.mark.parametrize(
        "kwargs",
        [
            {"shortest_ns": float("nan")},
            {"shortest_ns": float("inf")},
            {"shortest_ns": 0.0},
            {"shortest_ns": -1.0},
            {"shortest_ns": True},
            {"rx_jitter_budget": float("nan")},
            {"rx_jitter_budget": float("inf")},
            {"rx_jitter_budget": -0.1},
            {"rx_jitter_budget": 1.0},
            {"rx_jitter_budget": True},
            {"duty_ratio": float("nan")},
            {"duty_ratio": 0.0},
            {"duty_ratio": 1.0},
            {"duty_ratio": True},
            {"n_bits": 0},
            {"n_bits": True},
            {"spi_mode": 4},
        ],
    )
    def test_l3_lane_spec_rejects_invalid_timing_fields(self, kwargs: dict) -> None:
        with pytest.raises(ValueError):
            A.LaneSpec("async", "tx", 50.0, **kwargs)

    @pytest.mark.parametrize(
        "raw",
        [
            {"family": "async", "direction": "tx", "period_clks": float("nan")},
            {"family": "async", "direction": "tx", "period_clks": True},
            {"family": "async", "direction": "tx", "T_ns": float("inf")},
            {"family": "async", "direction": "tx", "shortest_ns": -5.0},
            {"family": "async", "direction": "tx"},  # missing timing field
        ],
    )
    def test_l3_lane_spec_from_any_rejects_invalid_dicts(self, raw: dict) -> None:
        with pytest.raises(ValueError):
            A.LaneSpec.from_any(raw)

    def test_l3_synthesizers_reject_nonfinite_period_clks(self) -> None:
        for bad in (float("nan"), float("inf"), -1.0, True):
            with pytest.raises(ValueError):
                A.synthesize_adversarial_rx(bad, verify_z3=False)  # type: ignore[arg-type]
            with pytest.raises(ValueError):
                A.synthesize_adversarial_tx(bad, verify_z3=False)  # type: ignore[arg-type]

    def test_l3_valid_lane_spec_computes_finite_shortest_ns(self) -> None:
        sp = A.LaneSpec("async", "tx", 60.0)
        assert math.isfinite(sp.shortest_ns or 0.0)
        assert math.isclose(sp.shortest_ns or 0.0, 1000.0, rel_tol=1e-9)

    @pytest.mark.parametrize("exc_cls", [TypeError, AttributeError, KeyError, NameError])
    def test_l5_rx_and_tx_propagate_implementation_bugs(self, exc_cls: type) -> None:
        with patch.object(A, "extract_rx_sample_schedule", side_effect=exc_cls("synthetic bug")):
            with pytest.raises(exc_cls, match="synthetic bug"):
                A.synthesize_adversarial_rx(50.0, verify_z3=False)

        with patch.object(A, "extract_tx_edge_schedule", side_effect=exc_cls("synthetic tx bug")):
            with pytest.raises(exc_cls, match="synthetic tx bug"):
                A.synthesize_adversarial_tx(50.0, verify_z3=False)

    def test_l5_expected_infeasibility_caught_and_counted(self) -> None:
        with patch.object(
            A, "extract_rx_sample_schedule", side_effect=A.CandidateInfeasibleError("no samples")
        ):
            with pytest.raises(A.CandidateInfeasibleError, match="infeasible"):
                A.synthesize_adversarial_rx(50.0, verify_z3=False)

        with patch.object(
            A, "extract_tx_edge_schedule", side_effect=A.SolverTimeoutError("sim timeout")
        ):
            with pytest.raises(A.CandidateInfeasibleError, match="timeout"):
                A.synthesize_adversarial_tx(50.0, verify_z3=False)

    def test_l5_joint_bundle_distinguishes_infeasible_timeout_and_bug(self) -> None:
        specs = [A.LaneSpec("async", "tx", 60.0, name="t0")]

        # Expected timeout -> structured failure_reason="timeout"
        with patch.object(A, "synthesize_adversarial_tx", side_effect=A.SolverTimeoutError("timed out")):
            res = A.synthesize_joint_4thread_bundle(specs, verify_z3=False)
            assert res.feasible is False
            assert res.thread_programs[0]["failure_reason"] == "timeout"

        # Expected solver unavailable -> structured failure_reason="solver_unavailable"
        with patch.object(A, "synthesize_adversarial_tx", side_effect=A.SolverUnavailableError("no z3")):
            res = A.synthesize_joint_4thread_bundle(specs, verify_z3=False)
            assert res.feasible is False
            assert res.thread_programs[0]["failure_reason"] == "solver_unavailable"

        # Unexpected internal bug -> MUST propagate!
        with patch.object(A, "synthesize_adversarial_tx", side_effect=TypeError("internal bug")):
            with pytest.raises(TypeError, match="internal bug"):
                A.synthesize_joint_4thread_bundle(specs, verify_z3=False)
