#!/usr/bin/env python3
"""Model-Based Hardware Fault Diagnosis Autonomous Demo on Frozen v0.3.3 Silicon (BRAAVOS v0.3.8).

Live `iverilog` + `cocotb` verification on unmodified `tt_um_lucasew0_braavos_v02`
RTL (+ behavioral IHP 512x16 SRAM macros at 60 MHz) implementing a de Kleer & Williams
General Diagnostic Engine (GDE) with adaptive Shannon information-gain probe selection
and closed-loop "Diagnose -> Self-Heal -> Verify" on frozen silicon:

  1. Simulated External Multi-Interface Peripheral with 12 Ground-Truth States:
       - HEALTHY            : Nominal SPI Mode 0 / I2C / UART peripheral
       - WRONG_CPOL         : Peripheral expects SPI Mode 2 (CPOL=1, CPHA=0)
       - WRONG_CPHA         : Peripheral expects SPI Mode 1 (CPOL=0, CPHA=1)
       - BIT_ORDER_LSB      : Peripheral shifts SPI bytes LSB-first
       - STUCK_LOW_SDA      : Hung I2C target holds open-drain SDA permanently LOW
       - SWAPPED_WIRES      : Physical SCLK <-> CSN wire swap on 4-wire SPI cable
       - DROPPED_CLOCK_EDGE : Missing 4th SCLK rising edge in Byte 0 (7 clocks seen vs 8)
       - BAUD_DRIFT_FAST    : Async UART TX clock running +15% fast (52 vs 60 clks/bit)
       - BAUD_DRIFT_SLOW    : Async UART TX clock running -13% slow (69 vs 60 clks/bit)
       - CRC_BIT_FLIP       : Single-bit corruption on SPI CRC byte (caught by HW CRC0)
       - MISSING_PULLUP     : Open-drain SDA lacks external pull-up (fails to return HIGH)
       - SHORTED_HIGH_MISO  : MISO pin permanently shorted to VDD (reads 0xFF)

  2. Six Real BRAAVOS Hardware Diagnostic Probes (executed live on frozen v0.3.3 RTL):
       - P1: Open-drain idle & release sense (Thread 1 strict OD + PIN_OBS)
       - P2: Baseline SPI Mode 0 echo + wire-speed Hardware CRC0 RX tap (Thread 0 + CRC0)
       - P3: Adaptive SPI CPOL/CPHA sweep across Mode 1, Mode 2, Mode 3 (Thread 0 + CRC0)
       - P4: Hardware LSB-first shift (T_SHIFT[8]=1) & 9-clock edge-count calibration (Thread 0)
       - P5: Hardware Pin-Crossbar (CSR_PINSEL_BASE) permutation sweep (Thread 0 + PINSEL)
       - P6: Async UART bit-period measurement via 60 MHz RLE Logic Analyzer (Thread 2 + SRAM #4,
             detecting both fast `< nom * 0.94` and slow `> nom * 1.06` baud drift)

  3. Adaptive Shannon Information-Gain Selection:
       - At each step, selects p* = argmax_p I(H; O_p) over active hypotheses H until
         posterior entropy reaches 0.0 bits, reducing mean probes from 6.00 (exhaustive)
         to 2.42 (max 4) with 12/12 (100%) exact localization accuracy and 0 false diagnoses.

  4. Closed-Loop "Diagnose -> Self-Heal -> Verify" (3 Single Faults + 2 Multi-Fault Pairs + sigrok-cli):
       - WRONG_CPHA    -> Switch Thread 0 to SPI Mode 1 -> verify fresh transaction via sigrok-cli -P spi
       - STUCK_LOW_SDA -> Run NXP UM10204 9-SCL recovery + STOP -> verify fresh I2C write via sigrok-cli -P i2c
       - SWAPPED_WIRES -> Reprogram CSR_PINSEL_BASE (zero VLIW reload!) -> verify fresh SPI via sigrok-cli -P spi
       - Iterative Multi-Fault (2 simultaneous faults at once):
           * WRONG_CPHA + STUCK_LOW_SDA (Pass 1 repair -> Pass 2 repair -> Pass 3 HEALTHY + sigrok-cli)
           * SWAPPED_WIRES + WRONG_CPHA (Pass 1 repair -> Pass 2 repair -> Pass 3 HEALTHY + sigrok-cli)

Usage:
  python3 v02/verif/test_fault_diagnosis_v038.py
  pytest -v v02/verif/test_fault_diagnosis_v038.py
"""

from __future__ import annotations

import atexit
import concurrent.futures
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_V01_SW_DIR = _REPO_ROOT / "sw"
_RTL_DIR = _V02_DIR / "rtl"
_V01_SRC = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"

for _p in (str(_THIS_DIR), str(_SW_DIR), str(_V01_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402

WORK_DIR = Path(tempfile.gettempdir()) / "v038_fault_diagnosis"
RESULTS_JSON = _THIS_DIR / "results" / "fault_diagnosis_v038.json"
SYS_CLK_HZ = 60_000_000
CLK_NS = 1_000_000_000.0 / SYS_CLK_HZ
SIGROK_CLI = shutil.which("sigrok-cli") or "/usr/bin/sigrok-cli"

# =============================================================================
# Pin Assignments & Protocol Constants
# =============================================================================
# SPI bus on uio[0..3] (nominal)
PIN_SPI_MOSI = 0
PIN_SPI_SCLK = 1
PIN_SPI_MISO = 2
PIN_SPI_CSN = 3
# Open-drain I2C bus on uio[4..5]
PIN_I2C_SCL = 4
PIN_I2C_SDA = 5
# Async UART test channel on uio[6..7]
PIN_UART_TX = 6   # Peripheral -> BRAAVOS (captured by 60 MHz RLE Logic Analyzer)
PIN_UART_REQ = 7  # BRAAVOS -> Peripheral active-low frame request

SPI_DIV = 2       # 12 clks/half-bit (2.5 MHz SPI at 60 MHz sysclk, >2-FF sync margin)
I2C_DIV = 5       # 24 clks/step (500 kHz I2C in sim, clean open-drain edges)

# Non-palindrome SPI probe and fresh post-heal verification payloads
SPI_PROBE_TX = [0xB2, 0x59, 0x00]
SPI_HEAL_TX = [0xC6, 0x39, 0x00]
SPI_RESP_HDR = 0x54
SPI_ECHO_XOR = 0x61

I2C_TARGET_ADDR = 0x50
I2C_HEAL_DATA = [0xA5, 0x3C]

# UART sync frame parameters (8N1 0x55: alternating 1-bit edges for exact RLE timing)
UART_NOMINAL_CLKS_PER_BIT = 60   # 1.000 Mbps at 60 MHz
UART_FAST_CLKS_PER_BIT = 52      # +15.38% fast (1.154 Mbps) -> period < nom * 0.94
UART_SLOW_CLKS_PER_BIT = 69      # -13.04% slow (0.870 Mbps) -> period > nom * 1.06
UART_TEST_BYTE = 0x55            # 0b01010101 -> every bit toggles (Start=0,1,0,1,0,1,0,1,0,Stop=1)

# 12 Ground-Truth Peripheral Fault States
FAULT_STATES: Tuple[str, ...] = (
    "HEALTHY",
    "WRONG_CPOL",
    "WRONG_CPHA",
    "BIT_ORDER_LSB",
    "STUCK_LOW_SDA",
    "SWAPPED_WIRES",
    "DROPPED_CLOCK_EDGE",
    "BAUD_DRIFT_FAST",
    "BAUD_DRIFT_SLOW",
    "CRC_BIT_FLIP",
    "MISSING_PULLUP",
    "SHORTED_HIGH_MISO",
)

RECOVERABLE_FAULTS: Tuple[str, ...] = (
    "WRONG_CPHA",
    "STUCK_LOW_SDA",
    "SWAPPED_WIRES",
)

# Simultaneous 2-fault combinations for closed-loop iterative diagnose -> heal -> re-diagnose -> verify
MULTI_FAULT_SCENARIOS: Dict[str, Tuple[str, ...]] = {
    "WRONG_CPHA_AND_STUCK_LOW_SDA": ("WRONG_CPHA", "STUCK_LOW_SDA"),
    "SWAPPED_WIRES_AND_WRONG_CPHA": ("SWAPPED_WIRES", "WRONG_CPHA"),
}

# Candidate master-wire swap maps for Hardware Pin-Crossbar (PINSEL) Probe P5:
# Tuple maps logical (MOSI, SCLK, MISO, CSN) -> physical uio[0..3]
XBAR_SWAP_CANDIDATES: Dict[str, Tuple[int, int, int, int]] = {
    "SWAP_SCLK_CSN": (0, 3, 2, 1),
    "SWAP_MOSI_SCLK": (1, 0, 2, 3),
    "SWAP_MOSI_CSN": (3, 1, 2, 0),
}
GROUND_TRUTH_SWAP_KEY = "SWAP_SCLK_CSN"

PROBE_IDS: Tuple[str, ...] = ("P1", "P2", "P3", "P4", "P5", "P6")
PROBE_DESCRIPTIONS: Dict[str, str] = {
    "P1": "Open-drain idle & release sense (Thread 1 OD + PIN_OBS)",
    "P2": "Baseline SPI Mode 0 echo + live HW CRC0 check (Thread 0 + CRC0)",
    "P3": "Adaptive SPI CPOL/CPHA sweep across Mode 1, 2, 3 (Thread 0 + CRC0)",
    "P4": "Hardware LSB-first (T_SHIFT[8]=1) & 9-clock edge-count calibration (Thread 0)",
    "P5": "Hardware Pin-Crossbar (CSR_PINSEL_BASE) permutation sweep (Thread 0 + PINSEL)",
    "P6": "Async UART edge-period measurement via 60 MHz RLE Logic Analyzer (SRAM #4, fast & slow drift)",
}


def crc8_smbus(data: Sequence[int]) -> int:
    """Reference CRC-8 SMBus (poly 0x07, init 0x00, normal MSB-first)."""
    crc = 0x00
    for byte in data:
        for i in range(7, -1, -1):
            fb = ((crc >> 7) ^ ((byte >> i) & 1)) & 1
            crc = ((crc << 1) ^ (0x07 if fb else 0x00)) & 0xFF
    return crc


def expected_spi_response(tx_bytes: Sequence[int]) -> List[int]:
    """Deterministic 3-byte peripheral response: [HDR, tx[0]^0x61, CRC8(HDR, tx[0]^0x61)]."""
    r0 = SPI_RESP_HDR
    r1 = (tx_bytes[0] ^ SPI_ECHO_XOR) & 0xFF
    r2 = crc8_smbus([r0, r1])
    return [r0, r1, r2]


SPI_PROBE_EXPECTED_RX = expected_spi_response(SPI_PROBE_TX)
SPI_HEAL_EXPECTED_RX = expected_spi_response(SPI_HEAL_TX)
SPI_EDGECAL_EXPECTED_B1 = (0xFF ^ SPI_ECHO_XOR) & 0xFF
SPI_EDGECAL_EXPECTED_B2 = crc8_smbus([SPI_RESP_HDR, SPI_EDGECAL_EXPECTED_B1])
assert crc8_smbus(SPI_PROBE_EXPECTED_RX) == 0
assert crc8_smbus(SPI_HEAL_EXPECTED_RX) == 0


# =============================================================================
# Model-Based Fault Signature Library & Pure Shannon Information-Gain GDE
# =============================================================================
# Internal GDE hypotheses: uniform 1/12 prior per fault class, with SWAPPED_WIRES
# naturally refined over the 3 master-wire swap configurations (1/36 each) so
# pure Shannon IG selects P5 (PINSEL sweep) to localize the exact swap for repair.
GDE_HYPOTHESES: List[Tuple[str, str, float]] = [
    ("HEALTHY", "HEALTHY", 1.0 / 12.0),
    ("WRONG_CPOL", "WRONG_CPOL", 1.0 / 12.0),
    ("WRONG_CPHA", "WRONG_CPHA", 1.0 / 12.0),
    ("BIT_ORDER_LSB", "BIT_ORDER_LSB", 1.0 / 12.0),
    ("STUCK_LOW_SDA", "STUCK_LOW_SDA", 1.0 / 12.0),
    ("SWAPPED_WIRES:SWAP_SCLK_CSN", "SWAPPED_WIRES", 1.0 / 36.0),
    ("SWAPPED_WIRES:SWAP_MOSI_SCLK", "SWAPPED_WIRES", 1.0 / 36.0),
    ("SWAPPED_WIRES:SWAP_MOSI_CSN", "SWAPPED_WIRES", 1.0 / 36.0),
    ("DROPPED_CLOCK_EDGE", "DROPPED_CLOCK_EDGE", 1.0 / 12.0),
    ("BAUD_DRIFT_FAST", "BAUD_DRIFT_FAST", 1.0 / 12.0),
    ("BAUD_DRIFT_SLOW", "BAUD_DRIFT_SLOW", 1.0 / 12.0),
    ("CRC_BIT_FLIP", "CRC_BIT_FLIP", 1.0 / 12.0),
    ("MISSING_PULLUP", "MISSING_PULLUP", 1.0 / 12.0),
    ("SHORTED_HIGH_MISO", "SHORTED_HIGH_MISO", 1.0 / 12.0),
]


def build_fault_signature_table() -> Dict[str, Dict[str, str]]:
    """Return deterministic model predictions M[hypothesis_id][probe_id] -> expected outcome."""
    table: Dict[str, Dict[str, str]] = {}
    for hid, fault_cls, _ in GDE_HYPOTHESES:
        sig = {
            "P1": "OD_OK",
            "P2": "SPI_M0_PASS",
            "P3": "MODE_SWEEP_FAIL",
            "P4": "P4_FAIL",
            "P5": "XBAR_FAIL",
            "P6": "BAUD_NOMINAL",
        }
        if fault_cls == "STUCK_LOW_SDA":
            sig["P1"] = "SDA_STUCK_LOW"
        elif fault_cls == "MISSING_PULLUP":
            sig["P1"] = "NO_PULLUP_RETURN"
        elif fault_cls == "SHORTED_HIGH_MISO":
            sig["P2"] = "MISO_STUCK_FF"
        elif fault_cls == "CRC_BIT_FLIP":
            sig["P2"] = "CRC_FAIL_PAYLOAD_OK"
        elif fault_cls == "WRONG_CPHA":
            sig["P2"] = "SPI_M0_FAIL"
            sig["P3"] = "MODE1_PASS"
        elif fault_cls == "WRONG_CPOL":
            sig["P2"] = "SPI_M0_FAIL"
            sig["P3"] = "MODE2_PASS"
        elif fault_cls == "BIT_ORDER_LSB":
            sig["P2"] = "SPI_M0_FAIL"
            sig["P4"] = "LSB_PASS"
        elif fault_cls == "DROPPED_CLOCK_EDGE":
            sig["P2"] = "SPI_M0_FAIL"
            sig["P4"] = "DROPPED_EDGE_CONFIRMED"
        elif fault_cls == "SWAPPED_WIRES":
            swap_key = hid.split(":", 1)[1]
            sig["P2"] = "SPI_M0_FAIL"
            sig["P5"] = f"XBAR_{swap_key}"
        elif fault_cls == "BAUD_DRIFT_FAST":
            sig["P6"] = "BAUD_FAST"
        elif fault_cls == "BAUD_DRIFT_SLOW":
            sig["P6"] = "BAUD_SLOW"
        table[hid] = sig
    return table


FAULT_SIGNATURES = build_fault_signature_table()


def shannon_entropy(weights: Dict[str, float]) -> float:
    """Compute Shannon entropy H(P) in bits for a normalized probability distribution."""
    total = sum(weights.values())
    if total <= 0.0:
        return 0.0
    h = 0.0
    for w in weights.values():
        if w > 0.0:
            p = w / total
            h -= p * math.log2(p)
    return h


class AdaptiveDiagnosticEngine:
    """de Kleer & Williams GDE-inspired adaptive information-gain hardware fault diagnostician."""

    def __init__(self) -> None:
        self.belief: Dict[str, float] = {hid: w for hid, _, w in GDE_HYPOTHESES}
        self.cls_map: Dict[str, str] = {hid: cls for hid, cls, _ in GDE_HYPOTHESES}
        self.used_probes: List[str] = []
        self.trace: List[Dict[str, Any]] = []

    def entropy(self) -> float:
        return shannon_entropy(self.belief)

    def active_hypotheses(self) -> List[str]:
        return [hid for hid, w in self.belief.items() if w > 0.0]

    def active_fault_classes(self) -> List[str]:
        seen: List[str] = []
        for hid in self.active_hypotheses():
            cls = self.cls_map[hid]
            if cls not in seen:
                seen.append(cls)
        return seen

    def probe_information_gain(self, probe_id: str) -> float:
        """Compute exact mutual information I(H; O_p) = H(H) - sum_o P(o) H(H | O_p = o)."""
        h_prior = self.entropy()
        total = sum(self.belief.values())
        if total <= 0.0 or h_prior <= 1e-12:
            return 0.0
        buckets: Dict[str, Dict[str, float]] = {}
        for hid, w in self.belief.items():
            if w <= 0.0:
                continue
            out = FAULT_SIGNATURES[hid][probe_id]
            buckets.setdefault(out, {})[hid] = w
        cond_h = 0.0
        for sub in buckets.values():
            p_o = sum(sub.values()) / total
            cond_h += p_o * shannon_entropy(sub)
        return max(0.0, h_prior - cond_h)

    def select_next_probe(self) -> Tuple[Optional[str], Dict[str, float]]:
        """Select probe p* = argmax_p I(H; O_p) across unused probes."""
        candidates = [p for p in PROBE_IDS if p not in self.used_probes]
        ig_map = {p: round(self.probe_information_gain(p), 6) for p in candidates}
        if not candidates or len(self.active_hypotheses()) <= 1:
            return None, ig_map
        # Deterministic tie-break by probe order (P1..P6)
        best_p = max(candidates, key=lambda p: (ig_map[p], -PROBE_IDS.index(p)))
        if ig_map[best_p] <= 1e-12:
            return None, ig_map
        return best_p, ig_map

    def update(self, probe_id: str, observed_outcome: str, ig_map: Dict[str, float], telemetry: Dict[str, Any]) -> None:
        """Bayesian zero/one consistency filter against the fault signature model."""
        prior_h = self.entropy()
        prior_classes = self.active_fault_classes()
        self.used_probes.append(probe_id)

        new_belief: Dict[str, float] = {}
        for hid, w in self.belief.items():
            if w > 0.0 and FAULT_SIGNATURES[hid][probe_id] == observed_outcome:
                new_belief[hid] = w
        total = sum(new_belief.values())
        if total <= 0.0:
            raise RuntimeError(
                f"Model inconsistency on probe {probe_id}: observed '{observed_outcome}' "
                f"eliminated all remaining hypotheses {self.active_hypotheses()}"
            )
        self.belief = {hid: w / total for hid, w in new_belief.items()}
        post_h = self.entropy()
        self.trace.append({
            "step": len(self.trace) + 1,
            "prior_entropy_bits": round(prior_h, 4),
            "prior_active_faults": prior_classes,
            "candidate_ig_bits": ig_map,
            "selected_probe": probe_id,
            "selected_probe_desc": PROBE_DESCRIPTIONS[probe_id],
            "selected_ig_bits": round(ig_map.get(probe_id, 0.0), 4),
            "observed_outcome": observed_outcome,
            "hardware_telemetry": telemetry,
            "posterior_entropy_bits": round(post_h, 4),
            "posterior_active_faults": self.active_fault_classes(),
            "posterior_hypotheses": self.active_hypotheses(),
        })

    def diagnosed(self) -> Tuple[str, str]:
        """Return (fault_class, exact_hypothesis_id) once uniquely localized."""
        act = self.active_hypotheses()
        if len(act) != 1:
            raise RuntimeError(f"Diagnosis incomplete; active hypotheses: {act}")
        hid = act[0]
        return self.cls_map[hid], hid


# =============================================================================
# Top-Level External-Pin VCD Testbench (wraps frozen tt_um_lucasew0_braavos_v02)
# =============================================================================
TB_FAULT_DIAG_VERILOG = r"""`default_nettype none
`timescale 1ns / 1ps

module tb_fault_diag ();

  reg        clk;
  reg        rst_n;
  reg        ena;
  reg  [7:0] ui_in;
  reg  [7:0] uio_ext_low;      // Open-drain external pull-down (I2C ACK / STUCK_LOW_SDA)
  reg  [7:0] uio_ext_oe;       // Push-pull external peripheral drive enable (MISO / UART TX)
  reg  [7:0] uio_ext_val;      // Push-pull external peripheral drive value
  reg  [7:0] uio_ext_wpd;      // Weak pull-down when Hi-Z (1 = weak pull-down, 0 = weak pull-up)
  reg  [7:0] uio_ext_short_hi; // Board fault: pin shorted hard to VDD (SHORTED_HIGH_MISO)
  reg  [7:0] uio_missing_pu;   // Board fault: missing external pull-up on OD line (MISSING_PULLUP)
  reg        heal_verify_active;

  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire [7:0] uio_contention;
  wire       heal_verify_mon = heal_verify_active & ena;

  // Capacitive bus-hold latch for open-drain pin with missing external pull-up:
  // Starts pre-charged HIGH at reset; once driven LOW by either side, fails to
  // recharge HIGH upon release because no external pull-up resistor is populated.
  reg  [7:0] bus_cap_state;
  wire [7:0] drv_low = (uio_oe & ~uio_out) | uio_ext_low | (uio_ext_oe & ~uio_ext_val);
  wire [7:0] drv_hi  = (uio_oe &  uio_out) | (uio_ext_oe &  uio_ext_val) | uio_ext_short_hi;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      bus_cap_state <= 8'hFF;
    else
      bus_cap_state <= (bus_cap_state & ~drv_low) | drv_hi;
  end

  wire [7:0] idle_val = (uio_missing_pu & bus_cap_state) | (~uio_missing_pu & ~uio_ext_wpd);
  wire [7:0] active_drv = uio_ext_short_hi
                        | (uio_oe & uio_out)
                        | (~uio_oe & uio_ext_oe & uio_ext_val)
                        | (~uio_oe & ~uio_ext_oe & idle_val);

  assign uio_in         = active_drv & ~uio_ext_low;
  assign uio_contention = uio_oe & (uio_ext_oe | uio_ext_short_hi);

  tt_um_lucasew0_braavos_v02 user_project (
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

  initial begin
    $dumpfile("diag.vcd");
    $dumpvars(1, tb_fault_diag);
  end

endmodule
"""


# =============================================================================
# Frozen v0.3.3 VLIW Hardware Probe Programs (Loaded ONCE into Code SRAM)
# =============================================================================
def build_vliw_programs() -> Tuple[V02Asm, V02Asm, V02Asm, Dict[str, int]]:
    """Assemble Thread 0 (SPI Modes 0-3 + Edge-Cal), Thread 1 (OD Sense + I2C), Thread 2 (UART Trig)."""
    # -------------------------------------------------------------------------
    # Thread 0: Multi-Mode SPI Master Suite with Live Hardware CRC0 RX Tap
    # Lanes: L0=MOSI, L1=SCLK, L2=MISO(in), L3=CSN
    # -------------------------------------------------------------------------
    t0 = V02Asm()

    # Mode 0 (CPOL=0, CPHA=0): setup MOSI on SCLK=0, sample MISO + CRC_RX on rising SCLK=1
    t0.label("spi_mode0")
    t0.insn(ss="L3_0", crc="INIT")
    t0.label("m0_loop")
    t0.rpt(body_len=2, count=8, tx="PULL")
    t0.insn(tx="TSR", ss="L1_0")
    t0.insn(rx="SAMP_L2", ss="L1_1", crc="RX")
    t0.jflag("TX_NEMPTY", "m0_loop", rx="PUSH", ss="L1_0")
    t0.insn(ss="L3_1")
    t0.irq(host_irq=0)
    t0.halt()

    # Mode 1 (CPOL=0, CPHA=1): drive MOSI on rising SCLK=1, sample MISO + CRC_RX on falling SCLK=0
    t0.label("spi_mode1")
    t0.insn(ss="L3_0", crc="INIT")
    t0.label("m1_loop")
    t0.rpt(body_len=2, count=8, tx="PULL")
    t0.insn(tx="TSR", ss="L1_1")
    t0.insn(rx="SAMP_L2", ss="L1_0", crc="RX")
    t0.jflag("TX_NEMPTY", "m1_loop", rx="PUSH", ss="L1_0")
    t0.insn(ss="L3_1")
    t0.irq(host_irq=0)
    t0.halt()

    # Mode 2 (CPOL=1, CPHA=0): SCLK idles HIGH; setup on SCLK=1, sample on falling SCLK=0
    t0.label("spi_mode2")
    t0.insn(ss="L3_0", crc="INIT")
    t0.label("m2_loop")
    t0.rpt(body_len=2, count=8, tx="PULL")
    t0.insn(tx="TSR", ss="L1_1")
    t0.insn(rx="SAMP_L2", ss="L1_0", crc="RX")
    t0.jflag("TX_NEMPTY", "m2_loop", rx="PUSH", ss="L1_1")
    t0.insn(ss="L3_1")
    t0.irq(host_irq=0)
    t0.halt()

    # Mode 3 (CPOL=1, CPHA=1): SCLK idles HIGH; drive on falling SCLK=0, sample on rising SCLK=1
    t0.label("spi_mode3")
    t0.insn(ss="L3_0", crc="INIT")
    t0.label("m3_loop")
    t0.rpt(body_len=2, count=8, tx="PULL")
    t0.insn(tx="TSR", ss="L1_0")
    t0.insn(rx="SAMP_L2", ss="L1_1", crc="RX")
    t0.jflag("TX_NEMPTY", "m3_loop", rx="PUSH", ss="L1_1")
    t0.insn(ss="L3_1")
    t0.irq(host_irq=0)
    t0.halt()

    # 9-Clock Edge-Count Calibration Probe (P4 Step 4b):
    # Clocks 9 SCLK pulses with MOSI=1 (compensating 1 dropped clock edge in Byte 0),
    # then two 8-clock bytes with MOSI=0 to read aligned [RESP1=0x9E, CRC8].
    t0.label("spi_edge_cal")
    t0.insn(ss="L3_0")
    t0.rpt(body_len=2, count=9)
    t0.insn(tx="C1", ss="L1_0")
    t0.insn(rx="SAMP_L2", ss="L1_1")
    t0.insn(rx="PUSH", ss="L1_0")
    t0.rpt(body_len=2, count=8)
    t0.insn(tx="C0", ss="L1_0")
    t0.insn(rx="SAMP_L2", ss="L1_1")
    t0.insn(rx="PUSH", ss="L1_0")
    t0.rpt(body_len=2, count=8)
    t0.insn(tx="C0", ss="L1_0")
    t0.insn(rx="SAMP_L2", ss="L1_1")
    t0.insn(rx="PUSH", ss="L1_0")
    t0.insn(ss="L3_1")
    t0.irq(host_irq=0)
    t0.halt()
    t0.assemble()
    assert len(t0._items) <= 128

    # -------------------------------------------------------------------------
    # Thread 1: Strict Open-Drain I2C Sense, 9-Clock Recovery & I2C Write
    # Lanes: L0=SDA (uio[5]), L1=SCL (uio[4]), od_mask=0x3 -> !(uio_oe & uio_out)
    # -------------------------------------------------------------------------
    t1 = V02Asm()

    # Probe P1 Step 1b: Open-drain pull-low & release sense on SDA
    t1.label("od_pulse_probe")
    t1.insn(tx="C0", ss="L1_1", dly=4)  # Drive SDA LOW (OD), keep SCL released
    t1.insn(tx="C1", ss="L1_1", dly=5)  # Release SDA to Hi-Z (OD), wait pull-up rise
    t1.insn(tx="C1", ss="L1_1", dly=4)  # Settle for 2-FF input synchronizer
    t1.irq(host_irq=0)
    t1.halt()

    # Self-Heal for STUCK_LOW_SDA: NXP UM10204 9 SCL clock pulses + STOP
    t1.label("i2c_recover_9clk")
    t1.rpt(body_len=4, count=9, tx="C1")
    t1.insn(tx="C1", ss="L1_0")
    t1.insn(tx="C1", ss="L1_1")
    t1.wait("PIN_1", 1)
    t1.insn(tx="C1", ss="L1_0")
    # Clean recovery STOP: SDA=0, SCL=0 -> SCL=1 -> wait SCL=1 -> release SDA=1
    t1.insn(tx="C0", ss="L1_0")
    t1.insn(ss="L1_1")
    t1.wait("PIN_1", 1)
    t1.insn(tx="C1")
    t1.insn(tx="C1")
    t1.irq(host_irq=0)
    t1.halt()

    # Post-Heal I2C Write Transaction (START + bytes with ACK capture + STOP)
    t1.label("i2c_tx_verify")
    t1.insn(tx="C0")                    # START: SDA 1->0 while SCL=1
    t1.insn(ss="L1_0")                  # SCL=0
    t1.label("i2c_byte_loop")
    t1.rpt(body_len=4, count=8, tx="PULL")
    t1.insn(tx="TSR", ss="L1_0")
    t1.insn(ss="L1_1")
    t1.wait("PIN_1", 1)
    t1.insn(ss="L1_0")
    # 9th bit: release SDA, clock SCL, sample ACK(0)/NACK(1)
    t1.insn(tx="C1", ss="L1_0")
    t1.insn(ss="L1_1")
    t1.wait("PIN_1", 1)
    t1.insn(rx="SAMP_L0")
    t1.jflag("TX_NEMPTY", "i2c_byte_loop", rx="PUSH", ss="L1_0")
    t1.insn(rx="PUSH", ss="L1_0")
    # STOP condition
    t1.insn(tx="C0", ss="L1_0")
    t1.insn(ss="L1_1")
    t1.wait("PIN_1", 1)
    t1.insn(tx="C1")
    t1.insn(tx="C1")
    t1.irq(host_irq=0)
    t1.halt()
    t1.assemble()
    assert len(t1._items) <= 128

    # -------------------------------------------------------------------------
    # Thread 2: Active-Low UART Frame Trigger Pulse on uio[7] (for Probe P6 LA)
    # -------------------------------------------------------------------------
    t2 = V02Asm()
    t2.label("uart_trig_entry")
    t2.insn(tx="C0", dly=4)             # Pull UART_REQ LOW to request 8N1 0x55 frame
    t2.insn(tx="C1", dly=4)             # Return UART_REQ HIGH
    t2.irq(host_irq=0)
    t2.halt()
    t2.assemble()

    pcs = {
        "spi_mode0": t0.labels["spi_mode0"],
        "spi_mode1": t0.labels["spi_mode1"],
        "spi_mode2": t0.labels["spi_mode2"],
        "spi_mode3": t0.labels["spi_mode3"],
        "spi_edge_cal": t0.labels["spi_edge_cal"],
        "od_pulse_probe": t1.labels["od_pulse_probe"],
        "i2c_recover_9clk": t1.labels["i2c_recover_9clk"],
        "i2c_tx_verify": t1.labels["i2c_tx_verify"],
        "uart_trig_entry": t2.labels["uart_trig_entry"],
    }
    return t0, t1, t2, pcs


# =============================================================================
# Live Cocotb RTL Scenarios (executed inside iverilog/vvp when FAULTDIAG_COCOTB=1)
# =============================================================================
if os.environ.get("FAULTDIAG_COCOTB") == "1":
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ClockCycles, RisingEdge

    SCK, CSN, MOSI = 7, 6, 5
    MISO = 7

    class HostSpiDriver:
        """Host SPI master driver over external chip pins ui_in[7:5] / uo_out[7]."""

        def __init__(self, dut, half: int = 3, half_wr: int = 2):
            self.dut = dut
            self.half = half
            self.half_wr = half_wr
            self.ui = 1 << CSN
            self.spi_pinsel_state: Optional[Tuple[Tuple[int, int, int, int], int]] = None
            dut.ui_in.value = self.ui

        def _set(self, bit: int, val: int) -> None:
            if val:
                self.ui |= 1 << bit
            else:
                self.ui &= ~(1 << bit)
            self.dut.ui_in.value = self.ui

        async def xfer(self, data: Sequence[int], half: Optional[int] = None) -> List[int]:
            clk = self.dut.clk
            h = self.half if half is None else half
            out: List[int] = []
            self._set(CSN, 0)
            await ClockCycles(clk, h)
            for byte in data:
                rx = 0
                for i in range(7, -1, -1):
                    self._set(MOSI, (byte >> i) & 1)
                    await ClockCycles(clk, h)
                    rx = (rx << 1) | ((int(self.dut.uo_out.value) >> MISO) & 1)
                    self._set(SCK, 1)
                    await ClockCycles(clk, h)
                    self._set(SCK, 0)
                out.append(rx)
            await ClockCycles(clk, h)
            self._set(CSN, 1)
            await ClockCycles(clk, h)
            return out

        async def write(self, addr: int, words) -> None:
            await self.xfer(L.encode_write_frame(addr, words), half=self.half_wr)

        async def read(self, addr: int, n: int = 1):
            rx = await self.xfer(L.encode_read_frame(addr, n), half=self.half)
            words = L.decode_read_frame(rx, n)
            return words[0] if n == 1 else words

    class MultiInterfacePeripheral:
        """Simulated external SPI + I2C + UART peripheral supporting 12 single faults or simultaneous multi-faults."""

        def __init__(self, dut, fault_state: Union[str, Sequence[str]]):
            self.dut = dut
            if isinstance(fault_state, str):
                self.faults = {fault_state}
                self.fault = fault_state
            else:
                self.faults = set(fault_state)
                self.fault = "+".join(fault_state)
            self.ext_low = 0
            self.ext_oe = 0
            self.ext_val = 0

            # Physical SPI pin mapping (SWAPPED_WIRES swaps SCLK <-> CSN on the cable!)
            if "SWAPPED_WIRES" in self.faults:
                self.p_mosi, self.p_sclk, self.p_miso, self.p_csn = XBAR_SWAP_CANDIDATES[GROUND_TRUTH_SWAP_KEY]
            else:
                self.p_mosi, self.p_sclk, self.p_miso, self.p_csn = (
                    PIN_SPI_MOSI, PIN_SPI_SCLK, PIN_SPI_MISO, PIN_SPI_CSN
                )

            # SPI protocol parameters determined by ground-truth fault state(s)
            self.spi_cpol = 1 if "WRONG_CPOL" in self.faults else 0
            self.spi_cpha = 1 if "WRONG_CPHA" in self.faults else 0
            self.spi_lsb = ("BIT_ORDER_LSB" in self.faults)
            self.spi_drop_edge = ("DROPPED_CLOCK_EDGE" in self.faults)
            self.spi_crc_flip = ("CRC_BIT_FLIP" in self.faults)
            self.shorted_high_miso = ("SHORTED_HIGH_MISO" in self.faults)

            # UART timing (nominal 60 clks/bit, fast +15% = 52 clks/bit, slow -13% = 69 clks/bit)
            if "BAUD_DRIFT_FAST" in self.faults:
                self.uart_bit_clks = UART_FAST_CLKS_PER_BIT
            elif "BAUD_DRIFT_SLOW" in self.faults:
                self.uart_bit_clks = UART_SLOW_CLKS_PER_BIT
            else:
                self.uart_bit_clks = UART_NOMINAL_CLKS_PER_BIT

            # I2C state (STUCK_LOW_SDA starts wedged holding SDA LOW until 9 SCL clocks + STOP)
            self.i2c_state = "STUCK_LOW" if "STUCK_LOW_SDA" in self.faults else "IDLE"
            self.i2c_rec_rises = 0
            self.i2c_rx_bytes: List[int] = []
            self.spi_last_mosi_rx: List[int] = []

            # Initialize external pin drivers
            if self.i2c_state == "STUCK_LOW":
                self.ext_low |= (1 << PIN_I2C_SDA)
            # UART TX idles HIGH on uio[6]
            self.ext_oe |= (1 << PIN_UART_TX)
            self.ext_val |= (1 << PIN_UART_TX)

            self._apply_pins()

        def _apply_pins(self) -> None:
            self.dut.uio_ext_low.value = self.ext_low
            self.dut.uio_ext_oe.value = self.ext_oe
            self.dut.uio_ext_val.value = self.ext_val

        def _bit_pos(self, idx: int) -> int:
            return idx if self.spi_lsb else (7 - idx)

        async def run_spi(self) -> None:
            prev_cs = 1
            prev_clk_gated = 0
            active = False
            byte_idx = 0
            bit_idx = 0
            cur_rx = 0
            raw_lead_cnt = 0
            drop_this_pulse = False
            resp_bytes = [SPI_RESP_HDR, 0x00, 0x00]
            tx_rx_log: List[int] = []

            while True:
                await RisingEdge(self.dut.clk)
                uin = int(self.dut.uio_in.value)
                cs = (uin >> self.p_csn) & 1
                sclk = (uin >> self.p_sclk) & 1
                mosi = (uin >> self.p_mosi) & 1

                # Real hardware gated SPI clock: clk_gated = (~cs) & (cpol ? ~sclk : sclk)
                clk_gated = (1 - cs) & ((1 - sclk) if self.spi_cpol else sclk)

                if prev_cs == 1 and cs == 0:
                    active = True
                    byte_idx = 0
                    bit_idx = 0
                    cur_rx = 0
                    raw_lead_cnt = 0
                    drop_this_pulse = False
                    resp_bytes = [SPI_RESP_HDR, 0x00, 0x00]
                    tx_rx_log = []
                    if not self.shorted_high_miso:
                        self.ext_oe |= (1 << self.p_miso)
                        if self.spi_cpha == 0:
                            b0 = (resp_bytes[0] >> self._bit_pos(0)) & 1
                            if b0:
                                self.ext_val |= (1 << self.p_miso)
                            else:
                                self.ext_val &= ~(1 << self.p_miso)
                        else:
                            self.ext_val &= ~(1 << self.p_miso)
                        self._apply_pins()

                if prev_cs == 0 and cs == 1:
                    active = False
                    if tx_rx_log:
                        self.spi_last_mosi_rx = list(tx_rx_log)
                    self.ext_oe &= ~(1 << self.p_miso)
                    self.ext_val &= ~(1 << self.p_miso)
                    self._apply_pins()
                elif active:
                    lead_edge = (prev_clk_gated == 0 and clk_gated == 1)
                    trail_edge = (prev_clk_gated == 1 and clk_gated == 0)

                    if lead_edge:
                        raw_lead_cnt += 1
                        if self.spi_drop_edge and raw_lead_cnt == 4:
                            drop_this_pulse = True
                        else:
                            drop_this_pulse = False
                            if self.spi_cpha == 0:
                                # CPHA=0 leading edge: sample MOSI
                                bp = self._bit_pos(bit_idx)
                                cur_rx |= (mosi << bp)
                                bit_idx += 1
                                if bit_idx == 8:
                                    tx_rx_log.append(cur_rx)
                                    if byte_idx == 0:
                                        resp_bytes[1] = (cur_rx ^ SPI_ECHO_XOR) & 0xFF
                                    elif byte_idx == 1:
                                        c8 = crc8_smbus([resp_bytes[0], resp_bytes[1]])
                                        resp_bytes[2] = (c8 ^ 0x01) if self.spi_crc_flip else c8
                                    cur_rx = 0
                                    bit_idx = 0
                                    byte_idx += 1
                            else:
                                # CPHA=1 leading edge: drive MISO bit
                                if not self.shorted_high_miso and byte_idx < len(resp_bytes):
                                    b = (resp_bytes[byte_idx] >> self._bit_pos(bit_idx)) & 1
                                    if b:
                                        self.ext_val |= (1 << self.p_miso)
                                    else:
                                        self.ext_val &= ~(1 << self.p_miso)
                                    self._apply_pins()

                    elif trail_edge:
                        if not drop_this_pulse:
                            if self.spi_cpha == 0:
                                # CPHA=0 trailing edge: shift out next MISO bit
                                if not self.shorted_high_miso and byte_idx < len(resp_bytes):
                                    b = (resp_bytes[byte_idx] >> self._bit_pos(bit_idx)) & 1
                                    if b:
                                        self.ext_val |= (1 << self.p_miso)
                                    else:
                                        self.ext_val &= ~(1 << self.p_miso)
                                    self._apply_pins()
                            else:
                                # CPHA=1 trailing edge: sample MOSI
                                bp = self._bit_pos(bit_idx)
                                cur_rx |= (mosi << bp)
                                bit_idx += 1
                                if bit_idx == 8:
                                    tx_rx_log.append(cur_rx)
                                    if byte_idx == 0:
                                        resp_bytes[1] = (cur_rx ^ SPI_ECHO_XOR) & 0xFF
                                    elif byte_idx == 1:
                                        c8 = crc8_smbus([resp_bytes[0], resp_bytes[1]])
                                        resp_bytes[2] = (c8 ^ 0x01) if self.spi_crc_flip else c8
                                    cur_rx = 0
                                    bit_idx = 0
                                    byte_idx += 1
                        drop_this_pulse = False

                prev_cs = cs
                prev_clk_gated = clk_gated

        async def run_i2c(self) -> None:
            prev_scl = 1
            prev_sda = 0 if self.i2c_state == "STUCK_LOW" else 1
            bit_cnt = 0
            shift = 0
            byte_idx = 0

            while True:
                await RisingEdge(self.dut.clk)
                uin = int(self.dut.uio_in.value)
                scl = (uin >> PIN_I2C_SCL) & 1
                sda = (uin >> PIN_I2C_SDA) & 1

                is_start = (scl == 1 and prev_scl == 1 and prev_sda == 1 and sda == 0)
                is_stop = (scl == 1 and prev_scl == 1 and prev_sda == 0 and sda == 1)
                scl_rise = (prev_scl == 0 and scl == 1)
                scl_fall = (prev_scl == 1 and scl == 0)

                if self.i2c_state == "STUCK_LOW":
                    # NXP UM10204 recovery: hold SDA LOW through 8 SCL rises; release after 8th fall
                    # so 9th SCL clock sees SDA=1 and following STOP resets target FSM to IDLE.
                    if scl_rise:
                        self.i2c_rec_rises += 1
                    if scl_fall and self.i2c_rec_rises >= 8:
                        self.ext_low &= ~(1 << PIN_I2C_SDA)
                        self._apply_pins()
                        self.i2c_state = "WAIT_REC_STOP"
                elif self.i2c_state == "WAIT_REC_STOP":
                    if is_stop:
                        self.i2c_state = "IDLE"
                elif is_start:
                    self.i2c_state = "RX_BYTE"
                    bit_cnt = 0
                    shift = 0
                    byte_idx = 0
                    self.ext_low &= ~(1 << PIN_I2C_SDA)
                    self._apply_pins()
                elif is_stop:
                    self.i2c_state = "IDLE"
                    self.ext_low &= ~(1 << PIN_I2C_SDA)
                    self._apply_pins()
                elif self.i2c_state == "RX_BYTE":
                    if scl_rise:
                        shift = ((shift << 1) | sda) & 0xFF
                        bit_cnt += 1
                    elif scl_fall and bit_cnt == 8:
                        if byte_idx == 0:
                            if ((shift >> 1) == I2C_TARGET_ADDR) and ((shift & 1) == 0):
                                self.ext_low |= (1 << PIN_I2C_SDA)
                                self._apply_pins()
                                self.i2c_rx_bytes.append(shift)
                                self.i2c_state = "ACK_HOLD"
                            else:
                                self.i2c_state = "IDLE"
                        else:
                            self.ext_low |= (1 << PIN_I2C_SDA)
                            self._apply_pins()
                            self.i2c_rx_bytes.append(shift)
                            self.i2c_state = "ACK_HOLD"
                elif self.i2c_state == "ACK_HOLD":
                    if scl_fall:
                        self.ext_low &= ~(1 << PIN_I2C_SDA)
                        self._apply_pins()
                        bit_cnt = 0
                        shift = 0
                        byte_idx += 1
                        self.i2c_state = "RX_BYTE"

                prev_scl = scl
                prev_sda = sda

        async def run_uart(self) -> None:
            prev_req = 1
            while True:
                await RisingEdge(self.dut.clk)
                req = (int(self.dut.uio_in.value) >> PIN_UART_REQ) & 1
                if prev_req == 1 and req == 0:
                    # Wait until trigger pulse returns HIGH, then transmit 8N1 0x55 frame
                    while ((int(self.dut.uio_in.value) >> PIN_UART_REQ) & 1) == 0:
                        await RisingEdge(self.dut.clk)
                    await ClockCycles(self.dut.clk, 16)
                    bits = [0] + [(UART_TEST_BYTE >> i) & 1 for i in range(8)] + [1]
                    for b in bits:
                        if b:
                            self.ext_val |= (1 << PIN_UART_TX)
                        else:
                            self.ext_val &= ~(1 << PIN_UART_TX)
                        self._apply_pins()
                        await ClockCycles(self.dut.clk, self.uart_bit_clks)
                    prev_req = 1
                else:
                    prev_req = req

    async def init_braavos(dut, fault_state: Union[str, Sequence[str]]) -> Tuple[HostSpiDriver, Dict[str, int]]:
        """Reset DUT, configure electrical fault environment, and load all VLIW probes ONCE."""
        faults = {fault_state} if isinstance(fault_state, str) else set(fault_state)
        cocotb.start_soon(Clock(dut.clk, 16.668, unit="ns").start())
        dut.ena.value = 1
        dut.ui_in.value = 1 << CSN
        dut.uio_ext_low.value = 0
        dut.uio_ext_oe.value = 0
        dut.uio_ext_val.value = 0
        # Weak pull-down on MISO (uio[2]) so un-driven MISO reads 0 (distinct from SHORTED_HIGH_MISO=0xFF)
        dut.uio_ext_wpd.value = (1 << PIN_SPI_MISO)
        dut.uio_ext_short_hi.value = (1 << PIN_SPI_MISO) if "SHORTED_HIGH_MISO" in faults else 0
        dut.uio_missing_pu.value = (1 << PIN_I2C_SDA) if "MISSING_PULLUP" in faults else 0
        dut.heal_verify_active.value = 0

        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 8)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 4)

        host = HostSpiDriver(dut, half=4, half_wr=2)
        t0, t1, t2, pcs = build_vliw_programs()

        # Stop all threads & reset FIFOs/timer
        await host.write(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9) | (1 << 10) | (1 << 11))
        tdm_cfg, w0, w1 = D.pack_wheel([0, 1, 2, 3])
        await host.write(D.csr_addr(D.TDM_CFG), [tdm_cfg, w0, w1])

        # Load Thread 0 (SPI suite), Thread 1 (OD/I2C suite), Thread 2 (UART trig) into Code SRAM
        await host.write(D.code_addr_lo(0, 0), t0.to_u16_words())
        await host.write(D.code_addr_lo(1, 0), t1.to_u16_words())
        await host.write(D.code_addr_lo(2, 0), t2.to_u16_words())

        # Burst-configure Thread 0 default SPI Mode 0 (T_DIV..T_LANEIN1)
        await host.write(
            D.thr_csr(0, D.T_DIV),
            [SPI_DIV, (7 << 0) | (7 << 4) | (0 << 8), 0x0B80, 0, PIN_SPI_MISO],
        )

        # Burst-configure Thread 1 strict hardware open-drain I2C (T_DIV..T_LANEIN0)
        await host.write(
            D.thr_csr(1, D.T_DIV),
            [I2C_DIV, (7 << 0) | (0 << 4) | (0 << 8), (0x3 << 8) | (0x3 << 4) | 0x3, (PIN_I2C_SCL << 8) | PIN_I2C_SDA],
        )

        # Configure Thread 2 UART_REQ trigger (L0 = uio[7], idle HIGH)
        await host.write(D.thr_csr(2, D.T_DIV), 2)
        await host.write(D.thr_csr(2, D.T_LANECFG), (0x1 << 8) | (0x1 << 4) | 0x0)

        # Configure Pin Crossbar: enable CSN=1 first, then burst remaining pins cleanly
        await host.write(D.csr_addr(D.PINSEL_BASE + PIN_SPI_CSN), D.pinsel_val(1, 0, 3))
        await host.write(
            D.csr_addr(D.PINSEL_BASE),
            [
                D.pinsel_val(1, 0, 0),  # uio[0] = MOSI
                D.pinsel_val(1, 0, 1),  # uio[1] = SCLK
                0,                      # uio[2] = MISO (Hi-Z)
                D.pinsel_val(1, 0, 3),  # uio[3] = CSN
                D.pinsel_val(1, 1, 1),  # uio[4] = I2C SCL
                D.pinsel_val(1, 1, 0),  # uio[5] = I2C SDA
                0,                      # uio[6] = UART_TX (Hi-Z)
                D.pinsel_val(1, 2, 0),  # uio[7] = UART_REQ
            ],
        )
        host.spi_pinsel_state = ((PIN_SPI_MOSI, PIN_SPI_SCLK, PIN_SPI_MISO, PIN_SPI_CSN), 0)

        # Configure Hardware CRC0: 8-bit SMBus CRC-8 (poly 0x07, init 0x00, live Thread 0 RX tap)
        await host.write(D.csr_addr(D.CRC0_BASE + 1), [0x0007, 0x0000, 0x0000, 0x0000])
        await host.write(D.csr_addr(D.CRC0_BASE + 0), 7 | (0 << 5) | (1 << 6) | (0 << 7) | (1 << 9))

        await ClockCycles(dut.clk, 12)
        return host, pcs

    async def wait_thread_done(host: HostSpiDriver, dut, tid: int, max_polls: int = 160) -> None:
        for _ in range(max_polls):
            ctrl = await host.read(D.thr_csr(tid, D.T_CTRL))
            if (ctrl & 0x01) == 0:
                await host.write(D.thr_csr(tid, D.T_CTRL), 0x40)  # W1C IRQ
                return
            await ClockCycles(dut.clk, 32)
        raise TimeoutError(f"Thread {tid} did not halt within polling window!")

    async def set_spi_pinsel(
        host: HostSpiDriver,
        dut,
        pin_map: Tuple[int, int, int, int],
        cpol: int = 0,
        force: bool = False,
    ) -> None:
        """Glitch-free hardware Pin-Crossbar reconfiguration for SPI (MOSI, SCLK, MISO, CSN)."""
        state = (pin_map, cpol)
        if not force and host.spi_pinsel_state == state:
            return
        p_mosi, p_sclk, p_miso, p_csn = pin_map
        # Release all 4 SPI pins first in one burst -> zero spurious edges
        await host.write(D.csr_addr(D.PINSEL_BASE), [0, 0, 0, 0])
        lanecfg = 0x0BA0 if cpol else 0x0B80  # CSN=1, SCLK=cpol, MOSI=0, OE=0b1011
        await host.write(D.thr_csr(0, D.T_LANECFG), [lanecfg, 0, p_miso])
        # Enable CSN=1 FIRST before SCLK and MOSI
        await host.write(D.csr_addr(D.PINSEL_BASE + p_csn), D.pinsel_val(1, 0, 3))
        await host.write(D.csr_addr(D.PINSEL_BASE + p_sclk), D.pinsel_val(1, 0, 1))
        await host.write(D.csr_addr(D.PINSEL_BASE + p_mosi), D.pinsel_val(1, 0, 0))
        host.spi_pinsel_state = state
        await ClockCycles(dut.clk, 12)

    async def run_spi_transaction(
        host: HostSpiDriver,
        dut,
        pc: int,
        tx_bytes: Sequence[int],
        cpol: int = 0,
        lsb_first: bool = False,
        pin_map: Tuple[int, int, int, int] = (PIN_SPI_MOSI, PIN_SPI_SCLK, PIN_SPI_MISO, PIN_SPI_CSN),
    ) -> Tuple[List[int], int]:
        """Execute a live 3-byte SPI transaction on Thread 0 and return (rx_bytes, hw_crc0_residue)."""
        await set_spi_pinsel(host, dut, pin_map, cpol=cpol)
        await host.write(D.thr_csr(0, D.T_SHIFT), (7 << 0) | (7 << 4) | ((1 if lsb_first else 0) << 8))
        await host.write(D.thr_csr(0, D.T_PC_CFG), pc)

        if not lsb_first:
            # Live wire-speed hardware CRC0 RX tap from Thread 0
            await host.write(D.csr_addr(D.CRC0_BASE + 0), 7 | (0 << 5) | (1 << 6) | (0 << 7) | (1 << 9))
        else:
            # Disable tap during LSB-first wire transfer; we byte-feed decoded bytes into HW CRC0
            await host.write(D.csr_addr(D.CRC0_BASE + 0), 7)

        for b in tx_bytes:
            await host.write(D.thr_csr(0, D.T_TXDATA), b)
        await host.write(D.csr_addr(D.G_CTRL), 1 << 0)
        await wait_thread_done(host, dut, 0)

        rx_bytes: List[int] = []
        for _ in range(len(tx_bytes)):
            rx_bytes.append((await host.read(D.thr_csr(0, D.T_RXDATA))) & 0xFF)

        if not lsb_first:
            await ClockCycles(dut.clk, 6)
            crc_val = (await host.read(D.csr_addr(D.CRC0_BASE + 5))) & 0xFF
        else:
            # Feed LSB-decoded bytes through real BRAAVOS Hardware CRC0 unit
            await host.write(D.csr_addr(D.CRC0_BASE + 5), 0x0000)
            for b in rx_bytes:
                await host.write(D.csr_addr(D.CRC0_BASE + 7), b)
                await ClockCycles(dut.clk, 12)
            crc_val = (await host.read(D.csr_addr(D.CRC0_BASE + 5))) & 0xFF

        return rx_bytes, crc_val

    async def execute_probe_live(
        probe_id: str,
        host: HostSpiDriver,
        dut,
        pcs: Dict[str, int],
        diag_cfg: Optional[Dict[str, Any]] = None,
    ) -> Tuple[str, Dict[str, Any]]:
        """Execute a single BRAAVOS hardware diagnostic probe live on frozen v0.3.3 RTL."""
        cfg = diag_cfg or {
            "spi_pc_key": "spi_mode0",
            "spi_cpol": 0,
            "spi_pin_map": (PIN_SPI_MOSI, PIN_SPI_SCLK, PIN_SPI_MISO, PIN_SPI_CSN),
        }
        active_pc_key: str = cfg["spi_pc_key"]
        active_cpol: int = cfg["spi_cpol"]
        active_pin_map: Tuple[int, int, int, int] = cfg["spi_pin_map"]

        if probe_id == "P1":
            # Probe P1: Open-Drain Idle & Release Sense (Thread 1 strict OD + PIN_OBS)
            idle_obs = await host.read(D.csr_addr(D.PIN_OBS))
            idle_scl = (idle_obs >> PIN_I2C_SCL) & 1
            idle_sda = (idle_obs >> PIN_I2C_SDA) & 1

            await host.write(D.thr_csr(1, D.T_PC_CFG), pcs["od_pulse_probe"])
            await host.write(D.csr_addr(D.G_CTRL), 1 << 1)
            await wait_thread_done(host, dut, 1)

            rel_obs = await host.read(D.csr_addr(D.PIN_OBS))
            rel_scl = (rel_obs >> PIN_I2C_SCL) & 1
            rel_sda = (rel_obs >> PIN_I2C_SDA) & 1

            if idle_sda == 0 and rel_sda == 0:
                outcome = "SDA_STUCK_LOW"
            elif idle_sda == 1 and rel_sda == 0:
                outcome = "NO_PULLUP_RETURN"
            else:
                outcome = "OD_OK"
            return outcome, {
                "idle_scl": idle_scl,
                "idle_sda": idle_sda,
                "release_scl": rel_scl,
                "release_sda": rel_sda,
            }

        if probe_id == "P2":
            # Probe P2: Baseline configured SPI echo + live HW CRC0 check
            rx, crc_val = await run_spi_transaction(
                host,
                dut,
                pcs[active_pc_key],
                SPI_PROBE_TX,
                cpol=active_cpol,
                lsb_first=False,
                pin_map=active_pin_map,
            )
            if rx == SPI_PROBE_EXPECTED_RX and crc_val == 0:
                outcome = "SPI_M0_PASS"
            elif rx == [0xFF, 0xFF, 0xFF]:
                outcome = "MISO_STUCK_FF"
            elif rx[:2] == SPI_PROBE_EXPECTED_RX[:2] and crc_val != 0:
                outcome = "CRC_FAIL_PAYLOAD_OK"
            else:
                outcome = "SPI_M0_FAIL"
            return outcome, {
                "spi_mode": active_pc_key,
                "pin_map_mosi_sclk_miso_csn": list(active_pin_map),
                "tx_hex": [f"0x{b:02X}" for b in SPI_PROBE_TX],
                "rx_hex": [f"0x{b:02X}" for b in rx],
                "hw_crc0_residue": f"0x{crc_val:02X}",
            }

        if probe_id == "P3":
            # Probe P3: Adaptive SPI CPOL/CPHA sweep across Mode 1, Mode 2, Mode 3
            sweep_log: Dict[str, Any] = {}
            outcome = "MODE_SWEEP_FAIL"
            for mode_name, pc_key, cpol in (
                ("MODE1", "spi_mode1", 0),
                ("MODE2", "spi_mode2", 1),
                ("MODE3", "spi_mode3", 1),
            ):
                rx, crc_val = await run_spi_transaction(
                    host, dut, pcs[pc_key], SPI_PROBE_TX, cpol=cpol, lsb_first=False, pin_map=active_pin_map
                )
                passed = (rx == SPI_PROBE_EXPECTED_RX and crc_val == 0)
                sweep_log[mode_name] = {
                    "rx_hex": [f"0x{b:02X}" for b in rx],
                    "hw_crc0_residue": f"0x{crc_val:02X}",
                    "pass": passed,
                }
                if passed:
                    outcome = f"{mode_name}_PASS"
                    break
            # Restore configured idle polarity on active pin map
            await set_spi_pinsel(host, dut, active_pin_map, cpol=active_cpol)
            return outcome, sweep_log

        if probe_id == "P4":
            # Probe P4: Step 4a Hardware LSB-first (T_SHIFT[8]=1) + Step 4b 9-clock edge-count calibration
            rx_lsb, crc_lsb = await run_spi_transaction(
                host,
                dut,
                pcs[active_pc_key],
                SPI_PROBE_TX,
                cpol=active_cpol,
                lsb_first=True,
                pin_map=active_pin_map,
            )
            if rx_lsb == SPI_PROBE_EXPECTED_RX and crc_lsb == 0:
                return "LSB_PASS", {
                    "lsb_rx_hex": [f"0x{b:02X}" for b in rx_lsb],
                    "hw_crc0_residue": f"0x{crc_lsb:02X}",
                }

            # Step 4b: 9-clock edge-count calibration frame (compensates 1 dropped clock in Byte 0)
            await set_spi_pinsel(host, dut, active_pin_map, cpol=active_cpol)
            await host.write(D.thr_csr(0, D.T_SHIFT), (7 << 0) | (7 << 4) | (0 << 8))
            await host.write(D.thr_csr(0, D.T_PC_CFG), pcs["spi_edge_cal"])
            await host.write(D.csr_addr(D.G_CTRL), 1 << 0)
            await wait_thread_done(host, dut, 0)
            cal_words = [await host.read(D.thr_csr(0, D.T_RXDATA)) for _ in range(3)]
            b0_9bit = cal_words[0] & 0x1FF
            b1 = cal_words[1] & 0xFF
            b2 = cal_words[2] & 0xFF
            edge_match = (b1 == SPI_EDGECAL_EXPECTED_B1 and b2 == SPI_EDGECAL_EXPECTED_B2)
            outcome = "DROPPED_EDGE_CONFIRMED" if edge_match else "P4_FAIL"
            return outcome, {
                "lsb_rx_hex": [f"0x{b:02X}" for b in rx_lsb],
                "edge_cal_b0_9bit": f"0x{b0_9bit:03X}",
                "edge_cal_b1_hex": f"0x{b1:02X}",
                "edge_cal_b2_hex": f"0x{b2:02X}",
                "edge_cal_expected_hex": [f"0x{SPI_EDGECAL_EXPECTED_B1:02X}", f"0x{SPI_EDGECAL_EXPECTED_B2:02X}"],
                "dropped_edge_recovered": edge_match,
            }

        if probe_id == "P5":
            # Probe P5: Hardware Pin-Crossbar (CSR_PINSEL_BASE) permutation sweep
            xbar_log: Dict[str, Any] = {}
            outcome = "XBAR_FAIL"
            # Phase 5a (Fast path): try each candidate pin swap with the active SPI mode
            for swap_name, pin_map in XBAR_SWAP_CANDIDATES.items():
                rx, crc_val = await run_spi_transaction(
                    host,
                    dut,
                    pcs[active_pc_key],
                    SPI_PROBE_TX,
                    cpol=active_cpol,
                    lsb_first=False,
                    pin_map=pin_map,
                )
                passed = (rx == SPI_PROBE_EXPECTED_RX and crc_val == 0)
                xbar_log[swap_name] = {
                    "pin_map_mosi_sclk_miso_csn": list(pin_map),
                    "rx_hex": [f"0x{b:02X}" for b in rx],
                    "hw_crc0_residue": f"0x{crc_val:02X}",
                    "pass": passed,
                }
                if passed:
                    outcome = f"XBAR_{swap_name}"
                    break

            # Phase 5b (Compound-fault fallback): if simultaneous wire-swap + CPOL/CPHA fault
            # prevented Mode 0 match, sweep alternate SPI modes across candidate swaps to isolate
            # ONLY the physical wire swap first (leaving protocol mode repair for the next pass!).
            if outcome == "XBAR_FAIL":
                for mode_name, pc_key, cpol in (
                    ("MODE1", "spi_mode1", 0),
                    ("MODE2", "spi_mode2", 1),
                    ("MODE3", "spi_mode3", 1),
                ):
                    if pc_key == active_pc_key:
                        continue
                    for swap_name, pin_map in XBAR_SWAP_CANDIDATES.items():
                        rx, crc_val = await run_spi_transaction(
                            host, dut, pcs[pc_key], SPI_PROBE_TX, cpol=cpol, lsb_first=False, pin_map=pin_map
                        )
                        passed = (rx == SPI_PROBE_EXPECTED_RX and crc_val == 0)
                        if passed:
                            xbar_log[f"{swap_name}_compound_{mode_name}"] = {
                                "pin_map_mosi_sclk_miso_csn": list(pin_map),
                                "rx_hex": [f"0x{b:02X}" for b in rx],
                                "hw_crc0_residue": f"0x{crc_val:02X}",
                                "pass": True,
                            }
                            outcome = f"XBAR_{swap_name}"
                            break
                    if outcome != "XBAR_FAIL":
                        break
                await set_spi_pinsel(host, dut, active_pin_map, cpol=active_cpol)

            return outcome, xbar_log

        if probe_id == "P6":
            # Probe P6: Async UART edge-period measurement via BRAAVOS 60 MHz RLE Logic Analyzer (SRAM #4)
            # Trigger on uio[6] == 0 (start bit falling edge): mask=0x40, val=0x00 -> 0x4000
            await host.write(D.csr_addr(D.LA_TRIG), (1 << (PIN_UART_TX + 8)) | 0x00)
            # Arm 8-ch RLE mode with pattern trigger enabled: arm=1 (bit0) | trig_en=1 (bit3) = 0x0009
            await host.write(D.csr_addr(D.LA_CTRL), 0x0009)
            # Trigger peripheral UART 8N1 0x55 frame via Thread 2
            await host.write(D.thr_csr(2, D.T_PC_CFG), pcs["uart_trig_entry"])
            await host.write(D.csr_addr(D.G_CTRL), 1 << 2)
            await wait_thread_done(host, dut, 2)
            # Wait for 10-bit UART frame to complete (10 * 69 = 690 clks for -13% slow drift + margin)
            await ClockCycles(dut.clk, 820)
            # Stop LA and flush final RLE run to SRAM #4
            await host.write(D.csr_addr(D.LA_CTRL), 0x0002)
            await ClockCycles(dut.clk, 6)

            la_stat = await host.read(D.csr_addr(D.LA_STAT))
            wptr = la_stat & 0x03FF
            rle_words = await host.read(D.LA_SRAM_BASE, max(1, min(wptr, 64)))
            if isinstance(rle_words, int):
                rle_words = [rle_words]

            # Coalesce RLE runs of uio[6] (UART_TX) from hardware SRAM #4 words
            uart_runs: List[Tuple[int, int]] = []
            for w in rle_words:
                bit_val = (w >> PIN_UART_TX) & 1
                run_len = ((w >> 8) & 0xFF) + 1
                if uart_runs and uart_runs[-1][0] == bit_val:
                    uart_runs[-1] = (bit_val, uart_runs[-1][1] + run_len)
                else:
                    uart_runs.append((bit_val, run_len))

            # First 9 alternating cells of 8N1 0x55 are Start(0), b0(1), b1(0), ..., b7(0)
            bit_cells = [dur for _, dur in uart_runs[:9]]
            mean_clks = sum(bit_cells) / len(bit_cells) if bit_cells else 0.0
            drift_pct = ((UART_NOMINAL_CLKS_PER_BIT / mean_clks) - 1.0) * 100.0 if mean_clks > 0 else 0.0
            # Bidirectional bit-period classification: fast (< nom * 0.94) vs slow (> nom * 1.06) vs nominal
            if mean_clks < UART_NOMINAL_CLKS_PER_BIT * 0.94:
                outcome = "BAUD_FAST"
            elif mean_clks > UART_NOMINAL_CLKS_PER_BIT * 1.06:
                outcome = "BAUD_SLOW"
            else:
                outcome = "BAUD_NOMINAL"
            return outcome, {
                "la_rle_words_captured": wptr,
                "uart_bit_cell_clks": bit_cells,
                "nominal_clks_per_bit": UART_NOMINAL_CLKS_PER_BIT,
                "measured_mean_clks_per_bit": round(mean_clks, 2),
                "measured_baud_drift_pct": round(drift_pct, 2),
            }

        raise ValueError(f"Unknown probe_id: {probe_id}")

    async def execute_closed_loop_self_heal(
        diagnosed_fault: str,
        diagnosed_hid: str,
        host: HostSpiDriver,
        dut,
        pcs: Dict[str, int],
        periph: MultiInterfacePeripheral,
    ) -> Dict[str, Any]:
        """Apply automatic BRAAVOS hardware reconfiguration and run a fresh verified transaction."""
        if diagnosed_fault == "WRONG_CPHA":
            # Self-Heal: Reconfigure Thread 0 to SPI Mode 1 (CPOL=0, CPHA=1)
            await set_spi_pinsel(host, dut, (PIN_SPI_MOSI, PIN_SPI_SCLK, PIN_SPI_MISO, PIN_SPI_CSN), cpol=0)
            dut.heal_verify_active.value = 1
            await ClockCycles(dut.clk, 24)
            rx, crc_val = await run_spi_transaction(
                host, dut, pcs["spi_mode1"], SPI_HEAL_TX, cpol=0, lsb_first=False
            )
            await ClockCycles(dut.clk, 24)
            dut.heal_verify_active.value = 0
            assert rx == SPI_HEAL_EXPECTED_RX and crc_val == 0, (
                f"WRONG_CPHA self-heal failed: rx={rx}, exp={SPI_HEAL_EXPECTED_RX}, crc={crc_val}"
            )
            return {
                "action": "Switch BRAAVOS Thread 0 entry PC to SPI Mode 1 (CPOL=0, CPHA=1)",
                "fresh_tx_hex": [f"0x{b:02X}" for b in SPI_HEAL_TX],
                "fresh_rx_hex": [f"0x{b:02X}" for b in rx],
                "hw_crc0_residue": f"0x{crc_val:02X}",
                "healed_on_rtl": True,
            }

        if diagnosed_fault == "STUCK_LOW_SDA":
            # Self-Heal: Run NXP UM10204 9-SCL recovery + STOP in strict hardware open-drain mode
            await host.write(D.thr_csr(1, D.T_PC_CFG), pcs["i2c_recover_9clk"])
            await host.write(D.csr_addr(D.G_CTRL), 1 << 1)
            await wait_thread_done(host, dut, 1)
            await ClockCycles(dut.clk, 20)

            post_rec_obs = await host.read(D.csr_addr(D.PIN_OBS))
            scl_hi = (post_rec_obs >> PIN_I2C_SCL) & 1
            sda_hi = (post_rec_obs >> PIN_I2C_SDA) & 1
            assert scl_hi == 1 and sda_hi == 1, f"I2C bus still wedged after 9-SCL recovery: obs=0x{post_rec_obs:04X}"

            # Fresh live I2C write transaction (Addr 0x50 W, [0xA5, 0x3C]) inside heal_verify_active window
            dut.heal_verify_active.value = 1
            await ClockCycles(dut.clk, 32)
            await host.write(D.thr_csr(1, D.T_PC_CFG), pcs["i2c_tx_verify"])
            i2c_frame = [(I2C_TARGET_ADDR << 1) | 0, *I2C_HEAL_DATA]
            for b in i2c_frame:
                await host.write(D.thr_csr(1, D.T_TXDATA), b)
            await host.write(D.csr_addr(D.G_CTRL), 1 << 1)
            await wait_thread_done(host, dut, 1)
            acks = [(await host.read(D.thr_csr(1, D.T_RXDATA))) & 1 for _ in range(len(i2c_frame))]
            await ClockCycles(dut.clk, 32)
            dut.heal_verify_active.value = 0

            assert acks == [0, 0, 0], f"STUCK_LOW_SDA healed I2C write NACKed: {acks}"
            assert periph.i2c_rx_bytes == i2c_frame, f"I2C peripheral RX mismatch: {periph.i2c_rx_bytes}"
            return {
                "action": "Execute NXP UM10204 9-SCL open-drain bus recovery + STOP on Thread 1",
                "post_recovery_bus_idle": {"scl": scl_hi, "sda": sda_hi},
                "recovery_scl_clocks_issued": 9,
                "sda_released_after_scl_rises": periph.i2c_rec_rises,
                "fresh_i2c_addr_hex": f"0x{I2C_TARGET_ADDR:02X}",
                "fresh_i2c_data_hex": [f"0x{b:02X}" for b in I2C_HEAL_DATA],
                "acks_received": acks,
                "healed_on_rtl": True,
            }

        if diagnosed_fault == "SWAPPED_WIRES":
            # Self-Heal: Dynamically reprogram CSR_PINSEL_BASE to match discovered wire swap (zero VLIW reload!)
            swap_key = diagnosed_hid.split(":", 1)[1]
            healed_pin_map = XBAR_SWAP_CANDIDATES[swap_key]
            await set_spi_pinsel(host, dut, healed_pin_map, cpol=0)

            # Verify CSR_PINSEL_BASE registers reflect dynamic crossbar reprogramming
            pinsel_readback = [await host.read(D.csr_addr(D.PINSEL_BASE + p)) for p in range(4)]

            dut.heal_verify_active.value = 1
            await ClockCycles(dut.clk, 24)
            rx, crc_val = await run_spi_transaction(
                host, dut, pcs["spi_mode0"], SPI_HEAL_TX, cpol=0, lsb_first=False, pin_map=healed_pin_map
            )
            await ClockCycles(dut.clk, 24)
            dut.heal_verify_active.value = 0

            assert rx == SPI_HEAL_EXPECTED_RX and crc_val == 0, (
                f"SWAPPED_WIRES self-heal failed: rx={rx}, exp={SPI_HEAL_EXPECTED_RX}, crc={crc_val}"
            )
            assert periph.spi_last_mosi_rx == SPI_HEAL_TX, (
                f"SWAPPED_WIRES peripheral MOSI mismatch: {periph.spi_last_mosi_rx}"
            )
            return {
                "action": f"Reprogram hardware CSR_PINSEL_BASE for {swap_key} (zero VLIW code reload)",
                "discovered_swap": swap_key,
                "reprogrammed_pin_map_mosi_sclk_miso_csn": list(healed_pin_map),
                "pinsel_csr_readback_hex": [f"0x{v:02X}" for v in pinsel_readback],
                "fresh_tx_hex": [f"0x{b:02X}" for b in SPI_HEAL_TX],
                "fresh_rx_hex": [f"0x{b:02X}" for b in rx],
                "hw_crc0_residue": f"0x{crc_val:02X}",
                "healed_on_rtl": True,
            }

        return {}

    async def _run_fault_scenario(dut, fault_state: str) -> None:
        host, pcs = await init_braavos(dut, fault_state)
        periph = MultiInterfacePeripheral(dut, fault_state)

        tasks = [
            cocotb.start_soon(periph.run_spi()),
            cocotb.start_soon(periph.run_i2c()),
            cocotb.start_soon(periph.run_uart()),
        ]
        await ClockCycles(dut.clk, 20)

        engine = AdaptiveDiagnosticEngine()
        while True:
            probe_id, ig_map = engine.select_next_probe()
            if probe_id is None:
                break
            outcome, telemetry = await execute_probe_live(probe_id, host, dut, pcs)
            engine.update(probe_id, outcome, ig_map, telemetry)

        diagnosed_fault, diagnosed_hid = engine.diagnosed()
        assert diagnosed_fault == fault_state, (
            f"Misdiagnosis for ground truth {fault_state}: got {diagnosed_fault} ({diagnosed_hid})"
        )

        self_heal_info: Dict[str, Any] = {}
        if fault_state in RECOVERABLE_FAULTS:
            self_heal_info = await execute_closed_loop_self_heal(
                diagnosed_fault, diagnosed_hid, host, dut, pcs, periph
            )

        await ClockCycles(dut.clk, 20)
        for t in tasks:
            t.cancel()

        # Persist structured live RTL trace for parent pytest + VCD/sigrok verifier
        out_path = Path("diag_trace.json")
        out_path.write_text(
            json.dumps(
                {
                    "ground_truth": fault_state,
                    "diagnosed_fault": diagnosed_fault,
                    "diagnosed_hypothesis": diagnosed_hid,
                    "exact_match": (diagnosed_fault == fault_state),
                    "probes_executed": engine.used_probes,
                    "probe_count": len(engine.used_probes),
                    "exhaustive_probe_count": len(PROBE_IDS),
                    "final_entropy_bits": round(engine.entropy(), 6),
                    "decision_trace": engine.trace,
                    "self_heal": self_heal_info,
                },
                indent=2,
            ) + "\n",
            encoding="utf-8",
        )

    async def _run_multi_fault_scenario(dut, scen_key: str, injected_faults: Tuple[str, ...]) -> None:
        """Closed-loop iterative multi-fault diagnosis & repair: Pass 1 -> Heal #1 -> Pass 2 -> Heal #2 -> Pass 3 HEALTHY."""
        host, pcs = await init_braavos(dut, injected_faults)
        periph = MultiInterfacePeripheral(dut, injected_faults)

        tasks = [
            cocotb.start_soon(periph.run_spi()),
            cocotb.start_soon(periph.run_i2c()),
            cocotb.start_soon(periph.run_uart()),
        ]
        await ClockCycles(dut.clk, 20)

        diag_cfg: Dict[str, Any] = {
            "spi_pc_key": "spi_mode0",
            "spi_cpol": 0,
            "spi_pin_map": (PIN_SPI_MOSI, PIN_SPI_SCLK, PIN_SPI_MISO, PIN_SPI_CSN),
        }

        passes: List[Dict[str, Any]] = []
        repaired_faults: List[str] = []

        for pass_idx in range(1, 5):
            engine = AdaptiveDiagnosticEngine()
            while True:
                probe_id, ig_map = engine.select_next_probe()
                if probe_id is None:
                    break
                outcome, telemetry = await execute_probe_live(
                    probe_id, host, dut, pcs, diag_cfg=diag_cfg
                )
                engine.update(probe_id, outcome, ig_map, telemetry)

            diagnosed_fault, diagnosed_hid = engine.diagnosed()
            repair_record: Dict[str, Any] = {}

            if diagnosed_fault == "HEALTHY":
                passes.append({
                    "pass_index": pass_idx,
                    "diagnosed_fault": diagnosed_fault,
                    "diagnosed_hypothesis": diagnosed_hid,
                    "probes_executed": engine.used_probes,
                    "probe_count": len(engine.used_probes),
                    "final_entropy_bits": round(engine.entropy(), 6),
                    "repair_action": "Confirmed HEALTHY — zero remaining faults",
                })
                break

            if diagnosed_fault == "WRONG_CPHA":
                diag_cfg["spi_pc_key"] = "spi_mode1"
                diag_cfg["spi_cpol"] = 0
                await set_spi_pinsel(host, dut, diag_cfg["spi_pin_map"], cpol=0)
                repair_record = {
                    "action": "Switch Thread 0 SPI mode to Mode 1 (CPOL=0, CPHA=1)",
                    "active_spi_mode": "spi_mode1",
                    "active_pin_map": list(diag_cfg["spi_pin_map"]),
                }
            elif diagnosed_fault == "WRONG_CPOL":
                diag_cfg["spi_pc_key"] = "spi_mode2"
                diag_cfg["spi_cpol"] = 1
                await set_spi_pinsel(host, dut, diag_cfg["spi_pin_map"], cpol=1)
                repair_record = {
                    "action": "Switch Thread 0 SPI mode to Mode 2 (CPOL=1, CPHA=0)",
                    "active_spi_mode": "spi_mode2",
                    "active_pin_map": list(diag_cfg["spi_pin_map"]),
                }
            elif diagnosed_fault == "STUCK_LOW_SDA":
                await host.write(D.thr_csr(1, D.T_PC_CFG), pcs["i2c_recover_9clk"])
                await host.write(D.csr_addr(D.G_CTRL), 1 << 1)
                await wait_thread_done(host, dut, 1)
                await ClockCycles(dut.clk, 20)
                post_obs = await host.read(D.csr_addr(D.PIN_OBS))
                scl_hi = (post_obs >> PIN_I2C_SCL) & 1
                sda_hi = (post_obs >> PIN_I2C_SDA) & 1
                assert scl_hi == 1 and sda_hi == 1, f"I2C bus still wedged after 9-SCL recovery: obs=0x{post_obs:04X}"
                repair_record = {
                    "action": "Execute NXP UM10204 9-SCL open-drain bus recovery + STOP on Thread 1",
                    "post_recovery_bus_idle": {"scl": scl_hi, "sda": sda_hi},
                    "sda_released_after_scl_rises": periph.i2c_rec_rises,
                }
            elif diagnosed_fault == "SWAPPED_WIRES":
                swap_key = diagnosed_hid.split(":", 1)[1]
                healed_pin_map = XBAR_SWAP_CANDIDATES[swap_key]
                diag_cfg["spi_pin_map"] = healed_pin_map
                await set_spi_pinsel(host, dut, healed_pin_map, cpol=diag_cfg["spi_cpol"])
                pinsel_readback = [await host.read(D.csr_addr(D.PINSEL_BASE + p)) for p in range(4)]
                repair_record = {
                    "action": f"Reprogram hardware CSR_PINSEL_BASE for {swap_key} (zero VLIW reload)",
                    "discovered_swap": swap_key,
                    "active_pin_map": list(healed_pin_map),
                    "pinsel_csr_readback_hex": [f"0x{v:02X}" for v in pinsel_readback],
                }
            else:
                raise AssertionError(f"Unexpected unrecoverable fault {diagnosed_fault} in multi-fault test {scen_key}")

            repaired_faults.append(diagnosed_fault)
            passes.append({
                "pass_index": pass_idx,
                "diagnosed_fault": diagnosed_fault,
                "diagnosed_hypothesis": diagnosed_hid,
                "probes_executed": engine.used_probes,
                "probe_count": len(engine.used_probes),
                "final_entropy_bits": round(engine.entropy(), 6),
                "repair": repair_record,
            })

        assert len(passes) == 3, f"{scen_key}: expected 3 passes (Heal #1, Heal #2, Confirm HEALTHY), got {len(passes)}"
        assert set(repaired_faults) == set(injected_faults), (
            f"{scen_key}: repaired {repaired_faults} != injected {list(injected_faults)}"
        )
        assert passes[-1]["diagnosed_fault"] == "HEALTHY", f"{scen_key}: Pass 3 did not confirm HEALTHY: {passes[-1]}"

        # Run fresh verified post-heal transactions inside `heal_verify_active` window for sigrok-cli
        dut.heal_verify_active.value = 1
        await ClockCycles(dut.clk, 24)
        rx, crc_val = await run_spi_transaction(
            host,
            dut,
            pcs[diag_cfg["spi_pc_key"]],
            SPI_HEAL_TX,
            cpol=diag_cfg["spi_cpol"],
            lsb_first=False,
            pin_map=diag_cfg["spi_pin_map"],
        )
        assert rx == SPI_HEAL_EXPECTED_RX and crc_val == 0, (
            f"{scen_key}: post-heal SPI failed: rx={rx}, exp={SPI_HEAL_EXPECTED_RX}, crc={crc_val}"
        )
        assert periph.spi_last_mosi_rx == SPI_HEAL_TX, (
            f"{scen_key}: post-heal SPI peripheral MOSI mismatch: {periph.spi_last_mosi_rx}"
        )

        i2c_verify_info: Dict[str, Any] = {}
        if "STUCK_LOW_SDA" in injected_faults:
            await ClockCycles(dut.clk, 24)
            await host.write(D.thr_csr(1, D.T_PC_CFG), pcs["i2c_tx_verify"])
            i2c_frame = [(I2C_TARGET_ADDR << 1) | 0, *I2C_HEAL_DATA]
            for b in i2c_frame:
                await host.write(D.thr_csr(1, D.T_TXDATA), b)
            await host.write(D.csr_addr(D.G_CTRL), 1 << 1)
            await wait_thread_done(host, dut, 1)
            acks = [(await host.read(D.thr_csr(1, D.T_RXDATA))) & 1 for _ in range(len(i2c_frame))]
            assert acks == [0, 0, 0], f"{scen_key}: post-heal I2C NACKed: {acks}"
            assert periph.i2c_rx_bytes == i2c_frame, f"{scen_key}: post-heal I2C RX mismatch: {periph.i2c_rx_bytes}"
            i2c_verify_info = {
                "fresh_i2c_addr_hex": f"0x{I2C_TARGET_ADDR:02X}",
                "fresh_i2c_data_hex": [f"0x{b:02X}" for b in I2C_HEAL_DATA],
                "acks_received": acks,
            }

        await ClockCycles(dut.clk, 24)
        dut.heal_verify_active.value = 0

        await ClockCycles(dut.clk, 20)
        for t in tasks:
            t.cancel()

        Path("diag_trace.json").write_text(
            json.dumps(
                {
                    "scenario": scen_key,
                    "injected_faults": list(injected_faults),
                    "repaired_faults_order": repaired_faults,
                    "pass_count": len(passes),
                    "confirmed_healthy": (passes[-1]["diagnosed_fault"] == "HEALTHY"),
                    "final_active_config": {
                        "spi_pc_key": diag_cfg["spi_pc_key"],
                        "spi_cpol": diag_cfg["spi_cpol"],
                        "spi_cpha": 1 if diag_cfg["spi_pc_key"] in ("spi_mode1", "spi_mode3") else 0,
                        "spi_pin_map": list(diag_cfg["spi_pin_map"]),
                    },
                    "passes": passes,
                    "post_heal_spi": {
                        "fresh_tx_hex": [f"0x{b:02X}" for b in SPI_HEAL_TX],
                        "fresh_rx_hex": [f"0x{b:02X}" for b in rx],
                        "hw_crc0_residue": f"0x{crc_val:02X}",
                    },
                    "post_heal_i2c": i2c_verify_info,
                },
                indent=2,
            ) + "\n",
            encoding="utf-8",
        )

    # Register one cocotb test entry point per ground-truth single-fault state (12 states)
    @cocotb.test()
    async def sim_fault_HEALTHY(dut):
        await _run_fault_scenario(dut, "HEALTHY")

    @cocotb.test()
    async def sim_fault_WRONG_CPOL(dut):
        await _run_fault_scenario(dut, "WRONG_CPOL")

    @cocotb.test()
    async def sim_fault_WRONG_CPHA(dut):
        await _run_fault_scenario(dut, "WRONG_CPHA")

    @cocotb.test()
    async def sim_fault_BIT_ORDER_LSB(dut):
        await _run_fault_scenario(dut, "BIT_ORDER_LSB")

    @cocotb.test()
    async def sim_fault_STUCK_LOW_SDA(dut):
        await _run_fault_scenario(dut, "STUCK_LOW_SDA")

    @cocotb.test()
    async def sim_fault_SWAPPED_WIRES(dut):
        await _run_fault_scenario(dut, "SWAPPED_WIRES")

    @cocotb.test()
    async def sim_fault_DROPPED_CLOCK_EDGE(dut):
        await _run_fault_scenario(dut, "DROPPED_CLOCK_EDGE")

    @cocotb.test()
    async def sim_fault_BAUD_DRIFT_FAST(dut):
        await _run_fault_scenario(dut, "BAUD_DRIFT_FAST")

    @cocotb.test()
    async def sim_fault_BAUD_DRIFT_SLOW(dut):
        await _run_fault_scenario(dut, "BAUD_DRIFT_SLOW")

    @cocotb.test()
    async def sim_fault_CRC_BIT_FLIP(dut):
        await _run_fault_scenario(dut, "CRC_BIT_FLIP")

    @cocotb.test()
    async def sim_fault_MISSING_PULLUP(dut):
        await _run_fault_scenario(dut, "MISSING_PULLUP")

    @cocotb.test()
    async def sim_fault_SHORTED_HIGH_MISO(dut):
        await _run_fault_scenario(dut, "SHORTED_HIGH_MISO")

    # Register cocotb entry points for simultaneous 2-fault closed-loop iterative repair
    @cocotb.test()
    async def sim_multi_WRONG_CPHA_AND_STUCK_LOW_SDA(dut):
        await _run_multi_fault_scenario(
            dut, "WRONG_CPHA_AND_STUCK_LOW_SDA", MULTI_FAULT_SCENARIOS["WRONG_CPHA_AND_STUCK_LOW_SDA"]
        )

    @cocotb.test()
    async def sim_multi_SWAPPED_WIRES_AND_WRONG_CPHA(dut):
        await _run_multi_fault_scenario(
            dut, "SWAPPED_WIRES_AND_WRONG_CPHA", MULTI_FAULT_SCENARIOS["SWAPPED_WIRES_AND_WRONG_CPHA"]
        )


# =============================================================================
# External-Pin VCD Parser & Unmodified sigrok-cli 0.7.2 Decoder Harness
# =============================================================================
def parse_vcd_external_pins(vcd_path: Path) -> Dict[str, List[int]]:
    """Sample ONLY top-level external pins on rising clk (zero internal RTL signals)."""
    wanted = {
        "clk", "rst_n", "uio_in", "uio_out", "uio_oe",
        "uio_contention", "heal_verify_active",
    }
    id_to_name: Dict[str, str] = {}
    scope_stack: List[str] = []
    values: Dict[str, int] = {k: 0 for k in wanted}
    valid_flags: Dict[str, bool] = {k: False for k in wanted}
    samples: Dict[str, List[int]] = {k: [] for k in wanted if k != "clk"}

    in_defs = True
    prev_clk = 0

    with vcd_path.open("r", encoding="utf-8", errors="replace") as fh:
        for raw_line in fh:
            line = raw_line.strip()
            if not line:
                continue
            if in_defs:
                if line.startswith("$scope"):
                    parts = line.split()
                    if len(parts) >= 3:
                        scope_stack.append(parts[2])
                elif line.startswith("$upscope"):
                    if scope_stack:
                        scope_stack.pop()
                elif line.startswith("$var"):
                    parts = line.split()
                    if len(parts) >= 5 and scope_stack == ["tb_fault_diag"]:
                        sym = parts[3]
                        ref = parts[4].split("[")[0]
                        if ref in wanted:
                            id_to_name[sym] = ref
                elif line.startswith("$enddefinitions"):
                    in_defs = False
                continue

            c0 = line[0]
            if c0 == "#":
                cur_clk = values["clk"]
                if prev_clk == 0 and cur_clk == 1 and valid_flags["rst_n"] and values["rst_n"] == 1:
                    for k in samples:
                        samples[k].append(values[k])
                prev_clk = cur_clk
            elif c0 in ("0", "1", "x", "X", "z", "Z"):
                name = id_to_name.get(line[1:])
                if name is not None:
                    if c0 in ("0", "1"):
                        values[name] = 1 if c0 == "1" else 0
                        valid_flags[name] = True
                    else:
                        values[name] = 0
                        valid_flags[name] = False
            elif c0 in ("b", "B"):
                sp = line.find(" ")
                if sp != -1:
                    bits = line[1:sp]
                    name = id_to_name.get(line[sp + 1 :])
                    if name is not None:
                        clean = bits.replace("x", "0").replace("X", "0").replace("z", "0").replace("Z", "0")
                        values[name] = int(clean, 2) if clean else 0
                        valid_flags[name] = ("x" not in bits.lower() and "z" not in bits.lower())

    if prev_clk == 0 and values["clk"] == 1 and valid_flags["rst_n"] and values["rst_n"] == 1:
        for k in samples:
            samples[k].append(values[k])
    return samples


def write_sigrok_csv(csv_path: Path, channel_names: Sequence[str], rows: Sequence[Sequence[int]]) -> None:
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    lines = [",".join(channel_names)]
    for row in rows:
        lines.append(",".join("1" if v else "0" for v in row))
    csv_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def run_sigrok(
    csv_path: Path,
    protocol_spec: str,
    annotations: Optional[str] = None,
    samplerate: int = SYS_CLK_HZ,
) -> List[str]:
    cmd = [
        SIGROK_CLI,
        "-i", str(csv_path),
        "-I", f"csv:header=true:samplerate={samplerate}",
        "-P", protocol_spec,
    ]
    if annotations:
        cmd += ["-A", annotations]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
    if p.returncode != 0:
        raise RuntimeError(
            f"sigrok-cli failed (rc={p.returncode}): {' '.join(cmd)}\n"
            f"stdout: {p.stdout[-800:]}\nstderr: {p.stderr[-800:]}"
        )
    return [ln.strip() for ln in p.stdout.splitlines() if ln.strip()]


# =============================================================================
# Live RTL Compilation + Parallel Simulation Cache
# =============================================================================
_SIM_CACHE: Dict[str, Any] = {}
_REPORT_DATA: Dict[str, Any] = {
    "model_verification": {},
    "scenarios": {},
    "self_heal_sigrok": {},
    "multi_fault_iterative_heal": {},
}
_START_TIME = time.monotonic()


def _cocotb_cfg(*args: str) -> str:
    return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *args], text=True).strip()


def _ensure_all_live_rtl_runs() -> Dict[str, Dict[str, Any]]:
    if "error" in _SIM_CACHE:
        raise _SIM_CACHE["error"]
    if "runs" in _SIM_CACHE:
        return _SIM_CACHE["runs"]
    try:
        return _run_all_live_rtl_scenarios()
    except Exception as exc:
        _SIM_CACHE["error"] = exc
        raise


def _run_all_live_rtl_scenarios() -> Dict[str, Dict[str, Any]]:
    WORK_DIR.mkdir(parents=True, exist_ok=True)
    tb_v = WORK_DIR / "tb_fault_diag.v"
    tb_v.write_text(TB_FAULT_DIAG_VERILOG, encoding="utf-8")
    vvp_path = WORK_DIR / "tb_fault_diag.vvp"

    sources = [
        _SRAM_DIR / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
        _SRAM_DIR / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
        _V01_SRC / "braavos_host_spi.v",
        _V01_SRC / "braavos_fifo.v",
        _V01_SRC / "braavos_crc.v",
        _V01_SRC / "braavos_byte_engine.v",
        _RTL_DIR / "braavos_v02_barrel_core.v",
        _RTL_DIR / "braavos_v02_pin_fe.v",
        _RTL_DIR / "braavos_v02_la_fuzzer.v",
        _RTL_DIR / "braavos_v02_dpll.v",
        _RTL_DIR / "ext1_pin_glitch_filter.v",
        _RTL_DIR / "ext2_thread_xbar_dma.v",
        _RTL_DIR / "ext3_tcam_auto_fuzzer.v",
        _RTL_DIR / "braavos_pair.v",
        _RTL_DIR / "braavos_v02_top.v",
        tb_v,
    ]
    subprocess.run(
        [
            "iverilog", "-g2005", "-DFUNCTIONAL", "-DSIM",
            f"-I{_RTL_DIR}", "-s", "tb_fault_diag",
            "-o", str(vvp_path),
            *[str(s) for s in sources],
        ],
        check=True,
        capture_output=True,
        text=True,
    )

    vpi_entry = _cocotb_cfg("--lib-entry", "vpi", "icarus")
    libpython = _cocotb_cfg("--libpython")
    pygpi_ep = _cocotb_cfg("--pygpi-entry-point")
    pybin = _cocotb_cfg("--python-bin")

    def _run_one(run_key: str, scen_name: str) -> Tuple[str, Dict[str, Any]]:
        scen_dir = WORK_DIR / scen_name
        scen_dir.mkdir(parents=True, exist_ok=True)
        env = os.environ.copy()
        env["PYGPI_PYTHON_BIN"] = pybin
        env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
        env["FAULTDIAG_COCOTB"] = "1"
        env["COCOTB_TEST_MODULES"] = "test_fault_diagnosis_v038"
        env["COCOTB_TOPLEVEL"] = "tb_fault_diag"
        env["COCOTB_TEST_FILTER"] = f"{scen_name}$"
        env["COCOTB_RESULTS_FILE"] = str(scen_dir / "results.xml")
        env["COCOTB_LOG_LEVEL"] = "WARNING"
        env["PYTHONPATH"] = f"{_THIS_DIR}:{_SW_DIR}:{_V01_SW_DIR}:{env.get('PYTHONPATH', '')}"

        p = subprocess.run(
            ["vvp", "-m", vpi_entry, str(vvp_path)],
            cwd=scen_dir,
            env=env,
            capture_output=True,
            text=True,
            timeout=60,
        )
        vcd = scen_dir / "diag.vcd"
        trace_file = scen_dir / "diag_trace.json"
        if p.returncode != 0 or not vcd.exists() or not trace_file.exists():
            raise RuntimeError(
                f"Scenario {scen_name} failed (rc={p.returncode}):\n"
                f"stdout:\n{p.stdout[-1000:]}\nstderr:\n{p.stderr[-1000:]}"
            )
        xml_txt = (scen_dir / "results.xml").read_text(encoding="utf-8")
        if "<failure" in xml_txt or "<error" in xml_txt:
            raise RuntimeError(f"Cocotb scenario {scen_name} reported failure:\n{xml_txt[-1000:]}")

        trace = json.loads(trace_file.read_text(encoding="utf-8"))
        samples = parse_vcd_external_pins(vcd)

        # Check strict hardware safety invariants across the ENTIRE live RTL trace
        od_mask = (1 << PIN_I2C_SCL) | (1 << PIN_I2C_SDA)
        od_violations = sum(
            1 for o, e in zip(samples["uio_out"], samples["uio_oe"]) if ((o & e) & od_mask) != 0
        )
        contention_cycles = sum(1 for c in samples["uio_contention"] if c != 0)

        return run_key, {
            "trace": trace,
            "vcd": vcd,
            "samples": samples,
            "total_sim_cycles": len(samples["uio_in"]),
            "open_drain_violations": od_violations,
            "contention_cycles": contention_cycles,
        }

    # Schedule longest scenarios first (multi-fault + 4-probe SWAPPED_WIRES) to balance multi-core workers
    _heavy_first = [
        "SWAPPED_WIRES",
        "DROPPED_CLOCK_EDGE",
        "BIT_ORDER_LSB",
        "WRONG_CPHA",
        "WRONG_CPOL",
    ]
    ordered_faults = [fs for fs in _heavy_first if fs in FAULT_STATES] + [
        fs for fs in FAULT_STATES if fs not in _heavy_first
    ]
    jobs: List[Tuple[str, str]] = [
        (f"multi:{mk}", f"sim_multi_{mk}") for mk in reversed(list(MULTI_FAULT_SCENARIOS))
    ]
    jobs += [(fs, f"sim_fault_{fs}") for fs in ordered_faults]

    runs: Dict[str, Dict[str, Any]] = {}
    max_workers = min(len(jobs), os.cpu_count() or 4)
    with concurrent.futures.ThreadPoolExecutor(max_workers=max_workers) as pool:
        futs = [pool.submit(_run_one, rk, sn) for rk, sn in jobs]
        for fut in concurrent.futures.as_completed(futs):
            rk, data = fut.result()
            runs[rk] = data

    _SIM_CACHE["runs"] = runs
    return runs


def _get_tool_version(cmd: List[str]) -> str:
    try:
        out = subprocess.check_output(cmd, text=True, stderr=subprocess.STDOUT, timeout=10)
        return out.splitlines()[0].strip() if out else "unknown"
    except Exception:
        return "unknown"


def _write_results_json() -> None:
    if (
        not _REPORT_DATA["scenarios"]
        and not _REPORT_DATA["self_heal_sigrok"]
        and not _REPORT_DATA["multi_fault_iterative_heal"]
    ):
        return
    RESULTS_JSON.parent.mkdir(parents=True, exist_ok=True)
    scens = _REPORT_DATA["scenarios"]
    heals = _REPORT_DATA["self_heal_sigrok"]
    multis = _REPORT_DATA["multi_fault_iterative_heal"]

    total_states = len(scens)
    exact_matches = sum(1 for v in scens.values() if v.get("exact_match"))
    false_diagnoses = total_states - exact_matches
    probe_counts = [v["probe_count"] for v in scens.values()]
    mean_probes = round(sum(probe_counts) / len(probe_counts), 3) if probe_counts else 0.0
    max_probes = max(probe_counts) if probe_counts else 0
    min_probes = min(probe_counts) if probe_counts else 0
    exhaustive_probes = len(PROBE_IDS)
    probe_reduction_pct = (
        round((1.0 - (mean_probes / exhaustive_probes)) * 100.0, 2) if probe_counts else 0.0
    )
    total_od_violations = (
        sum(v.get("open_drain_violations", 0) for v in scens.values())
        + sum(v.get("open_drain_violations", 0) for v in multis.values())
    )
    total_contention_cycles = (
        sum(v.get("contention_cycles", 0) for v in scens.values())
        + sum(v.get("contention_cycles", 0) for v in multis.values())
    )

    heals_total = len(heals)
    heals_passed = sum(1 for v in heals.values() if v.get("pass"))
    multi_total = len(multis)
    multi_passed = sum(1 for v in multis.values() if v.get("pass"))

    payload = {
        "suite": "BRAAVOS v0.3.8/v0.3.10 Model-Based Hardware Fault Diagnosis Autonomous Demo (Frozen v0.3.3 RTL)",
        "methodology": "de Kleer & Williams GDE with Adaptive Shannon Information-Gain Probe Selection + Iterative Multi-Fault Repair",
        "sys_clk_hz": SYS_CLK_HZ,
        "tools": {
            "sigrok_cli": _get_tool_version([SIGROK_CLI, "--version"]),
            "iverilog": _get_tool_version(["iverilog", "-V"]),
        },
        "summary": {
            "ground_truth_states_tested": total_states,
            "exact_localizations": exact_matches,
            "localization_accuracy_pct": round((100.0 * exact_matches / total_states), 2) if total_states else 0.0,
            "false_diagnoses": false_diagnoses,
            "mean_adaptive_probes": mean_probes,
            "min_adaptive_probes": min_probes,
            "max_adaptive_probes": max_probes,
            "exhaustive_scan_probes": exhaustive_probes,
            "mean_probe_reduction_pct": probe_reduction_pct,
            "total_open_drain_violations": total_od_violations,
            "total_contention_cycles": total_contention_cycles,
            "closed_loop_self_heal_total": heals_total,
            "closed_loop_self_heal_passed": heals_passed,
            "multi_fault_iterative_heal_total": multi_total,
            "multi_fault_iterative_heal_passed": multi_passed,
            "all_pass": (
                total_states == len(FAULT_STATES)
                and exact_matches == len(FAULT_STATES)
                and false_diagnoses == 0
                and total_od_violations == 0
                and total_contention_cycles == 0
                and heals_total == len(RECOVERABLE_FAULTS)
                and heals_passed == len(RECOVERABLE_FAULTS)
                and multi_total == len(MULTI_FAULT_SCENARIOS)
                and multi_passed == len(MULTI_FAULT_SCENARIOS)
            ),
            "elapsed_seconds": round(time.monotonic() - _START_TIME, 3),
        },
        "probes": PROBE_DESCRIPTIONS,
        "model_verification": _REPORT_DATA["model_verification"],
        "scenarios": scens,
        "closed_loop_self_heal": heals,
        "multi_fault_iterative_heal": multis,
    }
    RESULTS_JSON.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")


if os.environ.get("BRAAVOS_WRITE_RESULTS") == "1":
    atexit.register(_write_results_json)


# =============================================================================
# Pytest Verification Suite
# =============================================================================
def test_diagnostic_engine_information_gain_model():
    """Verify exact Shannon information-gain identifiability across all 12 fault states."""
    # Every hypothesis in the fault signature table must have a unique 6-probe signature vector
    sig_vectors = {hid: tuple(FAULT_SIGNATURES[hid][p] for p in PROBE_IDS) for hid in FAULT_SIGNATURES}
    assert len(set(sig_vectors.values())) == len(sig_vectors), "Ambiguous fault signature collision!"

    # Verify pure model dry-run converges to entropy == 0.0 bits for every ground-truth state
    plan_summary: Dict[str, Any] = {}
    for fs in FAULT_STATES:
        target_hid = f"SWAPPED_WIRES:{GROUND_TRUTH_SWAP_KEY}" if fs == "SWAPPED_WIRES" else fs
        eng = AdaptiveDiagnosticEngine()
        while True:
            p, ig = eng.select_next_probe()
            if p is None:
                break
            assert ig[p] > 0.0
            eng.update(p, FAULT_SIGNATURES[target_hid][p], ig, {})
        diag_cls, diag_hid = eng.diagnosed()
        assert diag_cls == fs
        assert diag_hid == target_hid
        assert eng.entropy() == 0.0
        plan_summary[fs] = {
            "probes": eng.used_probes,
            "probe_count": len(eng.used_probes),
        }

    counts = [v["probe_count"] for v in plan_summary.values()]
    mean_c = sum(counts) / len(counts)
    assert mean_c < len(PROBE_IDS), f"Adaptive engine failed to beat exhaustive scan: {mean_c}"
    # Confirm every single probe P1..P6 is actively utilized across the 12-state diagnostic tree
    used_set = {p for v in plan_summary.values() for p in v["probes"]}
    assert used_set == set(PROBE_IDS), f"Unused probes in diagnostic tree: {set(PROBE_IDS) - used_set}"

    _REPORT_DATA["model_verification"] = {
        "pass": True,
        "unique_hypotheses": len(sig_vectors),
        "all_probes_utilized": sorted(used_set),
        "theoretical_mean_probes": round(mean_c, 3),
        "theoretical_max_probes": max(counts),
        "per_state_optimal_plan": plan_summary,
    }


def test_fault_localization_all_12_states_live_rtl():
    """Verify 12/12 (100%) exact fault localization (including BAUD_DRIFT_SLOW -13%) on live frozen v0.3.3 RTL."""
    runs = _ensure_all_live_rtl_runs()

    for fs in FAULT_STATES:
        r = runs[fs]
        tr = r["trace"]
        assert tr["exact_match"] is True, f"Fault {fs} misdiagnosed as {tr['diagnosed_fault']}"
        assert tr["diagnosed_fault"] == fs
        assert tr["final_entropy_bits"] == 0.0
        assert r["open_drain_violations"] == 0, f"{fs}: OD violations = {r['open_drain_violations']}"
        assert r["contention_cycles"] == 0, f"{fs}: contention cycles = {r['contention_cycles']}"

        _REPORT_DATA["scenarios"][fs] = {
            "ground_truth": fs,
            "diagnosed_fault": tr["diagnosed_fault"],
            "diagnosed_hypothesis": tr["diagnosed_hypothesis"],
            "exact_match": tr["exact_match"],
            "probes_executed": tr["probes_executed"],
            "probe_count": tr["probe_count"],
            "exhaustive_probe_count": tr["exhaustive_probe_count"],
            "final_entropy_bits": tr["final_entropy_bits"],
            "total_sim_cycles": r["total_sim_cycles"],
            "open_drain_violations": r["open_drain_violations"],
            "contention_cycles": r["contention_cycles"],
            "decision_trace": tr["decision_trace"],
        }

    probe_counts = [runs[fs]["trace"]["probe_count"] for fs in FAULT_STATES]
    mean_probes = sum(probe_counts) / len(probe_counts)
    assert len(probe_counts) == 12
    assert mean_probes < 3.0, f"Expected mean adaptive probes < 3.0, got {mean_probes:.2f}"
    assert max(probe_counts) <= 4, f"Expected max adaptive probes <= 4, got {max(probe_counts)}"


def _extract_heal_window(samples: Dict[str, List[int]]) -> Tuple[int, int]:
    idxs = [i for i, v in enumerate(samples["heal_verify_active"]) if v]
    assert idxs, "heal_verify_active window never asserted in VCD!"
    return idxs[0], idxs[-1] + 1


def test_closed_loop_self_heal_wrong_cpha_sigrok():
    """Verify WRONG_CPHA: diagnose -> auto-switch SPI Mode 1 -> fresh live waveform verified by sigrok-cli."""
    runs = _ensure_all_live_rtl_runs()
    r = runs["WRONG_CPHA"]
    samples = r["samples"]
    assert r["open_drain_violations"] == 0
    assert r["contention_cycles"] == 0

    lo, hi = _extract_heal_window(samples)
    uin = samples["uio_in"][lo:hi]
    rows = [
        (
            (v >> PIN_SPI_CSN) & 1,
            (v >> PIN_SPI_SCLK) & 1,
            (v >> PIN_SPI_MOSI) & 1,
            (v >> PIN_SPI_MISO) & 1,
        )
        for v in uin
    ]
    csv_path = WORK_DIR / "heal_wrong_cpha_spi_mode1.csv"
    write_sigrok_csv(csv_path, ["cs", "sclk", "mosi", "miso"], rows)

    proto_spec = "spi:cs=cs:clk=sclk:mosi=mosi:miso=miso:cpol=0:cpha=1:bitorder=msb-first:wordsize=8"
    mosi_lines = run_sigrok(csv_path, proto_spec, annotations="spi=mosi-data")
    miso_lines = run_sigrok(csv_path, proto_spec, annotations="spi=miso-data")
    dec_mosi = [int(ln.split(":", 1)[1].strip(), 16) for ln in mosi_lines]
    dec_miso = [int(ln.split(":", 1)[1].strip(), 16) for ln in miso_lines]

    ok = (dec_mosi == SPI_HEAL_TX and dec_miso == SPI_HEAL_EXPECTED_RX)
    _REPORT_DATA["self_heal_sigrok"]["WRONG_CPHA"] = {
        "pass": ok,
        "probes_to_diagnose": r["trace"]["probes_executed"],
        "rtl_self_heal": r["trace"]["self_heal"],
        "sigrok_decoder": f"sigrok-cli -P {proto_spec}",
        "expected_mosi_hex": [f"0x{b:02X}" for b in SPI_HEAL_TX],
        "decoded_mosi_hex": [f"0x{b:02X}" for b in dec_mosi],
        "expected_miso_hex": [f"0x{b:02X}" for b in SPI_HEAL_EXPECTED_RX],
        "decoded_miso_hex": [f"0x{b:02X}" for b in dec_miso],
        "sigrok_mosi_raw": mosi_lines,
        "sigrok_miso_raw": miso_lines,
        "open_drain_violations": r["open_drain_violations"],
        "contention_cycles": r["contention_cycles"],
    }
    assert dec_mosi == SPI_HEAL_TX, f"sigrok SPI Mode 1 MOSI mismatch: exp {SPI_HEAL_TX}, got {dec_mosi}"
    assert dec_miso == SPI_HEAL_EXPECTED_RX, f"sigrok SPI Mode 1 MISO mismatch: exp {SPI_HEAL_EXPECTED_RX}, got {dec_miso}"


def test_closed_loop_self_heal_stuck_low_sda_sigrok():
    """Verify STUCK_LOW_SDA: diagnose -> 9-SCL I2C recovery -> fresh I2C write verified by sigrok-cli."""
    runs = _ensure_all_live_rtl_runs()
    r = runs["STUCK_LOW_SDA"]
    samples = r["samples"]
    assert r["open_drain_violations"] == 0
    assert r["contention_cycles"] == 0

    lo, hi = _extract_heal_window(samples)
    uin = samples["uio_in"][lo:hi]
    rows = [((v >> PIN_I2C_SCL) & 1, (v >> PIN_I2C_SDA) & 1) for v in uin]
    csv_path = WORK_DIR / "heal_stuck_low_sda_i2c.csv"
    write_sigrok_csv(csv_path, ["scl", "sda"], rows)

    proto_spec = "i2c:scl=scl:sda=sda:address_format=shifted"
    sigrok_lines = run_sigrok(csv_path, proto_spec, annotations="i2c=addr-data")
    decoded_events = [ln.split(":", 1)[1].strip() for ln in sigrok_lines]
    expected_events = [
        "Start",
        "Write",
        f"Address write: {I2C_TARGET_ADDR:02X}",
        "ACK",
        f"Data write: {I2C_HEAL_DATA[0]:02X}",
        "ACK",
        f"Data write: {I2C_HEAL_DATA[1]:02X}",
        "ACK",
        "Stop",
    ]

    ok = (decoded_events == expected_events and r["open_drain_violations"] == 0)
    _REPORT_DATA["self_heal_sigrok"]["STUCK_LOW_SDA"] = {
        "pass": ok,
        "probes_to_diagnose": r["trace"]["probes_executed"],
        "rtl_self_heal": r["trace"]["self_heal"],
        "sigrok_decoder": f"sigrok-cli -P {proto_spec}",
        "sigrok_expected_events": expected_events,
        "sigrok_decoded_events": decoded_events,
        "sigrok_raw_output": sigrok_lines,
        "open_drain_violations": r["open_drain_violations"],
        "contention_cycles": r["contention_cycles"],
    }
    assert decoded_events == expected_events, (
        f"sigrok I2C decode mismatch:\nexp={expected_events}\ngot={decoded_events}"
    )


def test_closed_loop_self_heal_swapped_wires_sigrok():
    """Verify SWAPPED_WIRES: diagnose via PINSEL sweep -> reprogram crossbar -> fresh SPI verified by sigrok-cli."""
    runs = _ensure_all_live_rtl_runs()
    r = runs["SWAPPED_WIRES"]
    samples = r["samples"]
    assert r["open_drain_violations"] == 0
    assert r["contention_cycles"] == 0

    p_mosi, p_sclk, p_miso, p_csn = XBAR_SWAP_CANDIDATES[GROUND_TRUTH_SWAP_KEY]
    lo, hi = _extract_heal_window(samples)
    uin = samples["uio_in"][lo:hi]
    # Sample external PHYSICAL wires after BRAAVOS dynamically swapped CSR_PINSEL_BASE
    rows = [
        (
            (v >> p_csn) & 1,
            (v >> p_sclk) & 1,
            (v >> p_mosi) & 1,
            (v >> p_miso) & 1,
        )
        for v in uin
    ]
    csv_path = WORK_DIR / "heal_swapped_wires_spi_xbar.csv"
    write_sigrok_csv(csv_path, ["cs", "sclk", "mosi", "miso"], rows)

    proto_spec = "spi:cs=cs:clk=sclk:mosi=mosi:miso=miso:cpol=0:cpha=0:bitorder=msb-first:wordsize=8"
    mosi_lines = run_sigrok(csv_path, proto_spec, annotations="spi=mosi-data")
    miso_lines = run_sigrok(csv_path, proto_spec, annotations="spi=miso-data")
    dec_mosi = [int(ln.split(":", 1)[1].strip(), 16) for ln in mosi_lines]
    dec_miso = [int(ln.split(":", 1)[1].strip(), 16) for ln in miso_lines]

    ok = (dec_mosi == SPI_HEAL_TX and dec_miso == SPI_HEAL_EXPECTED_RX and r["contention_cycles"] == 0)
    _REPORT_DATA["self_heal_sigrok"]["SWAPPED_WIRES"] = {
        "pass": ok,
        "probes_to_diagnose": r["trace"]["probes_executed"],
        "physical_swapped_pins": {
            "MOSI": f"uio[{p_mosi}]",
            "SCLK": f"uio[{p_sclk}]",
            "MISO": f"uio[{p_miso}]",
            "CSN": f"uio[{p_csn}]",
        },
        "rtl_self_heal": r["trace"]["self_heal"],
        "sigrok_decoder": f"sigrok-cli -P {proto_spec}",
        "expected_mosi_hex": [f"0x{b:02X}" for b in SPI_HEAL_TX],
        "decoded_mosi_hex": [f"0x{b:02X}" for b in dec_mosi],
        "expected_miso_hex": [f"0x{b:02X}" for b in SPI_HEAL_EXPECTED_RX],
        "decoded_miso_hex": [f"0x{b:02X}" for b in dec_miso],
        "sigrok_mosi_raw": mosi_lines,
        "sigrok_miso_raw": miso_lines,
        "open_drain_violations": r["open_drain_violations"],
        "contention_cycles": r["contention_cycles"],
    }
    assert dec_mosi == SPI_HEAL_TX, f"sigrok swapped-wire SPI MOSI mismatch: exp {SPI_HEAL_TX}, got {dec_mosi}"
    assert dec_miso == SPI_HEAL_EXPECTED_RX, (
        f"sigrok swapped-wire SPI MISO mismatch: exp {SPI_HEAL_EXPECTED_RX}, got {dec_miso}"
    )


def test_05_multi_fault_iterative_diagnose_and_heal():
    """Verify closed-loop iterative multi-fault diagnosis & repair for 2 simultaneous faults at once."""
    runs = _ensure_all_live_rtl_runs()

    for scen_key, injected_faults in MULTI_FAULT_SCENARIOS.items():
        r = runs[f"multi:{scen_key}"]
        tr = r["trace"]
        samples = r["samples"]

        assert r["open_drain_violations"] == 0, f"{scen_key}: OD violations = {r['open_drain_violations']}"
        assert r["contention_cycles"] == 0, f"{scen_key}: contention cycles = {r['contention_cycles']}"
        assert tr["pass_count"] == 3, f"{scen_key}: expected 3 passes, got {tr['pass_count']}"
        assert tr["confirmed_healthy"] is True, f"{scen_key}: Pass 3 did not confirm HEALTHY"
        assert set(tr["repaired_faults_order"]) == set(injected_faults), (
            f"{scen_key}: repaired {tr['repaired_faults_order']} != injected {list(injected_faults)}"
        )

        cfg = tr["final_active_config"]
        p_mosi, p_sclk, p_miso, p_csn = cfg["spi_pin_map"]
        cpol = cfg["spi_cpol"]
        cpha = cfg["spi_cpha"]

        lo, hi = _extract_heal_window(samples)
        uin = samples["uio_in"][lo:hi]

        # Independently verify post-heal SPI transaction via sigrok-cli on physical pins
        spi_rows = [
            (
                (v >> p_csn) & 1,
                (v >> p_sclk) & 1,
                (v >> p_mosi) & 1,
                (v >> p_miso) & 1,
            )
            for v in uin
        ]
        spi_csv = WORK_DIR / f"multi_heal_{scen_key.lower()}_spi.csv"
        write_sigrok_csv(spi_csv, ["cs", "sclk", "mosi", "miso"], spi_rows)
        spi_spec = (
            f"spi:cs=cs:clk=sclk:mosi=mosi:miso=miso:cpol={cpol}:cpha={cpha}:bitorder=msb-first:wordsize=8"
        )
        mosi_lines = run_sigrok(spi_csv, spi_spec, annotations="spi=mosi-data")
        miso_lines = run_sigrok(spi_csv, spi_spec, annotations="spi=miso-data")
        dec_mosi = [int(ln.split(":", 1)[1].strip(), 16) for ln in mosi_lines]
        dec_miso = [int(ln.split(":", 1)[1].strip(), 16) for ln in miso_lines]

        assert dec_mosi == SPI_HEAL_TX, f"{scen_key}: sigrok SPI MOSI mismatch: exp {SPI_HEAL_TX}, got {dec_mosi}"
        assert dec_miso == SPI_HEAL_EXPECTED_RX, (
            f"{scen_key}: sigrok SPI MISO mismatch: exp {SPI_HEAL_EXPECTED_RX}, got {dec_miso}"
        )

        i2c_sigrok_report: Dict[str, Any] = {}
        i2c_ok = True
        if "STUCK_LOW_SDA" in injected_faults:
            i2c_rows = [((v >> PIN_I2C_SCL) & 1, (v >> PIN_I2C_SDA) & 1) for v in uin]
            i2c_csv = WORK_DIR / f"multi_heal_{scen_key.lower()}_i2c.csv"
            write_sigrok_csv(i2c_csv, ["scl", "sda"], i2c_rows)
            i2c_spec = "i2c:scl=scl:sda=sda:address_format=shifted"
            i2c_lines = run_sigrok(i2c_csv, i2c_spec, annotations="i2c=addr-data")
            dec_events = [ln.split(":", 1)[1].strip() for ln in i2c_lines]
            exp_events = [
                "Start",
                "Write",
                f"Address write: {I2C_TARGET_ADDR:02X}",
                "ACK",
                f"Data write: {I2C_HEAL_DATA[0]:02X}",
                "ACK",
                f"Data write: {I2C_HEAL_DATA[1]:02X}",
                "ACK",
                "Stop",
            ]
            i2c_ok = (dec_events == exp_events)
            i2c_sigrok_report = {
                "sigrok_decoder": f"sigrok-cli -P {i2c_spec}",
                "sigrok_expected_events": exp_events,
                "sigrok_decoded_events": dec_events,
                "sigrok_raw_output": i2c_lines,
            }
            assert i2c_ok, f"{scen_key}: sigrok I2C decode mismatch:\nexp={exp_events}\ngot={dec_events}"

        ok = (
            dec_mosi == SPI_HEAL_TX
            and dec_miso == SPI_HEAL_EXPECTED_RX
            and i2c_ok
            and r["open_drain_violations"] == 0
            and r["contention_cycles"] == 0
        )
        _REPORT_DATA["multi_fault_iterative_heal"][scen_key] = {
            "pass": ok,
            "injected_faults": list(injected_faults),
            "repaired_faults_order": tr["repaired_faults_order"],
            "pass_count": tr["pass_count"],
            "confirmed_healthy": tr["confirmed_healthy"],
            "final_active_config": cfg,
            "passes": tr["passes"],
            "sigrok_spi": {
                "sigrok_decoder": f"sigrok-cli -P {spi_spec}",
                "expected_mosi_hex": [f"0x{b:02X}" for b in SPI_HEAL_TX],
                "decoded_mosi_hex": [f"0x{b:02X}" for b in dec_mosi],
                "expected_miso_hex": [f"0x{b:02X}" for b in SPI_HEAL_EXPECTED_RX],
                "decoded_miso_hex": [f"0x{b:02X}" for b in dec_miso],
                "sigrok_mosi_raw": mosi_lines,
                "sigrok_miso_raw": miso_lines,
            },
            "sigrok_i2c": i2c_sigrok_report,
            "total_sim_cycles": r["total_sim_cycles"],
            "open_drain_violations": r["open_drain_violations"],
            "contention_cycles": r["contention_cycles"],
        }
        assert ok


# =============================================================================
# Standalone Runner (`python3 v02/verif/test_fault_diagnosis_v038.py`)
# =============================================================================
def main() -> int:
    tests = [
        ("test_diagnostic_engine_information_gain_model", test_diagnostic_engine_information_gain_model),
        ("test_fault_localization_all_12_states_live_rtl", test_fault_localization_all_12_states_live_rtl),
        ("test_closed_loop_self_heal_wrong_cpha_sigrok", test_closed_loop_self_heal_wrong_cpha_sigrok),
        ("test_closed_loop_self_heal_stuck_low_sda_sigrok", test_closed_loop_self_heal_stuck_low_sda_sigrok),
        ("test_closed_loop_self_heal_swapped_wires_sigrok", test_closed_loop_self_heal_swapped_wires_sigrok),
        ("test_05_multi_fault_iterative_diagnose_and_heal", test_05_multi_fault_iterative_diagnose_and_heal),
    ]
    print("=" * 78)
    print("  BRAAVOS v0.3.8/v0.3.10 — Model-Based Hardware Fault Diagnosis (Frozen v0.3.3)")
    print("=" * 78)
    failures = 0
    for name, fn in tests:
        t0 = time.monotonic()
        try:
            fn()
            dt = time.monotonic() - t0
            print(f"  [PASS] {name} ({dt:.2f}s)")
        except Exception as exc:
            dt = time.monotonic() - t0
            failures += 1
            print(f"  [FAIL] {name} ({dt:.2f}s): {exc}")
    _write_results_json()
    elapsed = time.monotonic() - _START_TIME
    print("-" * 78)
    print(f"  Result: {len(tests) - failures}/{len(tests)} PASSED in {elapsed:.2f}s")
    print(f"  Report: {RESULTS_JSON}")
    print("=" * 78)
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
