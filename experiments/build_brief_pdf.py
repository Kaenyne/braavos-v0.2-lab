#!/usr/bin/env python3
"""Generate the BRAAVOS v0.2 Architecture & Verification Exploration Brief PDF."""

from pathlib import Path
import weasyprint

HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>BRAAVOS v0.2 — Architecture, Pain-Test &amp; Verification Brief</title>
<style>
  @page {
    size: letter;
    margin: 0.50in 0.56in 0.56in 0.56in;
    @top-left {
      content: "BRAAVOS · Tiny Tapeout ttihp27a · Jane Street Protocol Emulator Competition";
      font-family: 'DejaVu Sans', Arial, sans-serif;
      font-size: 7.3pt;
      color: #64748B;
      border-bottom: 0.5pt solid #E2E8F0;
      padding-bottom: 3pt;
    }
    @top-right {
      content: "Advisory Technical Brief · Dec 25, 2026";
      font-family: 'DejaVu Sans', Arial, sans-serif;
      font-size: 7.3pt;
      color: #64748B;
      border-bottom: 0.5pt solid #E2E8F0;
      padding-bottom: 3pt;
    }
    @bottom-left {
      content: "Internal Team Working Document — Branch: explore/v0.2-lab";
      font-family: 'DejaVu Sans', Arial, sans-serif;
      font-size: 7.3pt;
      color: #94A3B8;
    }
    @bottom-right {
      content: "Page " counter(page) " of " counter(pages);
      font-family: 'DejaVu Sans', Arial, sans-serif;
      font-size: 7.3pt;
      font-weight: bold;
      color: #475569;
    }
  }
  @page :first {
    margin-top: 0.42in;
    @top-left { content: none; }
    @top-right { content: none; }
  }

  * { box-sizing: border-box; }
  body {
    font-family: 'DejaVu Sans', Arial, Helvetica, sans-serif;
    font-size: 8.6pt;
    line-height: 1.38;
    color: #1E293B;
    margin: 0;
  }

  /* Cover Header Banner */
  .hero {
    background: linear-gradient(135deg, #0F172A 0%, #1E3A8A 100%);
    color: #FFFFFF;
    padding: 16pt 20pt 14pt 20pt;
    border-radius: 9pt;
    margin-bottom: 10pt;
  }
  .hero-kicker {
    font-size: 7.5pt;
    letter-spacing: 1.2pt;
    text-transform: uppercase;
    color: #93C5FD;
    font-weight: bold;
    margin-bottom: 4pt;
  }
  .hero h1 {
    font-size: 19.5pt;
    line-height: 1.15;
    margin: 0 0 5pt 0;
    color: #FFFFFF;
    font-weight: bold;
  }
  .hero-sub {
    font-size: 9pt;
    color: #DBEAFE;
    margin: 0 0 9pt 0;
    line-height: 1.35;
  }
  .hero-meta {
    display: table;
    width: 100%;
    border-top: 0.7pt solid rgba(255,255,255,0.22);
    padding-top: 6pt;
    font-size: 7.5pt;
    color: #CBD5E1;
  }
  .hero-meta-cell { display: table-cell; width: 25%; padding-right: 6pt; }
  .hero-meta-cell strong { color: #FFFFFF; display: block; font-size: 8pt; margin-bottom: 1pt; }

  /* KPI Strip */
  .kpi-row {
    display: table;
    width: 100%;
    border-spacing: 6pt 0;
    margin: 0 -6pt 10pt -6pt;
  }
  .kpi-card {
    display: table-cell;
    width: 25%;
    background: #F8FAFC;
    border: 1pt solid #E2E8F0;
    border-top: 3pt solid #2563EB;
    border-radius: 6pt;
    padding: 7pt 8pt;
    vertical-align: top;
  }
  .kpi-card.red { border-top-color: #DC2626; background: #FEF2F2; border-color: #FECACA; }
  .kpi-card.green { border-top-color: #059669; background: #ECFDF5; border-color: #A7F3D0; }
  .kpi-card.amber { border-top-color: #D97706; background: #FFFBEB; border-color: #FDE68A; }
  .kpi-num { font-size: 14pt; font-weight: bold; color: #0F172A; line-height: 1.1; }
  .kpi-card.red .kpi-num { color: #991B1B; }
  .kpi-card.green .kpi-num { color: #065F46; }
  .kpi-card.amber .kpi-num { color: #92400E; }
  .kpi-label { font-size: 7.2pt; color: #475569; margin-top: 2.5pt; line-height: 1.23; }

  /* Headings */
  h2 {
    font-size: 12pt;
    color: #0F172A;
    border-bottom: 1.5pt solid #2563EB;
    padding-bottom: 2pt;
    margin: 2pt 0 6pt 0;
    page-break-after: avoid;
  }
  h2 .sec-num { color: #2563EB; margin-right: 4pt; }
  h3 {
    font-size: 9.2pt;
    color: #1E3A8A;
    margin: 7pt 0 3.5pt 0;
    page-break-after: avoid;
  }
  p { margin: 0 0 5pt 0; }
  ul, ol { margin: 0 0 5pt 0; padding-left: 14pt; }
  li { margin-bottom: 2.5pt; }

  /* Callouts */
  .callout {
    background: #F8FAFC;
    border: 0.6pt solid #E2E8F0;
    border-left: 3.5pt solid #2563EB;
    padding: 6.5pt 9pt;
    border-radius: 0 6pt 6pt 0;
    margin: 6pt 0 7pt 0;
    break-inside: avoid;
  }
  .callout.danger { background: #FEF2F2; border-color: #FECACA; border-left: 3.5pt solid #DC2626; }
  .callout.success { background: #ECFDF5; border-color: #A7F3D0; border-left: 3.5pt solid #059669; }
  .callout-title { font-weight: bold; font-size: 8.5pt; color: #0F172A; margin-bottom: 2pt; }

  /* Tables */
  table {
    width: 100%;
    border-collapse: collapse;
    margin: 4pt 0 7pt 0;
    font-size: 7.5pt;
    line-height: 1.3;
    break-inside: auto;
  }
  thead { display: table-header-group; }
  tr { break-inside: avoid; }
  th {
    background: #0F172A;
    color: #FFFFFF;
    text-align: left;
    padding: 4pt 5pt;
    font-weight: bold;
    border: 0.5pt solid #0F172A;
  }
  td {
    padding: 3.6pt 5pt;
    border: 0.5pt solid #CBD5E1;
    vertical-align: top;
  }
  tr:nth-child(even) td { background: #F8FAFC; }

  table.compact { font-size: 7.0pt; line-height: 1.24; }
  table.compact th { padding: 3.5pt 4.2pt; }
  table.compact td { padding: 2.8pt 4.2pt; }

  /* Badges */
  .badge {
    display: inline-block;
    padding: 1pt 3.8pt;
    border-radius: 3pt;
    font-size: 6.5pt;
    font-weight: bold;
    text-transform: uppercase;
    letter-spacing: 0.2pt;
    white-space: nowrap;
  }
  .b-pass { background: #D1FAE5; color: #065F46; }
  .b-fail { background: #FEE2E2; color: #991B1B; }
  .b-warn { background: #FEF3C7; color: #92400E; }
  .b-win  { background: #DBEAFE; color: #1E40AF; }
  .b-kill { background: #E2E8F0; color: #475569; }

  /* Two-column layout */
  .cols { display: table; width: 100%; border-spacing: 7pt 0; margin: 0 -7pt 5pt -7pt; }
  .col-2 { display: table-cell; width: 50%; vertical-align: top; }

  .card {
    background: #FFFFFF;
    border: 0.75pt solid #CBD5E1;
    border-radius: 6pt;
    padding: 6pt 8pt;
    margin-bottom: 5.5pt;
    break-inside: avoid;
    font-size: 7.9pt;
    line-height: 1.32;
  }
  .card h4 { margin: 0 0 2.5pt 0; font-size: 8.4pt; color: #0F172A; }

  code {
    font-family: 'DejaVu Sans Mono', monospace;
    font-size: 7.1pt;
    background: #F1F5F9;
    padding: 0.5pt 2.2pt;
    border-radius: 2pt;
    color: #0F172A;
  }

  .svg-wrap {
    border: 0.75pt solid #CBD5E1;
    border-radius: 7pt;
    background: #FFFFFF;
    padding: 5.5pt 6.5pt;
    margin: 4.5pt 0 6pt 0;
    text-align: center;
    break-inside: avoid;
  }
  .svg-caption {
    font-size: 7.1pt;
    color: #475569;
    margin-top: 3pt;
    font-style: italic;
  }

  .gloss-grid { display: table; width: 100%; border-collapse: collapse; font-size: 7.2pt; line-height: 1.25; }
  .gloss-row { display: table-row; }
  .gloss-cell { display: table-cell; width: 50%; padding: 3.5pt 6pt; border: 0.5pt solid #CBD5E1; background: #F8FAFC; vertical-align: top; }
  .gloss-cell strong { color: #0F172A; }

  .page-break { page-break-before: always; }
</style>
</head>
<body>

<!-- ==================== PAGE 1: COVER & EXECUTIVE SUMMARY ==================== -->
<div class="hero">
  <div class="hero-kicker">Jane Street Protocol Emulator ASIC Competition · Tiny Tapeout ttihp27a</div>
  <h1>BRAAVOS v0.2 Architecture &amp; Verification Brief</h1>
  <div class="hero-sub">
    Empirical Pain-Test Audit of v0.1, 6-Architecture Novelty Bake-Off, Recommended Breakthrough v0.2 Hybrid Design, and Aggressive Parallel Roadmap to Tapeout
  </div>
  <div class="hero-meta">
    <div class="hero-meta-cell"><strong>Target Silicon</strong>IHP SG13CMOS5L (8×4 tiles, ~1&nbsp;mm²)</div>
    <div class="hero-meta-cell"><strong>Clock &amp; I/O</strong>60&nbsp;MHz · 24 digital pins · 1.2V</div>
    <div class="hero-meta-cell"><strong>Submission Deadline</strong>Jan 18, 2027 (Freeze: Jan 15)</div>
    <div class="hero-meta-cell"><strong>Competition Goal</strong>Top ~4 designs fabricated on silicon</div>
  </div>
</div>

<div class="kpi-row">
  <div class="kpi-card red">
    <div class="kpi-num">3 Fatal Bugs</div>
    <div class="kpi-label">Empirically reproduced in v0.1 Verilog via live <code>iverilog</code>/<code>cocotb</code> simulations (silent CAN/USB corruption, broken diff-Manchester, DPLL starvation).</div>
  </div>
  <div class="kpi-card amber">
    <div class="kpi-num">4 / 5 Overflow</div>
    <div class="kpi-label">Realistic protocols (I2C, CAN, USB, SWD) exceed v0.1's 32-word per-engine store and hit missing dynamic-OE / timeout walls.</div>
  </div>
  <div class="kpi-card">
    <div class="kpi-num">6 Candidates</div>
    <div class="kpi-label">Bold VLIW, Non-CPU FSM, Spatial CGRA, Timestamp, Barrel-TDM &amp; TCAM architectures simulated head-to-head across 8 protocols at 60&nbsp;MHz.</div>
  </div>
  <div class="kpi-card green">
    <div class="kpi-num">8 / 8 @ 45%</div>
    <div class="kpi-label">Breakthrough <strong>Barrel-Threaded VLIW</strong> core runs simultaneous full-duplex 10BASE-T TX+RX + 8× larger code store in less silicon than v0.1.</div>
  </div>
</div>

<h2><span class="sec-num">0.</span> Executive Summary (Plain English)</h2>
<p>
  <strong>Where BRAAVOS starts from:</strong> The team accomplished something genuinely hard early—getting a complete v0.1 dual-plane chip hardened at <strong>60 MHz (~53% die area)</strong> with a working IHP SRAM power grid and 8/8 passing baseline tests. That gives us a strong safety net and ~24 days to push for a winning design.
</p>
<p>
  <strong>Why v0.1 alone won't win Jane Street's competition:</strong> Jane Street is fabricating only ~4 winning designs, judging heavily on <em>true post-fabrication flexibility ("protocols it wasn't designed for"), architectural originality, making full use of the 8×4 die area, and standout verification</em>. Our live simulation pain-test of v0.1 showed that while UART, SPI Mode 0, and toy I2C pass, <strong>every complex protocol (CAN, USB Low-Speed, 10BASE-T Ethernet, ARM SWD, full I2C) currently fails</strong> due to 3 hidden RTL bugs and cramped 32-instruction engines.
</p>

<div class="callout success">
  <div class="callout-title">The Big Recommendation: Keep v0.1 as Safety Net → Build the "BRAAVOS v0.2 Hybrid" in Parallel</div>
  Across 6 bold architectures simulated at 60 MHz against 8 protocols, one clear breakthrough emerged: replacing the 4 duplicated, cramped bit-engines with a <strong>single Barrel-Threaded 32-bit VLIW Core</strong> (backed by a shared <code>512×32</code> SRAM giving <strong>8× larger programs</strong> with zero multi-port bloat), paired with a <strong>tiny 60 MHz Pin-CLC / Wildcard TCAM Reflex Front-End</strong> for 1-cycle wire turnarounds, and using the spare silicon + a dedicated SRAM for a <strong>60 MHz On-Chip RLE Logic Analyzer &amp; Deterministic Protocol Glitch Fuzzer</strong>. Together, this uses ~62–70% of the 8×4 die, solves every pain-test failure cleanly, runs simultaneous full-duplex 10BASE-T Ethernet with a thread to spare, and directly answers Jane Street's prompt for a novel debugging/reverse-engineering chip.
</div>

<h3>Quick Glossary for Non-Chip Readers</h3>
<div class="gloss-grid">
  <div class="gloss-row">
    <div class="gloss-cell"><strong>RTL / Verilog:</strong> Code describing digital circuits before layout into physical transistors &amp; wires (the <em>GDS</em> blueprint).</div>
    <div class="gloss-cell"><strong>SRAM Macro:</strong> Pre-built compact block of fast on-chip memory (each IHP <code>512×16</code> block holds 1 KB in ~4.5% area).</div>
  </div>
  <div class="gloss-row">
    <div class="gloss-cell"><strong>VLIW:</strong> <em>Very Long Instruction Word</em>—packs TX + RX + dynamic pin direction + loop counter into 1 wide instruction executed in 1 tick.</div>
    <div class="gloss-cell"><strong>Barrel Threading (TDM):</strong> 1 pipelined engine taking turns running 3–4 protocol threads cycle-by-cycle—4× power at ~1/3 silicon cost.</div>
  </div>
  <div class="gloss-row">
    <div class="gloss-cell"><strong>Pin-CLC / TCAM Reflex:</strong> Tiny programmable pin matchers that spot urgent events (<code>USB_SE0</code>, <code>I2C_STOP</code>) and react in 1 cycle (16.7 ns).</div>
    <div class="gloss-cell"><strong>Mutation Testing:</strong> "Testing the tests"—deliberately injecting dozens of fake bugs into RTL to prove our verification suite catches them.</div>
  </div>
</div>

<!-- ==================== PAGE 2: LIVE v0.1 PAIN-TEST AUDIT ==================== -->
<div class="page-break"></div>
<h2><span class="sec-num">1.</span> Live v0.1 Pain-Test Findings (Empirically Verified in Simulation)</h2>
<p>
  Rather than guessing where v0.1 struggles, we built a standalone <code>iverilog</code> + <code>cocotb</code> pain-test suite in <code>experiments/pain_test/</code> (without touching <code>src/</code> or <code>test/</code>). All <strong>8/8 existing baseline tests pass</strong>—but none of them exercise bit-stuffing, NRZI, Manchester, differential pairs, DPLL clock recovery, or &gt;32-word stores. Testing those exact features empirically confirmed <strong>3 fatal RTL bugs and 4 structural flexibility walls</strong>:
</p>

<table>
  <thead>
    <tr>
      <th style="width:17%;">Pain Test</th>
      <th style="width:11%;">Verdict</th>
      <th style="width:38%;">Measured Simulation Evidence (60 MHz RTL)</th>
      <th style="width:34%;">Exact Root Cause in v0.1 Verilog</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td><strong>A. Bit-Stuffing TX &amp; RX</strong><br>(CAN 5-bit &amp; USB 6-ones)</td>
      <td><span class="badge b-fail">Fatal Bug</span></td>
      <td>
        • 2-tick loop (<code>out</code>+<code>jmp</code>, normal bit = 16 clks): TX stuff bits measure <strong>8 clks (50% width)</strong>.<br>
        • 3-tick CAN arb loop (24 clks/bit): stuff bits measure <strong>8 clks (33% width)</strong>.<br>
        • RX on spec-compliant wire: <strong>silent corruption (<code>err=False</code>!)</strong>—CAN wants <code>0x03F2</code>, gets <code>0x03E9</code>; USB wants <code>0x3F7E</code>, gets <code>0x7F7E</code>.
      </td>
      <td>
        <code>braavos_bit_engine.v:368-373</code> &amp; <code>:413-435</code> hold <code>pc_n = pc</code> on a stuff bit to replay only <code>OUT</code>/<code>IN</code>, skipping the accompanying <code>jmp</code> (and arb <code>in</code>) ticks. Every stuff bit shifts bit phase by 1+ ticks.
      </td>
    </tr>
    <tr>
      <td><strong>B. Differential Manchester TX</strong><br>(10BASE-T / Diff)</td>
      <td><span class="badge b-fail">Fatal Bug</span></td>
      <td>
        On <code>[0x3C, 0xAA]</code> (16 bits): Phase 1 passes 16/16, but <strong>Phase 0 fails 6/16 bits (100% of repeated consecutive bits)</strong>—outputting <code>l0 == l1</code> (0 V common-mode / dead differential pair).
      </td>
      <td>
        <code>braavos_bit_engine.v:355-366</code> drives the inverted differential partner pin (<code>cfg_ss[2]</code>) <em>only</em> in the <code>phase==1</code> branch and omits it completely on <code>phase==0</code>.
      </td>
    </tr>
    <tr>
      <td><strong>C. DPLL &amp; <code>resync</code> Clock Recovery</strong></td>
      <td><span class="badge b-fail">Fatal Bug</span></td>
      <td>
        • 1-tick RX <code>resync</code> lands at <strong>+100% bit edge</strong> instead of +50% mid-bit.<br>
        • Fast stream (-6.25%, 15 vs 16 clks): <strong>0/8 samples fired (100% tick starvation)</strong>.<br>
        • Manchester RX with DPLL fails even 1 clock early (<code>err=True</code>, 0 bytes received).
      </td>
      <td>
        <code>braavos_bit_engine.v:537-538</code> reloads <code>div_cnt &lt;= div_i</code> (100% full period) instead of <code>div_i &gt;&gt; 1</code> (50% mid-bit), directly contradicting <code>docs/architecture.md</code>.
      </td>
    </tr>
    <tr>
      <td><strong>D. 10BASE-T Ethernet</strong><br>(10 Mbps @ 60 MHz)</td>
      <td><span class="badge b-fail">Arch Wall</span></td>
      <td>
        • <code>.wrap</code> (<code>div=3</code>): hits 10.0 Mbps / 50% duty, <strong>but stalls forever at EOF</strong> (cannot drive idle/TP_IDL).<br>
        • <code>jmp x--</code>: drops to <strong>6.67 Mbps</strong> (<code>div=3</code>) or illegal <strong>33%/67% duty</strong> (<code>div=2</code>, 16.7 ns skew vs ±5 ns IEEE spec).
      </td>
      <td>
        No zero-overhead hardware loop counter; <code>jmp</code> adds +1 tick after Phase 1 only, making symmetric 50%-duty countable Manchester impossible at 10 Mbps.
      </td>
    </tr>
    <tr>
      <td><strong>E. ISA &amp; 32-Word Store Audit</strong></td>
      <td><span class="badge b-warn">4/5 Overflow</span></td>
      <td>
        Realistic protocol footprints vs. 32-word cap:<br>
        • Full I2C Controller: <strong>59 / 32 words (+27)</strong><br>
        • CAN 2.0A TX: <strong>43 / 32 words (+11)</strong><br>
        • ARM SWD Host: <strong>40 / 32 words (+8)</strong><br>
        • USB 1.1 LS Device: <strong>34 / 32 words (+2)</strong><br>
        • 1-Wire Controller: <strong>29 / 32 words (Fits)</strong>
      </td>
      <td>
        1) Cramped 32-word per-engine store.<br>
        2) <strong>No dynamic pin <code>oe</code> instruction</strong> (blocks push-pull turnaround on USB &amp; SWD).<br>
        3) <strong>No <code>WAIT</code> timeout or multi-pin abort</strong> (deadlocks on I2C STOP / USB SE0).<br>
        4) Byte-engine runs 4–7 clks/instr (~10–15 MIPS), not 24 MIPS.
      </td>
    </tr>
  </tbody>
</table>

<div class="callout danger">
  <div class="callout-title">Immediate Action for Track 1 (Team Safety Net)</div>
  Even before v0.2 lands, the 3 RTL bugs above (Tests A, B, C) are small, localized fixes on <code>v0.1-baseline</code>. Fixing them keeps v0.1 rock-solid as a guaranteed fallback submission while our aggressive exploration track builds v0.2. Full reproducible test scripts &amp; measured JSON data live in <code>experiments/pain_test/test_pain.py</code>, <code>audit_isa.py</code>, and <code>RESULTS.md</code>.
</div>

<div class="callout">
  <div class="callout-title">Core Architectural Lesson from the Pain Test</div>
  Notice how <strong>one single root cause</strong>—narrow 16-bit PIO-style instructions forcing <code>jmp</code> loops inside the inner bit period—triggered Bug #1 (half-width stuff bits), blocked 10BASE-T Ethernet, and starved protocol programs of code space. Solving that structurally (wide VLIW + zero-overhead loops + shared SRAM code store) eliminates all three classes of failure at once.
</div>

<!-- ==================== PAGE 3: 6-ARCHITECTURE BAKE-OFF ==================== -->
<div class="page-break"></div>
<h2><span class="sec-num">2.</span> The 6-Architecture Novelty Bake-Off (Stage 0 Lab Results)</h2>
<p>
  To avoid wasting weeks writing Verilog for ideas that don't pan out, we built <strong>6 runnable, cycle-accurate 60 MHz Python simulators</strong> across two parallel tracks (<code>experiments/arch_lab/batch1/</code> &amp; <code>batch2/</code>) and benchmarked every candidate against <strong>8 closed-loop protocols with independent pin-level waveform decoders</strong>: <em>UART, SPI Full-Duplex, Full I2C (clock stretch + STOP), CAN 2.0A (arbitration + 5-bit stuffing + CRC-15), USB 1.1 LS (NRZI + 6-ones + SE0 + turnaround ACK), 10BASE-T Ethernet (10 Mbps Manchester @ 60 MHz), ARM SWD (push-pull turnaround), and 1-Wire (pulse-width timing)</em>.
</p>

<table class="compact">
  <thead>
    <tr>
      <th style="width:19%;">Candidate Architecture</th>
      <th style="width:9%;">Protos Passed</th>
      <th style="width:11%;">Peak Wire Mbps</th>
      <th style="width:10%;">Concurrent</th>
      <th style="width:13%;">Est. 8×4 Area &amp; SRAMs</th>
      <th style="width:11%;">Verdict</th>
      <th style="width:27%;">Key Measured Strengths &amp; Honest Failure Modes</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td><strong>C1: VLIW-DSP Bit-Engine + Pin-CLC</strong><br><em>(32b VLIW, ZOL, 4× LUT4 pin traps)</em></td>
      <td><strong>8 / 8</strong></td>
      <td><strong>60</strong> NRZ<br><strong>30</strong> Man<br><strong>15</strong> SPI FD</td>
      <td>2–3</td>
      <td>~54% (2 eng)<br>~67% (3 eng)<br>1 SRAM</td>
      <td><span class="badge b-pass">Strong</span></td>
      <td>Shortest code (avg <strong>14.4w</strong>/proto, 132 LOC total). Pin-CLC (~1.4% die) catches <code>I2C_STOP</code> &amp; <code>USB_SE0</code> in <strong>1 cycle</strong>. <em>Limit:</em> 64×32 latch stores cost ~2.5K cells/engine, capping count at 2–3.</td>
    </tr>
    <tr>
      <td><strong>C2: SRAM-Backed Non-CPU FSM</strong><br><em>(Zero hardcoded coders; Mealy table)</em></td>
      <td><strong>8 / 8</strong> factored<br><em>(1/8 raw!)</em></td>
      <td><strong>60/30</strong> (lat=1)<br><strong>30/15</strong> (lat=2)</td>
      <td>1–2 muxed</td>
      <td>~39–43%<br>3 SRAMs (13.5%)</td>
      <td><span class="badge b-warn">Niche</span></td>
      <td><strong>Raw Pure-FSM FAILS 7/8</strong> (explodes 512 SRAM by 2×–356×). Factored FSM passes 8/8 with <em>zero</em> hardcoded NRZI/Man/stuffing (16–76/512 entries), but painful to hand-code (needs compiler) &amp; blocks 10BASE-T RX at lat=2.</td>
    </tr>
    <tr>
      <td><strong>C3: XMOS Timestamp + 2nd-SRAM LA &amp; Fuzzer</strong><br><em>(Timed pin events + RLE capture)</em></td>
      <td><strong>8 / 8</strong></td>
      <td><strong>30</strong> NRZ<br><strong>15</strong> Man<br><strong>10</strong> SPI FD</td>
      <td>2–3</td>
      <td>~59–71%<br>2 SRAMs (9.0%)</td>
      <td><span class="badge b-win">Killer Add-on</span></td>
      <td>RLE Logic Analyzer hit <strong>100% bit-exact 60 MHz capture</strong> with <strong>4.7×–245× compression</strong>; Glitch Fuzzer passed CAN CRC, CAN stuff &amp; I2C stretch fault tests. <em>Bug caught:</em> 16-bit timer wraps at 546 µs on 1-Wire → widen to <strong>20–24 bits</strong>!</td>
    </tr>
    <tr>
      <td><strong>C4: Barrel-Threaded VLIW Core (TDM Wheel)</strong><br><em>(1 pipelined 32b VLIW, 4 threads, shared 512×32 SRAM)</em></td>
      <td><strong>8 / 8</strong></td>
      <td><strong>30</strong> Man<br><strong>60</strong> Turbo</td>
      <td><strong>Up to 4</strong> (flex TDM)</td>
      <td><strong>~43–48%</strong><br>2 SRAMs (9.0%)</td>
      <td><span class="badge b-win">WINNER Core</span></td>
      <td><strong>Home run:</strong> smaller than v0.1 (45% vs 53%), <strong>8× larger store</strong> (128×32b/thread), zero multi-port bloat. <strong>3-slot wheel <code>[0,1,2]</code> = exact 10BASE-T 3-clk half-bit</strong> → runs simultaneous full-duplex 10BASE-T TX+RX with 0 flushes and Thread 2 still free!</td>
    </tr>
    <tr>
      <td><strong>C5: Micro-CGRA 4×4 Spatial Fabric</strong><br><em>(16-tile mini-eFPGA, non-CPU)</em></td>
      <td><strong>3 / 8</strong> solo<br><em>(5/8 PHY)</em></td>
      <td><strong>30</strong> Man</td>
      <td>1</td>
      <td>~31–36%<br>0 SRAMs</td>
      <td><span class="badge b-kill">Kill Solo</span></td>
      <td>Effortless on 10BASE-T FD (10/16 tiles) &amp; SPI/UART, but stateful protocols blow past 16 tiles: <strong>SWD=19, I2C=20, CAN/USB=22–23, 1-Wire=26</strong>. High P&amp;R compiler &amp; combinational-timing risk.</td>
    </tr>
    <tr>
      <td><strong>C6: Unified Match-Action TCAM</strong><br><em>(P4 switch-style wildcard rules)</em></td>
      <td><strong>7 / 8</strong> @16r<br><strong>8 / 8</strong> @24r</td>
      <td><strong>30</strong> Man</td>
      <td>1 / bank</td>
      <td>~40–45% (16r)<br>~65% (32r)</td>
      <td><span class="badge b-pass">Front-End</span></td>
      <td>Elegant wildcard rules (1 rule = I2C stretch, 1 rule = CAN stuffing), but hits a 16-rule cliff (USB needs 17) &amp; lacks multi-protocol concurrency. Ideal shrunk to a <strong>4–8-rule shared pin reflex unit</strong>!</td>
    </tr>
  </tbody>
</table>

<div class="cols">
  <div class="col-2">
    <div class="card">
      <h4>Why Testing (and Honestly Killing) C2-Raw &amp; C5 Pays Off</h4>
      <p>
        Trying aggressive non-CPU ideas in Python for ~2 hours saved us weeks of dead-end Verilog—and gives our Jane Street write-up <strong>real, quantitative architectural trade-off data</strong>. Showing <em>why</em> a raw SRAM FSM blows up 356× on 1-Wire and <em>why</em> a 16-tile spatial CGRA overflows on I2C/USB/SWD (while shining on streaming PHYs) proves deep engineering rigor rather than blindly copying RP2040 PIO.
      </p>
    </div>
  </div>
  <div class="col-2">
    <div class="card">
      <h4>Why C4 (Barrel-Threaded VLIW) Was the Breakthrough</h4>
      <p>
        Standard designs duplicate 4 tiny engines, paying 4× logic and starving each engine to 32 words. By time-interleaving <strong>1 rich 32-bit VLIW pipeline</strong> over a single <code>512×32</code> SRAM, every thread gets <strong>128 wide instructions</strong>, dynamic OE, zero-overhead loops, and 0 pipeline hazards—while <strong>freeing ~45% of the chip</strong> for killer debugging &amp; reflex hardware!
      </p>
    </div>
  </div>
</div>

<!-- ==================== PAGE 4: RECOMMENDED v0.2 ARCHITECTURE ==================== -->
<div class="page-break"></div>
<h2><span class="sec-num">3.</span> Recommended Signature Design: BRAAVOS v0.2 Hybrid</h2>
<p>
  Our bake-off revealed a clean, composable <strong>"best-of-all-worlds" hybrid</strong> that fits comfortably inside the 8×4 tile budget (~62–70% utilization, 3–4 SRAM macros) while checking every Jane Street judging box: <em>extreme flexibility, true novelty, full area utilization, and hardware debugging utility</em>.
</p>

<div class="svg-wrap">
  <svg viewBox="0 0 740 272" width="100%" xmlns="http://www.w3.org/2000/svg" font-family="DejaVu Sans, Arial, sans-serif">
    <defs>
      <marker id="arr" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">
        <path d="M 0 1 L 10 5 L 0 9 z" fill="#475569"/>
      </marker>
      <marker id="arrB" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">
        <path d="M 0 1 L 10 5 L 0 9 z" fill="#2563EB"/>
      </marker>
    </defs>

    <rect x="4" y="4" width="732" height="264" rx="10" fill="#F8FAFC" stroke="#CBD5E1" stroke-width="1.2"/>
    <text x="18" y="22" font-size="10.2" font-weight="bold" fill="#0F172A">BRAAVOS v0.2 HYBRID ARCHITECTURE (IHP SG13CMOS5L · 8×4 Tiles · 60 MHz · Est. ~65% Area)</text>

    <!-- Host SPI -->
    <rect x="18" y="34" width="114" height="56" rx="6" fill="#EFF6FF" stroke="#2563EB" stroke-width="1.3"/>
    <text x="75" y="52" text-anchor="middle" font-size="9.2" font-weight="bold" fill="#1E3A8A">Host SPI Port</text>
    <text x="75" y="65" text-anchor="middle" font-size="7.8" fill="#334155">RP2350 Loader</text>
    <text x="75" y="78" text-anchor="middle" font-size="7.3" fill="#475569">Loads SRAMs &amp; CSRs</text>

    <!-- Mid-Plane -->
    <rect x="156" y="34" width="268" height="56" rx="6" fill="#FFFFFF" stroke="#64748B" stroke-width="1.2"/>
    <text x="290" y="51" text-anchor="middle" font-size="8.6" font-weight="bold" fill="#0F172A">Mid-Plane: FIFOs · 2× CRC/LFSR · 24-bit Timer</text>
    <text x="290" y="64" text-anchor="middle" font-size="7.8" fill="#334155">4× TX/RX FIFOs · Hardware Timestamp Compare</text>
    <text x="290" y="77" text-anchor="middle" font-size="7.3" fill="#059669" font-weight="bold">Fixes 16-bit 1-Wire wrap (24b = 279 ms @ 60 MHz)</text>

    <!-- Byte Engine -->
    <rect x="448" y="34" width="272" height="56" rx="6" fill="#F0FDF4" stroke="#059669" stroke-width="1.3"/>
    <text x="584" y="51" text-anchor="middle" font-size="8.8" font-weight="bold" fill="#065F46">Byte-Engine (16-bit Frame CPU) + SRAM #3</text>
    <text x="584" y="64" text-anchor="middle" font-size="7.7" fill="#334155">512×16 IHP SRAM (4.5%) · Headers, Addressing, Mailbox</text>
    <text x="584" y="77" text-anchor="middle" font-size="7.3" fill="#475569">High-level protocol logic while Barrel Core owns wires</text>

    <!-- Barrel-Threaded VLIW Core -->
    <rect x="18" y="112" width="445" height="82" rx="7" fill="#DBEAFE" stroke="#1D4ED8" stroke-width="1.6"/>
    <text x="240" y="129" text-anchor="middle" font-size="9.8" font-weight="bold" fill="#1E3A8A">BARREL-THREADED 32-BIT VLIW PROTOCOL CORE (From C4 + C1)</text>
    <rect x="28" y="137" width="142" height="47" rx="5" fill="#FFFFFF" stroke="#3B82F6" stroke-width="1"/>
    <text x="99" y="151" text-anchor="middle" font-size="8.1" font-weight="bold" fill="#0F172A">Shared 512×32 SRAM</text>
    <text x="99" y="163" text-anchor="middle" font-size="7.3" fill="#334155">SRAM #1 + #2 (9.0% die)</text>
    <text x="99" y="175" text-anchor="middle" font-size="7.3" fill="#1D4ED8" font-weight="bold">128×32b / thread (8× v0.1)</text>

    <rect x="180" y="137" width="138" height="47" rx="5" fill="#FFFFFF" stroke="#3B82F6" stroke-width="1"/>
    <text x="249" y="151" text-anchor="middle" font-size="8.1" font-weight="bold" fill="#0F172A">Programmable TDM Wheel</text>
    <text x="249" y="163" text-anchor="middle" font-size="7.3" fill="#334155">[0,1,2,3] · [0,1,2] · [0,0,0,0]</text>
    <text x="249" y="175" text-anchor="middle" font-size="7.3" fill="#059669" font-weight="bold">0 hazards · 60 MHz Turbo</text>

    <rect x="328" y="137" width="125" height="47" rx="5" fill="#FFFFFF" stroke="#3B82F6" stroke-width="1"/>
    <text x="390" y="151" text-anchor="middle" font-size="8.1" font-weight="bold" fill="#0F172A">32-bit VLIW Pipeline</text>
    <text x="390" y="163" text-anchor="middle" font-size="7.3" fill="#334155">TX+RX+DynOE+SideSet</text>
    <text x="390" y="175" text-anchor="middle" font-size="7.3" fill="#334155">Zero-Overhead Loop (ZOL)</text>

    <!-- Logic Analyzer + Fuzzer -->
    <rect x="482" y="112" width="238" height="82" rx="7" fill="#FEF3C7" stroke="#D97706" stroke-width="1.5"/>
    <text x="601" y="129" text-anchor="middle" font-size="9.2" font-weight="bold" fill="#92400E">SIGNATURE ADD-ON (From C3)</text>
    <text x="601" y="145" text-anchor="middle" font-size="8.4" font-weight="bold" fill="#0F172A">60 MHz RLE Logic Analyzer</text>
    <text x="601" y="157" text-anchor="middle" font-size="8.4" font-weight="bold" fill="#0F172A">&amp; Deterministic Glitch Fuzzer</text>
    <text x="601" y="171" text-anchor="middle" font-size="7.4" fill="#475569">Dedicated SRAM #4 (512×16, 4.5%)</text>
    <text x="601" y="183" text-anchor="middle" font-size="7.2" fill="#92400E">4.7×–245× capture · 1-clk fault inject</text>

    <!-- Pin Front-End -->
    <rect x="18" y="212" width="702" height="44" rx="6" fill="#0F172A"/>
    <text x="369" y="230" text-anchor="middle" font-size="8.9" font-weight="bold" fill="#FFFFFF">60 MHz Pin Front-End: Crossbar + 4× Pin-CLC (LUT4) + 6-Rule Wildcard TCAM Reflex (From C1 + C6)</text>
    <text x="369" y="245" text-anchor="middle" font-size="7.6" fill="#93C5FD">1-cycle (16.7 ns) hardwire reactions: I2C ACK/STOP · USB SE0 Abort · CAN Arb Kill · Edge Timestamps → 19 Protocol Pins</text>

    <!-- Arrows -->
    <line x1="132" y1="62" x2="154" y2="62" stroke="#475569" stroke-width="1.3" marker-end="url(#arr)"/>
    <line x1="424" y1="62" x2="446" y2="62" stroke="#475569" stroke-width="1.3" marker-end="url(#arr)" marker-start="url(#arr)"/>
    <line x1="260" y1="90" x2="260" y2="110" stroke="#2563EB" stroke-width="1.3" marker-end="url(#arrB)" marker-start="url(#arrB)"/>
    <line x1="584" y1="90" x2="584" y2="110" stroke="#475569" stroke-width="1.3" marker-end="url(#arr)" marker-start="url(#arr)"/>
    <line x1="240" y1="194" x2="240" y2="210" stroke="#2563EB" stroke-width="1.4" marker-end="url(#arrB)" marker-start="url(#arrB)"/>
    <line x1="601" y1="194" x2="601" y2="210" stroke="#D97706" stroke-width="1.4" marker-end="url(#arr)" marker-start="url(#arr)"/>
  </svg>
  <div class="svg-caption">Figure 1: Proposed BRAAVOS v0.2 Hybrid combines the 4 highest-scoring primitives from the 6-architecture bake-off into one unified 60 MHz chip.</div>
</div>

<h3>Why the 3-Slot Barrel-TDM Wheel Is a Show-Stopping Insight</h3>
<p>
  On a 4-stage pipeline (<code>IF → ID → EX → WB</code>), running a <strong>3-slot TDM wheel <code>[T0, T1, T2]</code></strong> hits two mathematical jackpots at once: (1) every branch resolves in <code>EX</code> right before that same thread fetches again (<strong>zero stalls or flushes</strong>), and (2) 60 MHz ÷ 3 = <strong>20 MHz per thread</strong>—the <strong>exact 3-clock half-bit rate of 10BASE-T Ethernet</strong>!
</p>

<div class="svg-wrap">
  <svg viewBox="0 0 740 96" width="100%" xmlns="http://www.w3.org/2000/svg" font-family="DejaVu Sans, Arial, sans-serif">
    <text x="10" y="15" font-size="8.6" font-weight="bold" fill="#0F172A">60 MHz Clock Cycle:</text>
    <g font-size="7.8" text-anchor="middle">
      <rect x="128" y="3" width="64" height="17" fill="#F1F5F9" stroke="#CBD5E1"/><text x="160" y="14" fill="#475569">Clk 0</text>
      <rect x="192" y="3" width="64" height="17" fill="#F1F5F9" stroke="#CBD5E1"/><text x="224" y="14" fill="#475569">Clk 1</text>
      <rect x="256" y="3" width="64" height="17" fill="#F1F5F9" stroke="#CBD5E1"/><text x="288" y="14" fill="#475569">Clk 2</text>
      <rect x="320" y="3" width="64" height="17" fill="#F1F5F9" stroke="#CBD5E1"/><text x="352" y="14" fill="#475569">Clk 3</text>
      <rect x="384" y="3" width="64" height="17" fill="#F1F5F9" stroke="#CBD5E1"/><text x="416" y="14" fill="#475569">Clk 4</text>
      <rect x="448" y="3" width="64" height="17" fill="#F1F5F9" stroke="#CBD5E1"/><text x="480" y="14" fill="#475569">Clk 5</text>
      <rect x="512" y="3" width="64" height="17" fill="#F1F5F9" stroke="#CBD5E1"/><text x="544" y="14" fill="#475569">Clk 6</text>
      <rect x="576" y="3" width="64" height="17" fill="#F1F5F9" stroke="#CBD5E1"/><text x="608" y="14" fill="#475569">Clk 7</text>
      <rect x="640" y="3" width="64" height="17" fill="#F1F5F9" stroke="#CBD5E1"/><text x="672" y="14" fill="#475569">Clk 8</text>
    </g>

    <text x="10" y="39" font-size="8.4" font-weight="bold" fill="#1E3A8A">Active Thread Slot:</text>
    <g font-size="7.8" font-weight="bold" text-anchor="middle">
      <rect x="128" y="25" width="64" height="22" fill="#2563EB" stroke="#1E40AF"/><text x="160" y="39" fill="#FFF">T0: Eth TX</text>
      <rect x="192" y="25" width="64" height="22" fill="#059669" stroke="#047857"/><text x="224" y="39" fill="#FFF">T1: Eth RX</text>
      <rect x="256" y="25" width="64" height="22" fill="#D97706" stroke="#B45309"/><text x="288" y="39" fill="#FFF">T2: Free/SPI</text>
      <rect x="320" y="25" width="64" height="22" fill="#2563EB" stroke="#1E40AF"/><text x="352" y="39" fill="#FFF">T0: Eth TX</text>
      <rect x="384" y="25" width="64" height="22" fill="#059669" stroke="#047857"/><text x="416" y="39" fill="#FFF">T1: Eth RX</text>
      <rect x="448" y="25" width="64" height="22" fill="#D97706" stroke="#B45309"/><text x="480" y="39" fill="#FFF">T2: Free/SPI</text>
      <rect x="512" y="25" width="64" height="22" fill="#2563EB" stroke="#1E40AF"/><text x="544" y="39" fill="#FFF">T0: Eth TX</text>
      <rect x="576" y="25" width="64" height="22" fill="#059669" stroke="#047857"/><text x="608" y="39" fill="#FFF">T1: Eth RX</text>
      <rect x="640" y="25" width="64" height="22" fill="#D97706" stroke="#B45309"/><text x="672" y="39" fill="#FFF">T2: Free/SPI</text>
    </g>

    <text x="10" y="66" font-size="8.2" font-weight="bold" fill="#334155">T0 Wire (10BASE-T):</text>
    <rect x="128" y="53" width="192" height="17" rx="3" fill="#DBEAFE" stroke="#2563EB"/>
    <text x="224" y="64" text-anchor="middle" font-size="7.5" fill="#1E3A8A" font-weight="bold">Bit 0 · Half 1 (3 clks = 50 ns)</text>
    <rect x="320" y="53" width="192" height="17" rx="3" fill="#93C5FD" stroke="#2563EB"/>
    <text x="416" y="64" text-anchor="middle" font-size="7.5" fill="#1E3A8A" font-weight="bold">Bit 0 · Half 2 (3 clks = 50 ns)</text>
    <rect x="512" y="53" width="192" height="17" rx="3" fill="#DBEAFE" stroke="#2563EB"/>
    <text x="608" y="64" text-anchor="middle" font-size="7.5" fill="#1E3A8A" font-weight="bold">Bit 1 · Half 1 (3 clks = 50 ns)</text>

    <text x="128" y="88" font-size="7.8" fill="#065F46" font-weight="bold">Verified: Simultaneous 10 Mbps Ethernet TX (0xdeadbeef) + RX (0xcafe) + a 3rd concurrent protocol on ONE core with 0 stalls!</text>
  </svg>
  <div class="svg-caption">Figure 2: Simulated in <code>experiments/arch_lab/batch2/cand4_barrel_vliw.py</code> with zero timing violations.</div>
</div>

<h3>Silicon Area &amp; SRAM Budget Estimate (8×4 Tiles ≈ 1.0 mm², ~32K Cells)</h3>
<table class="compact">
  <thead>
    <tr><th>Block</th><th>Origin</th><th>Est. Cells</th><th>SRAM Macros (512×16)</th><th>Est. Die %</th></tr>
  </thead>
  <tbody>
    <tr><td>Barrel-Threaded 32-bit VLIW Core + 4 Thread Contexts + Crossbar</td><td>C4 + C1</td><td>~11.0K</td><td>2× (shared 512×32 code)</td><td>~43–48%</td></tr>
    <tr><td>60 MHz Pin Front-End (4× Pin-CLC LUT4 + 6-rule Wildcard TCAM Reflex)</td><td>C1 + C6</td><td>~2.0K</td><td>0</td><td>~6%</td></tr>
    <tr><td>Byte-Engine 16-bit Frame CPU + Mailbox + 2× CRC + 24-bit Timer</td><td>v0.1 + C3</td><td>~4.0K</td><td>1× (512×16 code/data)</td><td>~10%</td></tr>
    <tr><td>60 MHz RLE Logic Analyzer + Deterministic Glitch Fuzzer</td><td>C3</td><td>~1.4K</td><td>1× (512×16 trace/fault)</td><td>~6%</td></tr>
    <tr><td><strong>Total BRAAVOS v0.2 Hybrid (Full)</strong></td><td><strong>Hybrid</strong></td><td><strong>~18.4K</strong></td><td><strong>4× (18% macro area)</strong></td><td><strong>~65–70%</strong></td></tr>
  </tbody>
</table>
<p style="font-size:7.6pt; color:#475569; margin-bottom:0;">
  <em>Fallback option:</em> If 4 SRAM macros complicate routing in our Track 4 physical spike, Byte-Engine and Logic Analyzer can cleanly time-share SRAM #3 (<strong>3 SRAMs / ~60% area</strong>) with zero loss of VLIW capability.
</p>

<!-- ==================== PAGE 5: STANDOUT VERIFICATION STRATEGY ==================== -->
<div class="page-break"></div>
<h2><span class="sec-num">4.</span> Verification as a Competition-Winning Differentiator</h2>
<p>
  Jane Street explicitly highlighted verification in the competition announcement: <em>"As AI-assisted chip design becomes more common, we believe verification will be an extremely important aspect of the ASIC design flow going forwards... A design with fewer protocols but a strong architecture and verification approach can definitely be competitive."</em> Because our project uses AI assistance transparently, our verification must prove—independently and mathematically—that our chip and tests aren't simply validating each other's blind spots.
</p>

<div class="cols">
  <div class="col-2">
    <div class="card">
      <h4>1. Single Source of Truth (Zero Spec Drift)</h4>
      <p>Define the ISA, CSR addresses, and bit fields in <strong>one machine-readable Python/JSON spec</strong> that auto-generates Verilog header constants, assembler tables, golden-model decoders, and ISA documentation so code and docs can never drift apart.</p>
    </div>
    <div class="card">
      <h4>2. Formal Proofs That Actually Matter (SymbiYosys)</h4>
      <p>Move beyond trivial FIFO checks to mathematically prove:</p>
      <ul>
        <li><strong>Formal ISA step equivalence:</strong> every instruction from any starting state matches the formal reference spec.</li>
        <li><strong>Coder bijection:</strong> any arbitrary bit stream encoded/stuffed by TX and decoded by RX recovers exact original bits.</li>
        <li><strong>Electrical safety:</strong> open-drain pins can <em>never</em> actively drive high (<code>!(oe &amp; out)</code>) across any reachable state.</li>
      </ul>
    </div>
    <div class="card">
      <h4>3. Independent Third-Party Co-Simulation</h4>
      <p>Never rely solely on self-loopback! Simulate BRAAVOS talking directly to <strong>independent open-source Verilog controllers/targets</strong> AND pipe captured VCD pin waveforms straight into <strong><code>sigrok</code> / <code>PulseView</code></strong> protocol decoders to prove standards compliance.</p>
    </div>
  </div>
  <div class="col-2">
    <div class="card">
      <h4>4. Mutation Testing ("Testing the Tests")</h4>
      <p>Automatically inject <strong>50–100 small synthetic bugs ("mutants")</strong> into the Verilog RTL (e.g., flipping a comparison, dropping a stall bit, inverting a polarity) and run our verification suite against each mutant. Publishing a high <strong>Mutation Score (e.g., &gt;92% killed)</strong> in our write-up is rare in hardware competitions and proves our tests have real teeth.</p>
    </div>
    <div class="card">
      <h4>5. Property-Based Fuzzing with Shrinking</h4>
      <p>Use Python's <code>Hypothesis</code> library to generate random valid protocol programs + hostile wire conditions (clock drift, glitches, arbitration collisions, FIFO backpressure) differentially checked against the Python golden model—automatically shrinking crashes to minimal 5-cycle reproducers.</p>
    </div>
    <div class="card">
      <h4>6. Gate-Level Sign-Off + Optional FPGA Demo</h4>
      <p>Run the full protocol suite on post-layout gate-level netlists (with randomized power-up states, already pioneered in v0.1). If any teammate has a $30–$100 FPGA board, demoing BRAAVOS talking to a <strong>real I2C sensor or SPI flash chip</strong> on video is a huge bonus.</p>
    </div>
  </div>
</div>

<div class="callout success">
  <div class="callout-title">Why Verification Starts Today (100% Architecture-Independent)</div>
  Because external wire checkers (<code>codex/bus-protocol-checker</code>), <code>sigrok</code> waveform validators, third-party Verilog peer testbenches, and RTL mutation-testing runners only inspect the chip's <strong>external pins</strong>, Track 3 can be built <strong>immediately in parallel</strong>—battle-tested on v0.1 first, then dropped straight onto v0.2 the hour its Verilog compiles.
</div>

<h3>Compute &amp; AI Token Discipline (How We Stay Fast Without Burning Budget)</h3>
<table class="compact">
  <thead><tr><th style="width:26%;">Stage</th><th style="width:18%;">Compute Needed</th><th style="width:20%;">Est. Token Budget</th><th>Efficiency Rule</th></tr></thead>
  <tbody>
    <tr><td><strong>Stage 0:</strong> Python Behavioral Sim</td><td>Instant (&lt;2s, laptop)</td><td>~50k–150k / idea</td><td>Always prove ISAs &amp; protocols in Python first (10× cheaper to debug than Verilog).</td></tr>
    <tr><td><strong>Stage 1–2:</strong> RTL + Yosys + Formal</td><td>Sec–15 min (laptop)</td><td>~250k–600k</td><td>Run 30-second <code>yosys</code> cell-count checks before touching physical place-and-route.</td></tr>
    <tr><td><strong>Stage 3:</strong> LibreLane GDS @ 60 MHz</td><td>45 min–3h (16–32 GB)</td><td>~200k–600k</td><td>Never paste raw 50K-line OpenROAD logs into LLM chats; parse top-5 timing paths first.</td></tr>
  </tbody>
</table>

<!-- ==================== PAGE 6: AGGRESSIVE PARALLEL PLAN & NEXT STEPS ==================== -->
<div class="page-break"></div>
<h2><span class="sec-num">5.</span> Aggressive 24-Day Parallel Plan (Dec 25 → Jan 18, 2027)</h2>
<p>
  With 4 decoupled parallel workstreams on isolated git branches—and by keeping patched v0.1 green as our fallback safety net—we can test bold ideas aggressively without risking the Jan 18 factory deadline.
</p>

<div class="svg-wrap">
  <svg viewBox="0 0 740 198" width="100%" xmlns="http://www.w3.org/2000/svg" font-family="DejaVu Sans, Arial, sans-serif">
    <rect x="0" y="0" width="740" height="24" fill="#0F172A"/>
    <text x="12" y="16" font-size="8.4" font-weight="bold" fill="#FFF">Parallel Track</text>
    <g font-size="7.9" font-weight="bold" fill="#CBD5E1" text-anchor="middle">
      <text x="208" y="16">Dec 25–28 (Days 1–4)</text>
      <text x="342" y="16">Dec 29–Jan 3 (Days 5–10)</text>
      <text x="486" y="16">Jan 4–10 (Days 11–17)</text>
      <text x="615" y="16">Jan 11–15</text>
      <text x="702" y="16" fill="#FCA5A5">Jan 18</text>
    </g>
    <line x1="145" y1="24" x2="145" y2="194" stroke="#CBD5E1"/>
    <line x1="272" y1="24" x2="272" y2="194" stroke="#E2E8F0"/>
    <line x1="414" y1="24" x2="414" y2="194" stroke="#E2E8F0"/>
    <line x1="558" y1="24" x2="558" y2="194" stroke="#E2E8F0"/>
    <line x1="670" y1="24" x2="670" y2="194" stroke="#EF4444" stroke-width="1.3" stroke-dasharray="4,2"/>

    <!-- Track 1 -->
    <rect x="0" y="24" width="740" height="40" fill="#F8FAFC"/>
    <text x="10" y="41" font-size="8.2" font-weight="bold" fill="#0F172A">Track 1: Safety Net</text>
    <text x="10" y="53" font-size="7.2" fill="#64748B">(v0.1 fallback branch)</text>
    <rect x="150" y="31" width="118" height="26" rx="4" fill="#DBEAFE" stroke="#2563EB"/>
    <text x="209" y="47" text-anchor="middle" font-size="7.4" fill="#1E3A8A" font-weight="bold">Fix 3 RTL bugs + merge</text>
    <rect x="276" y="31" width="276" height="26" rx="4" fill="#E2E8F0" stroke="#94A3B8"/>
    <text x="414" y="47" text-anchor="middle" font-size="7.4" fill="#475569">Maintenance only (always-green fallback GDS)</text>

    <!-- Track 2 -->
    <rect x="0" y="64" width="740" height="44" fill="#FFFFFF"/>
    <text x="10" y="82" font-size="8.2" font-weight="bold" fill="#1E3A8A">Track 2: v0.2 Hybrid</text>
    <text x="10" y="94" font-size="7.2" fill="#64748B">(Barrel VLIW+CLC+LA)</text>
    <rect x="150" y="72" width="118" height="28" rx="4" fill="#BFDBFE" stroke="#1D4ED8"/>
    <text x="209" y="84" text-anchor="middle" font-size="7.2" fill="#1E3A8A" font-weight="bold">Lock Hybrid ISA +</text>
    <text x="209" y="94" text-anchor="middle" font-size="7.2" fill="#1E3A8A">1-source spec</text>
    <rect x="276" y="72" width="134" height="28" rx="4" fill="#2563EB"/>
    <text x="343" y="84" text-anchor="middle" font-size="7.3" fill="#FFF" font-weight="bold">Build v0.2 RTL +</text>
    <text x="343" y="94" text-anchor="middle" font-size="7.3" fill="#FFF">Yosys Gate + 8 Protos</text>
    <rect x="418" y="72" width="136" height="28" rx="4" fill="#1D4ED8"/>
    <text x="486" y="84" text-anchor="middle" font-size="7.3" fill="#FFF" font-weight="bold">60 MHz Hardening</text>
    <text x="486" y="94" text-anchor="middle" font-size="7.3" fill="#FFF">+ Timing + GL Sim</text>
    <rect x="562" y="72" width="104" height="28" rx="4" fill="#059669"/>
    <text x="614" y="84" text-anchor="middle" font-size="7.3" fill="#FFF" font-weight="bold">RP2350 Loader +</text>
    <text x="614" y="94" text-anchor="middle" font-size="7.3" fill="#FFF">Write-up + Freeze</text>

    <!-- Track 3 -->
    <rect x="0" y="108" width="740" height="44" fill="#F8FAFC"/>
    <text x="10" y="126" font-size="8.2" font-weight="bold" fill="#065F46">Track 3: Verification</text>
    <text x="10" y="138" font-size="7.2" fill="#64748B">(Pin-level &amp; Formal)</text>
    <rect x="150" y="116" width="175" height="28" rx="4" fill="#D1FAE5" stroke="#059669"/>
    <text x="237" y="128" text-anchor="middle" font-size="7.2" fill="#065F46" font-weight="bold">sigrok + 3rd-party IP</text>
    <text x="237" y="138" text-anchor="middle" font-size="7.1" fill="#065F46">co-sim &amp; wire checkers</text>
    <rect x="331" y="116" width="223" height="28" rx="4" fill="#059669"/>
    <text x="442" y="128" text-anchor="middle" font-size="7.2" fill="#FFF" font-weight="bold">SymbiYosys ISA &amp; Bijection</text>
    <text x="442" y="138" text-anchor="middle" font-size="7.1" fill="#ECFDF5">+ Hypothesis Fuzz + Mutation Score</text>
    <rect x="562" y="116" width="104" height="28" rx="4" fill="#A7F3D0" stroke="#059669"/>
    <text x="614" y="128" text-anchor="middle" font-size="7.2" fill="#065F46" font-weight="bold">Verif Report</text>
    <text x="614" y="138" text-anchor="middle" font-size="7.1" fill="#065F46">&amp; Video Demo</text>

    <!-- Track 4 -->
    <rect x="0" y="152" width="740" height="42" fill="#FFFFFF"/>
    <text x="10" y="170" font-size="8.2" font-weight="bold" fill="#92400E">Track 4: Physical Lab</text>
    <text x="10" y="182" font-size="7.2" fill="#64748B">(Multi-SRAM / PDN)</text>
    <rect x="150" y="159" width="118" height="28" rx="4" fill="#FEF3C7" stroke="#D97706"/>
    <text x="209" y="171" text-anchor="middle" font-size="7.2" fill="#92400E" font-weight="bold">Test 3× &amp; 4× SRAM</text>
    <text x="209" y="181" text-anchor="middle" font-size="7.1" fill="#92400E">floorplan + LVS/IR</text>
    <rect x="276" y="159" width="134" height="28" rx="4" fill="#FDE68A" stroke="#D97706"/>
    <text x="343" y="176" text-anchor="middle" font-size="7.2" fill="#92400E" font-weight="bold">Early v0.2 Yosys/PNR check</text>

    <!-- Buffer / Submit -->
    <rect x="674" y="31" width="60" height="156" rx="4" fill="#FEE2E2" stroke="#DC2626"/>
    <text x="704" y="100" text-anchor="middle" font-size="7.8" font-weight="bold" fill="#991B1B">Buffer</text>
    <text x="704" y="113" text-anchor="middle" font-size="7.2" fill="#991B1B">Fixes Only</text>
    <text x="704" y="131" text-anchor="middle" font-size="7.8" font-weight="bold" fill="#991B1B">SUBMIT</text>
    <text x="704" y="143" text-anchor="middle" font-size="7.2" fill="#991B1B">Jan 18</text>
  </svg>
  <div class="svg-caption">Figure 3: Four decoupled parallel tracks. Go/No-Go gate on Jan 10: if v0.2 closes timing cleanly we ship v0.2; otherwise patched v0.1 is already green.</div>
</div>

<h3>Immediate Next Steps (Next 72 Hours: Dec 25–28)</h3>
<ol>
  <li><strong>Team Alignment (Today, 30 min):</strong> Review the live v0.1 pain-test results and 6-architecture bake-off. Confirm green-lighting the <strong>BRAAVOS v0.2 Hybrid</strong> (Barrel-Threaded 32-bit VLIW + Pin-CLC/Wildcard Reflex + 24-bit Timestamps + On-Chip RLE Logic Analyzer &amp; Glitch Fuzzer) on a dedicated branch while patching v0.1's 3 bugs.</li>
  <li><strong>Launch Track 4 Immediately (Multi-SRAM Physical Spike):</strong> Run one local LibreLane test placing <strong>3 and 4 IHP <code>512×16</code> SRAM macros</strong> on the 8×4 floorplan and verify <code>ExtendPowerStripes</code> + LVS + IR drop. This gives Track 2 the confirmed SRAM ceiling within 24 hours.</li>
  <li><strong>Lock the v0.2 Hybrid ISA &amp; Single-Source Spec (Dec 26–27):</strong> Combine the verified <code>cand4_barrel_vliw.py</code> ISA with the 4× Pin-CLC / 6-rule TCAM front-end and RLE Logic Analyzer/Fuzzer into one declarative spec + unified Python golden model + assembler, and re-verify 8/8 protocols before writing Verilog.</li>
  <li><strong>Start Track 3 Verification Factory (Dec 26–28):</strong> Merge <code>codex/bus-protocol-checker</code>, wire up <code>sigrok</code>/<code>PulseView</code> waveform decoding, and run our first RTL mutation-testing pass on v0.1 so the verification pipeline is battle-tested before v0.2 RTL lands on Dec 29.</li>
  <li><strong>Write-Up Starts Early:</strong> Start capturing diagrams, pain-test waveforms, and architecture kill/keep trade-offs as we go—Jane Street weighs the readability and engineering story of the write-up heavily.</li>
</ol>

<div class="callout">
  <div class="callout-title">Reproducible Code &amp; Lab Data Ready in Workspace (Branch: <code>explore/v0.2-lab</code>)</div>
  <ul style="margin-bottom:0;">
    <li><strong>Live v0.1 Pain-Test Suite (<code>iverilog</code> + <code>cocotb</code>):</strong> <code>experiments/pain_test/test_pain.py</code>, <code>audit_isa.py</code>, and measured report in <code>experiments/pain_test/RESULTS.md</code>.</li>
    <li><strong>Batch 1 Prototypes (C1 VLIW+CLC, C2 SRAM-FSM, C3 Timestamp+LA/Fuzzer):</strong> runnable via <code>python3 experiments/arch_lab/batch1/run_batch1.py</code> (see <code>batch1/RESULTS.md</code>).</li>
    <li><strong>Batch 2 Prototypes (C4 Barrel-VLIW, C5 Micro-CGRA, C6 TCAM Match-Action):</strong> runnable via <code>python3 experiments/arch_lab/batch2/run_batch2.py</code> (see <code>batch2/RESULTS.md</code>).</li>
  </ul>
</div>

</body>
</html>
"""

out_pdf = Path("/home/antigravity/ttihp-js-asic/docs/BRAAVOS_v0.2_Exploration_Brief.pdf")
out_pdf.parent.mkdir(parents=True, exist_ok=True)
weasyprint.HTML(string=HTML).write_pdf(str(out_pdf))
print(f"Wrote {out_pdf} ({out_pdf.stat().st_size:,} bytes)")
