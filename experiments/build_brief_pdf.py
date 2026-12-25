#!/usr/bin/env python3
"""Generate the calm, factual BRAAVOS v0.2 engineering brief PDF."""

from pathlib import Path
import weasyprint

HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>BRAAVOS v0.2 — Engineering Brief</title>
<style>
  @page {
    size: letter;
    margin: 0.50in 0.56in 0.56in 0.56in;
    @top-left {
      content: "BRAAVOS v0.2 · Tiny Tapeout ttihp27a · IHP SG13CMOS5L";
      font-family: 'DejaVu Sans', Arial, sans-serif;
      font-size: 7.3pt;
      color: #64748B;
      border-bottom: 0.5pt solid #E2E8F0;
      padding-bottom: 3pt;
    }
    @top-right {
      content: "Team Engineering Brief · Dec 25, 2026";
      font-family: 'DejaVu Sans', Arial, sans-serif;
      font-size: 7.3pt;
      color: #64748B;
      border-bottom: 0.5pt solid #E2E8F0;
      padding-bottom: 3pt;
    }
    @bottom-left {
      content: "BRAAVOS v0.2 Release Candidate — RTL & Verification Status";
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
    font-size: 8.5pt;
    line-height: 1.38;
    color: #1E293B;
    margin: 0;
  }

  .hero {
    background: #0F172A;
    color: #FFFFFF;
    padding: 15pt 18pt 13pt 18pt;
    border-radius: 7pt;
    margin-bottom: 9pt;
    border-left: 4pt solid #3B82F6;
  }
  .hero-kicker {
    font-size: 7.3pt;
    letter-spacing: 1.0pt;
    text-transform: uppercase;
    color: #93C5FD;
    font-weight: bold;
    margin-bottom: 3pt;
  }
  .hero h1 {
    font-size: 18pt;
    line-height: 1.15;
    margin: 0 0 4pt 0;
    color: #FFFFFF;
    font-weight: bold;
  }
  .hero-sub {
    font-size: 8.6pt;
    color: #CBD5E1;
    margin: 0 0 8pt 0;
    line-height: 1.35;
  }
  .hero-meta {
    display: table;
    width: 100%;
    border-top: 0.6pt solid rgba(255,255,255,0.20);
    padding-top: 6pt;
    font-size: 7.4pt;
    color: #CBD5E1;
  }
  .hero-meta-cell { display: table-cell; width: 25%; padding-right: 6pt; }
  .hero-meta-cell strong { color: #FFFFFF; display: block; font-size: 7.8pt; margin-bottom: 1pt; }

  .kpi-row {
    display: table;
    width: 100%;
    border-spacing: 6pt 0;
    margin: 0 -6pt 9pt -6pt;
  }
  .kpi-card {
    display: table-cell;
    width: 25%;
    background: #F8FAFC;
    border: 0.8pt solid #CBD5E1;
    border-top: 2.5pt solid #2563EB;
    border-radius: 5pt;
    padding: 6.5pt 7.5pt;
    vertical-align: top;
  }
  .kpi-card.green { border-top-color: #059669; background: #F0FDF4; border-color: #BBF7D0; }
  .kpi-card.amber { border-top-color: #D97706; background: #FFFBEB; border-color: #FDE68A; }
  .kpi-num { font-size: 13pt; font-weight: bold; color: #0F172A; line-height: 1.1; }
  .kpi-card.green .kpi-num { color: #065F46; }
  .kpi-card.amber .kpi-num { color: #92400E; }
  .kpi-label { font-size: 7.1pt; color: #475569; margin-top: 2.5pt; line-height: 1.25; }

  h2 {
    font-size: 11.5pt;
    color: #0F172A;
    border-bottom: 1.2pt solid #2563EB;
    padding-bottom: 2pt;
    margin: 2pt 0 6pt 0;
    page-break-after: avoid;
  }
  h2 .sec-num { color: #2563EB; margin-right: 4pt; }
  h3 {
    font-size: 9.0pt;
    color: #1E3A8A;
    margin: 7pt 0 3.5pt 0;
    page-break-after: avoid;
  }
  p { margin: 0 0 5pt 0; }
  ul, ol { margin: 0 0 5pt 0; padding-left: 14pt; }
  li { margin-bottom: 2.5pt; }

  .callout {
    background: #F8FAFC;
    border: 0.6pt solid #CBD5E1;
    border-left: 3.5pt solid #2563EB;
    padding: 6.5pt 9pt;
    border-radius: 0 5pt 5pt 0;
    margin: 6pt 0 7pt 0;
    break-inside: avoid;
  }
  .callout.warn { background: #FFFBEB; border-color: #FDE68A; border-left: 3.5pt solid #D97706; }
  .callout.info { background: #F0FDF4; border-color: #BBF7D0; border-left: 3.5pt solid #059669; }
  .callout-title { font-weight: bold; font-size: 8.4pt; color: #0F172A; margin-bottom: 2.5pt; }

  table {
    width: 100%;
    border-collapse: collapse;
    margin: 4pt 0 7pt 0;
    font-size: 7.4pt;
    line-height: 1.30;
    break-inside: auto;
  }
  thead { display: table-header-group; }
  tr { break-inside: avoid; }
  th {
    background: #0F172A;
    color: #FFFFFF;
    text-align: left;
    padding: 3.8pt 5pt;
    font-weight: bold;
    border: 0.5pt solid #0F172A;
  }
  td {
    padding: 3.4pt 5pt;
    border: 0.5pt solid #CBD5E1;
    vertical-align: top;
  }
  tr:nth-child(even) td { background: #F8FAFC; }

  table.compact { font-size: 6.9pt; line-height: 1.24; }
  table.compact th { padding: 3.2pt 4.2pt; }
  table.compact td { padding: 2.6pt 4.2pt; }

  .num { text-align: right; white-space: nowrap; }

  .badge {
    display: inline-block;
    padding: 1pt 3.6pt;
    border-radius: 2.5pt;
    font-size: 6.4pt;
    font-weight: bold;
    text-transform: uppercase;
    letter-spacing: 0.2pt;
    white-space: nowrap;
  }
  .b-pass { background: #D1FAE5; color: #065F46; }
  .b-open { background: #FEF3C7; color: #92400E; }
  .b-fail { background: #FEE2E2; color: #991B1B; }
  .b-info { background: #DBEAFE; color: #1E40AF; }
  .b-neut { background: #E2E8F0; color: #475569; }

  .cols { display: table; width: 100%; border-spacing: 7pt 0; margin: 0 -7pt 5pt -7pt; }
  .col-2 { display: table-cell; width: 50%; vertical-align: top; }

  .card {
    background: #FFFFFF;
    border: 0.7pt solid #CBD5E1;
    border-radius: 5pt;
    padding: 6pt 8pt;
    margin-bottom: 5.5pt;
    break-inside: avoid;
    font-size: 7.8pt;
    line-height: 1.32;
  }
  .card h4 { margin: 0 0 2.5pt 0; font-size: 8.3pt; color: #0F172A; }

  code {
    font-family: 'DejaVu Sans Mono', monospace;
    font-size: 7.0pt;
    background: #F1F5F9;
    padding: 0.5pt 2pt;
    border-radius: 2pt;
    color: #0F172A;
  }
  .hero code, th code {
    background: rgba(255,255,255,0.14);
    color: #F8FAFC;
  }

  .svg-wrap {
    border: 0.7pt solid #CBD5E1;
    border-radius: 6pt;
    background: #FFFFFF;
    padding: 5.5pt 6.5pt;
    margin: 4.5pt 0 6pt 0;
    text-align: center;
    break-inside: avoid;
  }
  .svg-caption {
    font-size: 7.0pt;
    color: #475569;
    margin-top: 3pt;
    font-style: italic;
  }

  .page-break { page-break-before: always; }
</style>
</head>
<body>

<!-- ==================== PAGE 1: OVERVIEW & STATUS ==================== -->
<div class="hero">
  <div class="hero-kicker">Tiny Tapeout ttihp27a · Jane Street Protocol Emulator Competition</div>
  <h1>BRAAVOS v0.2 Engineering Brief</h1>
  <div class="hero-sub">
    Architecture Specification, Measured Verification Results, Multi-SRAM Physical Readiness, and Remaining Tapeout Sign-Off Items
  </div>
  <div class="hero-meta">
    <div class="hero-meta-cell"><strong>Target Process</strong>IHP SG13CMOS5L (8×4 tiles, ~1.0&nbsp;mm²)</div>
    <div class="hero-meta-cell"><strong>Clock &amp; Interface</strong>60&nbsp;MHz · 24 digital pins · SPI Mode 0</div>
    <div class="hero-meta-cell"><strong>Top Module / ID</strong><code>tt_um_lucasew0_braavos_v02</code> (<code>0xC402</code>)</div>
    <div class="hero-meta-cell"><strong>Schedule</strong>Internal freeze Jan 15 · Submit Jan 18, 2027</div>
  </div>
</div>

<div class="kpi-row">
  <div class="kpi-card green">
    <div class="kpi-num">0 Warnings</div>
    <div class="kpi-label">Clean under <code>verilator --lint-only -Wall</code> and <code>iverilog -g2005 -Wall</code>. Latch-free RTL; <code>30</code> CMOS / <code>63</code> NAND max depth.</div>
  </div>
  <div class="kpi-card green">
    <div class="kpi-num">12/12 Q.E.D.</div>
    <div class="kpi-label">Yosys MiniSAT formal SAT proofs across OD safety, 10BASE-T phase symmetry, 1-cycle TCAM/CLC traps, RLE bounds, and 3-slot TDM.</div>
  </div>
  <div class="kpi-card green">
    <div class="kpi-num">40/40 (100%)</div>
    <div class="kpi-label">Parallel RTL mutation score (0 errors), 120/120 differential fuzzer (0 errata), 5/5 VCD wire checks (0 violations), 22/22 cocotb tests.</div>
  </div>
  <div class="kpi-card amber">
    <div class="kpi-num">P&amp;R Pending</div>
    <div class="kpi-label">Local LibreLane <code>ttihp27a</code> place-and-route, 3-corner OpenSTA, DRC/LVS/IR drop, and post-P&amp;R gate-level sim are still open.</div>
  </div>
</div>

<h2><span class="sec-num">1.</span> Summary</h2>
<p>
  BRAAVOS v0.1 (<code>src/</code>) proved that a dual-plane protocol emulator with an IHP <code>512x16</code> SRAM macro can close 60 MHz place-and-route on an 8×4 <code>ttihp27a</code> tile array (~53% die utilization, 8/8 baseline tests passing). That design remains unmodified in <code>src/</code> and on the <code>v0.1-baseline</code> branch, alongside a localized 3-bug safety-net branch (<code>v0.1-bugfixes</code>).
</p>
<p>
  Simulation stress tests against v0.1 (<code>experiments/pain_test/</code>) identified three localized bit-engine defects (half-width TX stuff bits and silent RX corruption, missing differential-Manchester phase-0 inversion, and full-period DPLL reload) and four structural constraints: 32-word per-engine program stores overflowing on multi-feature protocols, lack of dynamic per-instruction <code>oe</code> turnaround, lack of multi-pin <code>WAIT</code> abort, and inability to sustain counted 50%-duty 10BASE-T at 60 MHz.
</p>
<p>
  BRAAVOS v0.2 (<code>v02/</code>) addresses those constraints by replacing the four latch-backed 16-bit bit-engines with a single 4-stage barrel-threaded 32-bit VLIW core sharing a <code>512x32</code> dual-SRAM code store (128 instructions per thread), paired with a 60 MHz pin front-end (crossbar, 4× Pin-CLC, 6-rule wildcard TCAM reflex, 24-bit timer) and a dedicated-SRAM 60 MHz RLE logic analyzer and glitch fuzzer. The mid-plane (host SPI, 16-bit byte-engine with SRAM #3, 2× CRC, 10× FIFO, mailbox) is reused unmodified from v0.1.
</p>

<div class="callout warn">
  <div class="callout-title">What Still Needs Physical Sign-Off (Not Yet Run)</div>
  <ul style="margin-bottom:0;">
    <li><strong>LibreLane place-and-route has not been run yet on BRAAVOS v0.2.</strong> Area (~55.0% est. with 4 SRAMs) and logic depth (<code>30</code> CMOS / <code>63</code> NAND) are pre-layout Yosys measurements, not post-route numbers.</li>
    <li><strong>3-corner 60 MHz OpenSTA, routing congestion, KLayout DRC, LVS, antenna, and static IR drop</strong> across 4 SRAM macros (or the validated 3-SRAM fallback) must be verified on a local Docker/LibreLane host using <code>v02/physical/stage_tapeout.py</code>.</li>
    <li><strong>Post-P&amp;R gate-level simulation (<code>GATES=yes</code>)</strong> is wired in <code>v02/test/Makefile</code> and staged <code>test/Makefile</code>, but cannot run until LibreLane produces <code>tt_um_lucasew0_braavos_v02.nl.v</code>.</li>
    <li><strong>FPGA hardware-in-the-loop testing</strong> against physical I2C, SPI, CAN, USB, or Ethernet peripherals has not been run yet.</li>
  </ul>
</div>

<h3>Repository Structure (3-Branch Model)</h3>
<table class="compact">
  <thead>
    <tr><th style="width:22%;">Location / Branch</th><th style="width:44%;">Contents</th><th style="width:34%;">Current State</th></tr>
  </thead>
  <tbody>
    <tr><td><code>main</code> (<code>src/</code>, <code>v02/</code>, <code>experiments/</code>)</td><td>Integrated repo: unmodified v0.1 (<code>src/</code>), candidate v0.2 (<code>v02/</code>), datasheet docs (<code>v02/docs/</code>), and archived exploration (<code>experiments/</code>).</td><td><span class="badge b-pass">RTL &amp; Verif Green</span> <span class="badge b-open">P&amp;R Open</span></td></tr>
    <tr><td><code>v0.1-baseline</code></td><td>Unmodified upstream snapshot (<code>lucasew0/ttihp-js-asic@v0.1-baseline</code>).</td><td><span class="badge b-pass">Hardened 60 MHz</span> (reference)</td></tr>
    <tr><td><code>v0.1-bugfixes</code></td><td>Fallback branch fixing the 3 v0.1 bit-engine bugs with zero CSR/ISA changes (<code>8/8</code> + <code>6/6</code> pass, <code>+3.33%</code> cells).</td><td><span class="badge b-info">Safety Net</span> (ready if v0.2 P&amp;R slips)</td></tr>
    <tr><td><code>v02/extensions/</code></td><td>4 standalone experimental Verilog modules (<code>ext1</code>–<code>ext4</code>, not wired into top).</td><td><span class="badge b-neut">Isolated</span> until baseline v0.2 closes P&amp;R</td></tr>
  </tbody>
</table>

<!-- ==================== PAGE 2: v0.1 AUDIT & STAGE 0 BAKE-OFF ==================== -->
<div class="page-break"></div>
<h2><span class="sec-num">2.</span> Motivation: v0.1 Pain-Test Audit &amp; Stage 0 Bake-Off</h2>
<p>
  Before writing v0.2 RTL, we audited unmodified v0.1 in simulation (<code>experiments/pain_test/</code>) and benchmarked six cycle-accurate 60 MHz Python architecture models (<code>experiments/arch_lab/batch1/</code> and <code>batch2/</code>) across eight closed-loop protocols with independent pin decoders.
</p>

<h3>v0.1 Empirical Findings (<code>experiments/pain_test/</code>)</h3>
<table class="compact">
  <thead>
    <tr><th style="width:21%;">Area Tested</th><th style="width:11%;">Finding</th><th style="width:38%;">Measured Simulation Behavior</th><th style="width:30%;">Root Cause in v0.1</th></tr>
  </thead>
  <tbody>
    <tr>
      <td><strong>Bit-Stuffing (CAN / USB)</strong></td>
      <td><span class="badge b-fail">RTL Bug</span></td>
      <td>Stuff bits emitted at 50% width (2-tick loop) or 33% width (3-tick loop); RX silently corrupted payloads (<code>err=False</code>).</td>
      <td><code>braavos_bit_engine.v</code> replayed only <code>OUT</code>/<code>IN</code>, skipping loop <code>jmp</code> ticks.</td>
    </tr>
    <tr>
      <td><strong>Diff-Manchester TX</strong></td>
      <td><span class="badge b-fail">RTL Bug</span></td>
      <td>Phase 0 failed 6/16 bits on repeated values (<code>l0 == l1</code>, common-mode collapse).</td>
      <td>Partner lane inversion applied in <code>phase==1</code> branch only, omitted in <code>phase==0</code>.</td>
    </tr>
    <tr>
      <td><strong>DPLL / <code>resync</code></strong></td>
      <td><span class="badge b-fail">RTL Bug</span></td>
      <td><code>resync</code> sampled at +100% edge instead of +50% mid-bit; -6.25% fast stream caused 0/8 samples (tick starvation).</td>
      <td>Reloaded <code>div_cnt &lt;= div_i</code> instead of <code>div_i &gt;&gt; 1</code>.</td>
    </tr>
    <tr>
      <td><strong>10BASE-T &amp; Store Cap</strong></td>
      <td><span class="badge b-open">Arch Limit</span></td>
      <td><code>.wrap</code> stalled at EOF; <code>jmp</code> broke 10 Mbps or 50% duty. 4/5 realistic protocols exceeded 32 words (I2C 59, CAN 43, SWD 40, USB 34).</td>
      <td>32-word latch store, no zero-overhead loop, no dynamic <code>oe</code>, no multi-pin <code>WAIT</code> abort.</td>
    </tr>
  </tbody>
</table>

<h3>Stage 0 Six-Candidate Bake-Off (<code>experiments/arch_lab/</code>)</h3>
<table class="compact">
  <thead>
    <tr><th style="width:22%;">Candidate</th><th style="width:10%;">Protos</th><th style="width:12%;">Concurrent</th><th style="width:13%;">Est. 8×4 Area</th><th style="width:11%;">Decision</th><th style="width:32%;">Measured Trade-Off Summary</th></tr>
  </thead>
  <tbody>
    <tr>
      <td><strong>C1: VLIW-DSP + Pin-CLC</strong></td>
      <td>8 / 8</td>
      <td>2–3</td>
      <td>~54–67%, 1 SRAM</td>
      <td><span class="badge b-info">Adopt Parts</span></td>
      <td>Compact 32-bit VLIW code (avg 14.4w) and 1-cycle LUT4 Pin-CLC traps (~1.4% die); latch stores cap engine count.</td>
    </tr>
    <tr>
      <td><strong>C2: SRAM Non-CPU FSM</strong></td>
      <td>8/8 factored<br>(1/8 raw)</td>
      <td>1–2 muxed</td>
      <td>~39–43%, 3 SRAM</td>
      <td><span class="badge b-neut">Archived</span></td>
      <td>Raw FSM overflowed 512 entries by 2×–356×; factored FSM passed 8/8 but needed a custom compiler and blocked 10BASE-T RX at lat=2.</td>
    </tr>
    <tr>
      <td><strong>C3: Timestamp + LA/Fuzzer</strong></td>
      <td>8 / 8</td>
      <td>2–3</td>
      <td>~59–71%, 2 SRAM</td>
      <td><span class="badge b-pass">Adopt Add-On</span></td>
      <td>Lossless 60 MHz RLE capture (4.7×–245×) and 1-cycle glitch injection; exposed 16-bit timer wrap at 546 us on 1-Wire (widened to 24-bit).</td>
    </tr>
    <tr>
      <td><strong>C4: Barrel-Threaded VLIW</strong></td>
      <td>8 / 8</td>
      <td>Up to 4</td>
      <td>~43–48%, 2 SRAM</td>
      <td><span class="badge b-pass">Selected Core</span></td>
      <td>Single pipelined 32-bit VLIW core over <code>512x32</code> SRAM (128w/thread, 0 latches); 3-slot wheel <code>[0,1,2]</code> matches 10BASE-T 50 ns half-bits with 0 hazards.</td>
    </tr>
    <tr>
      <td><strong>C5: 4×4 Micro-CGRA</strong></td>
      <td>3 / 8 solo</td>
      <td>1</td>
      <td>~31–36%, 0 SRAM</td>
      <td><span class="badge b-fail">Rejected</span></td>
      <td>Fit streaming PHYs (10BASE-T 10/16 tiles) but overflowed stateful protocols (SWD 19, I2C 20, CAN/USB 22–23, 1-Wire 26).</td>
    </tr>
    <tr>
      <td><strong>C6: Match-Action TCAM</strong></td>
      <td>7/8 @16r<br>8/8 @24r</td>
      <td>1 / bank</td>
      <td>~40–65%, 0 SRAM</td>
      <td><span class="badge b-info">Adopt Front-End</span></td>
      <td>Too large as a sole core, but shrinking to a 6-rule wildcard TCAM gives 1-cycle (16.7 ns) I2C ACK and CAN arbitration kill outside the TDM wheel.</td>
    </tr>
  </tbody>
</table>

<div class="callout">
  <div class="callout-title">Key Architectural Decision</div>
  Combining C4 (barrel-threaded 32-bit VLIW + <code>512x32</code> SRAM), C1 (4× Pin-CLC), C6 (6-rule wildcard TCAM), and C3 (24-bit timer + SRAM #4 RLE logic analyzer and glitch fuzzer) eliminated v0.1's 2,240 latches and reduced flattened standard-cell count by ~28% while expanding code storage 8× per thread.
</div>

<!-- ==================== PAGE 3: v0.2 ARCHITECTURE ==================== -->
<div class="page-break"></div>
<h2><span class="sec-num">3.</span> BRAAVOS v0.2 Architecture (<code>v02/docs/architecture.md</code>)</h2>
<p>
  All Verilog <code>localparam</code> definitions (<code>v02/rtl/braavos_v02_defs.vh</code>) and Python register constants (<code>v02/sw/v02_defs.py</code>) are generated from a single declarative specification (<code>v02/spec/isa_spec.py</code>) to prevent spec/RTL drift. External pins remain identical to v0.1 (<code>ui[7:5]</code>/<code>uo[7]</code> host SPI, <code>uo[6]</code> host IRQ, <code>ui[4:0]</code>, <code>uo[5:0]</code>, <code>uio[7:0]</code> protocol I/O).
</p>

<div class="svg-wrap">
  <svg viewBox="0 0 740 264" width="100%" xmlns="http://www.w3.org/2000/svg" font-family="DejaVu Sans, Arial, sans-serif">
    <defs>
      <marker id="arr" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">
        <path d="M 0 1 L 10 5 L 0 9 z" fill="#475569"/>
      </marker>
      <marker id="arrB" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">
        <path d="M 0 1 L 10 5 L 0 9 z" fill="#1D4ED8"/>
      </marker>
    </defs>

    <rect x="4" y="4" width="732" height="256" rx="8" fill="#F8FAFC" stroke="#CBD5E1" stroke-width="1.1"/>
    <text x="16" y="21" font-size="9.6" font-weight="bold" fill="#0F172A">BRAAVOS v0.2 BLOCK DIAGRAM (tt_um_lucasew0_braavos_v02 · 60 MHz · 4× 512×16 SRAM)</text>

    <rect x="16" y="32" width="114" height="54" rx="5" fill="#EFF6FF" stroke="#2563EB" stroke-width="1.2"/>
    <text x="73" y="49" text-anchor="middle" font-size="8.8" font-weight="bold" fill="#1E3A8A">Host SPI Port</text>
    <text x="73" y="61" text-anchor="middle" font-size="7.5" fill="#334155">Reused v0.1 SPI0</text>
    <text x="73" y="73" text-anchor="middle" font-size="7.1" fill="#475569">0x02 W / 0x03 R</text>

    <rect x="152" y="32" width="272" height="54" rx="5" fill="#FFFFFF" stroke="#64748B" stroke-width="1.1"/>
    <text x="288" y="48" text-anchor="middle" font-size="8.5" font-weight="bold" fill="#0F172A">Reused Mid-Plane: FIFOs · 2× CRC · Mailbox</text>
    <text x="288" y="61" text-anchor="middle" font-size="7.5" fill="#334155">8× Thread 4×16 FIFOs + 2× Mailbox FIFOs</text>
    <text x="288" y="73" text-anchor="middle" font-size="7.1" fill="#475569">Uniform 2-cycle read latency across SRAMs &amp; CSRs</text>

    <rect x="446" y="32" width="276" height="54" rx="5" fill="#F0FDF4" stroke="#059669" stroke-width="1.2"/>
    <text x="584" y="48" text-anchor="middle" font-size="8.6" font-weight="bold" fill="#065F46">Byte-Engine (Reused v0.1) + SRAM #3</text>
    <text x="584" y="61" text-anchor="middle" font-size="7.5" fill="#334155">16-bit CPU · u_be_sram (512×16 @ 0x0000)</text>
    <text x="584" y="73" text-anchor="middle" font-size="7.1" fill="#475569">Framing, live CRC injection, WAITEV, CSR control</text>

    <rect x="16" y="106" width="448" height="80" rx="6" fill="#DBEAFE" stroke="#1D4ED8" stroke-width="1.4"/>
    <text x="240" y="122" text-anchor="middle" font-size="9.2" font-weight="bold" fill="#1E3A8A">4-STAGE BARREL-THREADED 32-BIT VLIW CORE (braavos_v02_barrel_core)</text>

    <rect x="26" y="130" width="140" height="47" rx="4" fill="#FFFFFF" stroke="#3B82F6" stroke-width="0.9"/>
    <text x="96" y="144" text-anchor="middle" font-size="7.9" font-weight="bold" fill="#0F172A">512×32 Dual SRAM</text>
    <text x="96" y="156" text-anchor="middle" font-size="7.1" fill="#334155">SRAM #1/#2 (0x4000)</text>
    <text x="96" y="168" text-anchor="middle" font-size="7.0" fill="#1D4ED8">128×32b/thread · A_MEN 4 CMOS</text>

    <rect x="176" y="130" width="138" height="47" rx="4" fill="#FFFFFF" stroke="#3B82F6" stroke-width="0.9"/>
    <text x="245" y="144" text-anchor="middle" font-size="7.9" font-weight="bold" fill="#0F172A">8-Entry TDM Wheel</text>
    <text x="245" y="156" text-anchor="middle" font-size="7.1" fill="#334155">[0,1,2,3] · [0,1,2] · [0,0,0,0]</text>
    <text x="245" y="168" text-anchor="middle" font-size="7.0" fill="#065F46">0 hazards on 3/4 slots</text>

    <rect x="324" y="130" width="130" height="47" rx="4" fill="#FFFFFF" stroke="#3B82F6" stroke-width="0.9"/>
    <text x="389" y="144" text-anchor="middle" font-size="7.9" font-weight="bold" fill="#0F172A">32-bit VLIW Pipeline</text>
    <text x="389" y="156" text-anchor="middle" font-size="7.1" fill="#334155">TX+RX+OE+SS+CRC+FLOW</text>
    <text x="389" y="168" text-anchor="middle" font-size="7.0" fill="#334155">RPT fwd · HW OD guard</text>

    <rect x="480" y="106" width="242" height="80" rx="6" fill="#FEF3C7" stroke="#D97706" stroke-width="1.3"/>
    <text x="601" y="122" text-anchor="middle" font-size="8.8" font-weight="bold" fill="#92400E">RLE LA &amp; GLITCH FUZZER</text>
    <text x="601" y="137" text-anchor="middle" font-size="8.0" font-weight="bold" fill="#0F172A">braavos_v02_la_fuzzer</text>
    <text x="601" y="150" text-anchor="middle" font-size="7.2" fill="#334155">SRAM #4 (512×16 @ 0x6000)</text>
    <text x="601" y="163" text-anchor="middle" font-size="7.1" fill="#475569">8-ch/8-bit &amp; 4-ch/12-bit RLE capture</text>
    <text x="601" y="175" text-anchor="middle" font-size="7.1" fill="#92400E">1..255-clk FORCE_0/1/INV/Z fault inject</text>

    <rect x="16" y="204" width="706" height="44" rx="5" fill="#0F172A"/>
    <text x="369" y="222" text-anchor="middle" font-size="8.6" font-weight="bold" fill="#FFFFFF">60 MHz Pin Front-End (braavos_v02_pin_fe): Crossbar · 4× Pin-CLC (LUT4) · 6-Rule TCAM · 24-bit Timer</text>
    <text x="369" y="237" text-anchor="middle" font-size="7.4" fill="#93C5FD">2-FF input sync · registered uo_obs_r loopback · 1-cycle (16.7 ns) pin overrides &amp; thread traps · 19 protocol pins</text>

    <line x1="130" y1="59" x2="150" y2="59" stroke="#475569" stroke-width="1.2" marker-end="url(#arr)"/>
    <line x1="424" y1="59" x2="444" y2="59" stroke="#475569" stroke-width="1.2" marker-end="url(#arr)" marker-start="url(#arr)"/>
    <line x1="260" y1="86" x2="260" y2="104" stroke="#1D4ED8" stroke-width="1.2" marker-end="url(#arrB)" marker-start="url(#arrB)"/>
    <line x1="584" y1="86" x2="584" y2="104" stroke="#475569" stroke-width="1.2" marker-end="url(#arr)" marker-start="url(#arr)"/>
    <line x1="240" y1="186" x2="240" y2="202" stroke="#1D4ED8" stroke-width="1.3" marker-end="url(#arrB)" marker-start="url(#arrB)"/>
    <line x1="601" y1="186" x2="601" y2="202" stroke="#D97706" stroke-width="1.3" marker-end="url(#arr)" marker-start="url(#arr)"/>
  </svg>
  <div class="svg-caption">Figure 1: BRAAVOS v0.2 top-level block diagram. Standalone modules in <code>v02/extensions/</code> are not wired into <code>braavos_v02_top.v</code>.</div>
</div>

<h3>3-Slot TDM Wheel (<code>[0, 1, 2]</code>) and Zero-Hazard 10BASE-T Timing</h3>
<p>
  On the 4-stage pipeline (<code>IF -> ID -> EX -> WB</code>), a 3-slot wheel <code>[T0, T1, T2]</code> resolves every branch in <code>EX</code> before the same thread re-enters <code>IF</code> (proven hazard-free by <code>proof5_tdm_3slot_zero_hazard</code>) and provides 20.0 MHz per thread—matching IEEE 802.3 10BASE-T's 50 ns (3-clock) half-bit period for simultaneous TX and RX while leaving T2 idle or available for a third protocol.
</p>

<div class="svg-wrap">
  <svg viewBox="0 0 740 88" width="100%" xmlns="http://www.w3.org/2000/svg" font-family="DejaVu Sans, Arial, sans-serif">
    <text x="10" y="14" font-size="8.2" font-weight="bold" fill="#0F172A">60 MHz Clock:</text>
    <g font-size="7.5" text-anchor="middle">
      <rect x="124" y="2" width="66" height="16" fill="#F1F5F9" stroke="#CBD5E1"/><text x="157" y="13" fill="#475569">Clk 0</text>
      <rect x="190" y="2" width="66" height="16" fill="#F1F5F9" stroke="#CBD5E1"/><text x="223" y="13" fill="#475569">Clk 1</text>
      <rect x="256" y="2" width="66" height="16" fill="#F1F5F9" stroke="#CBD5E1"/><text x="289" y="13" fill="#475569">Clk 2</text>
      <rect x="322" y="2" width="66" height="16" fill="#F1F5F9" stroke="#CBD5E1"/><text x="355" y="13" fill="#475569">Clk 3</text>
      <rect x="388" y="2" width="66" height="16" fill="#F1F5F9" stroke="#CBD5E1"/><text x="421" y="13" fill="#475569">Clk 4</text>
      <rect x="454" y="2" width="66" height="16" fill="#F1F5F9" stroke="#CBD5E1"/><text x="487" y="13" fill="#475569">Clk 5</text>
      <rect x="520" y="2" width="66" height="16" fill="#F1F5F9" stroke="#CBD5E1"/><text x="553" y="13" fill="#475569">Clk 6</text>
      <rect x="586" y="2" width="66" height="16" fill="#F1F5F9" stroke="#CBD5E1"/><text x="619" y="13" fill="#475569">Clk 7</text>
      <rect x="652" y="2" width="66" height="16" fill="#F1F5F9" stroke="#CBD5E1"/><text x="685" y="13" fill="#475569">Clk 8</text>
    </g>

    <text x="10" y="37" font-size="8.2" font-weight="bold" fill="#1E3A8A">TDM Slot:</text>
    <g font-size="7.5" font-weight="bold" text-anchor="middle">
      <rect x="124" y="23" width="66" height="21" fill="#2563EB" stroke="#1E40AF"/><text x="157" y="36" fill="#FFF">T0: Eth TX</text>
      <rect x="190" y="23" width="66" height="21" fill="#059669" stroke="#047857"/><text x="223" y="36" fill="#FFF">T1: Eth RX</text>
      <rect x="256" y="23" width="66" height="21" fill="#64748B" stroke="#475569"/><text x="289" y="36" fill="#FFF">T2: Free</text>
      <rect x="322" y="23" width="66" height="21" fill="#2563EB" stroke="#1E40AF"/><text x="355" y="36" fill="#FFF">T0: Eth TX</text>
      <rect x="388" y="23" width="66" height="21" fill="#059669" stroke="#047857"/><text x="421" y="36" fill="#FFF">T1: Eth RX</text>
      <rect x="454" y="23" width="66" height="21" fill="#64748B" stroke="#475569"/><text x="487" y="36" fill="#FFF">T2: Free</text>
      <rect x="520" y="23" width="66" height="21" fill="#2563EB" stroke="#1E40AF"/><text x="553" y="36" fill="#FFF">T0: Eth TX</text>
      <rect x="586" y="23" width="66" height="21" fill="#059669" stroke="#047857"/><text x="619" y="36" fill="#FFF">T1: Eth RX</text>
      <rect x="652" y="23" width="66" height="21" fill="#64748B" stroke="#475569"/><text x="685" y="36" fill="#FFF">T2: Free</text>
    </g>

    <text x="10" y="63" font-size="8.0" font-weight="bold" fill="#334155">T0 Wire Output:</text>
    <rect x="124" y="50" width="198" height="16" rx="2.5" fill="#DBEAFE" stroke="#2563EB"/>
    <text x="223" y="61" text-anchor="middle" font-size="7.3" fill="#1E3A8A" font-weight="bold">Bit 0 · Phase 1 (3 clks = 50 ns)</text>
    <rect x="322" y="50" width="198" height="16" rx="2.5" fill="#93C5FD" stroke="#2563EB"/>
    <text x="421" y="61" text-anchor="middle" font-size="7.3" fill="#1E3A8A" font-weight="bold">Bit 0 · Phase 2 (3 clks = 50 ns)</text>
    <rect x="520" y="50" width="198" height="16" rx="2.5" fill="#DBEAFE" stroke="#2563EB"/>
    <text x="619" y="61" text-anchor="middle" font-size="7.3" fill="#1E3A8A" font-weight="bold">Bit 1 · Phase 1 (3 clks = 50 ns)</text>

    <text x="124" y="81" font-size="7.4" fill="#475569">Measured in RTL sim: 384/384 active cycles l1 == ~l0, dual hardware CRC-32 matching zlib.crc32, clean EOF Hi-Z.</text>
  </svg>
  <div class="svg-caption">Figure 2: 3-slot TDM schedule wheel delivering simultaneous 10.00 Mbps full-duplex 10BASE-T TX and RX with zero pipeline bubbles.</div>
</div>

<h3>Yosys Pre-Layout Synthesis Comparison (v0.1 vs. v0.2, Yosys 0.33)</h3>
<table class="compact">
  <thead>
    <tr><th>Metric (<code>RM_IHPSG13_1P_512x16_c2_bm_bist</code> blackboxed)</th><th class="num">BRAAVOS v0.1</th><th class="num">BRAAVOS v0.2 RC</th><th class="num">Delta</th></tr>
  </thead>
  <tbody>
    <tr><td>Total Yosys cells (excl. SRAM macros)</td><td class="num">47,133</td><td class="num">33,820</td><td class="num">-28.2%</td></tr>
    <tr><td>Flip-flops / Latches</td><td class="num">2,873 / 2,240</td><td class="num">3,433 / 0</td><td class="num">+560 FF / -100% latches</td></tr>
    <tr><td>Weighted gate equivalents (GE)</td><td class="num">56,654</td><td class="num">43,240</td><td class="num">-23.7% std-cell area</td></tr>
    <tr><td><code>512x16</code> SRAM macros (4.5% die each)</td><td class="num">1 (4.5%)</td><td class="num">4 (18.0%)</td><td class="num">+3 macros (+13.5%)</td></tr>
    <tr><td>Die utilization (v0.1 post-P&amp;R vs. v0.2 pre-P&amp;R estimate)</td><td class="num">53.0% (P&amp;R)</td><td class="num">~55.0% (est.)</td><td class="num">+2.0% (est.)</td></tr>
    <tr><td>Full-chip max logic depth (<code>ltp -noff</code>, CMOS / NAND)</td><td class="num">38 / 77</td><td class="num">30 / 63</td><td class="num">-8 CMOS / -14 NAND</td></tr>
    <tr><td>Code-SRAM <code>A_MEN</code> / worst SRAM-input depth (CMOS)</td><td class="num">1 / 1</td><td class="num">4 / 11 (<code>A_ADDR</code>)</td><td class="num">Down from 28 pre-fix</td></tr>
  </tbody>
</table>

<!-- ==================== PAGE 4: LIVE RTL PROTOCOLS ==================== -->
<div class="page-break"></div>
<h2><span class="sec-num">4.</span> Live RTL Protocol Portfolio (12 Protocols + 2 Autonomous Demos)</h2>
<p>
  All 22 cocotb RTL tests (<code>v02/test/</code>) run against unmodified <code>v02/rtl/*.v</code> and four behavioral IHP <code>512x16</code> SRAM models at 60 MHz. Every test monitors external pads for zero power-on pin glitches, zero open-drain <code>uio_oe &amp; uio_out</code> violations, and zero half-duplex bus contention cycles. Four additional protocols and two multi-thread demos were added after the initial eight protocols with zero RTL changes.
</p>

<table class="compact">
  <thead>
    <tr>
      <th style="width:4%;">#</th>
      <th style="width:17%;">Protocol / Demo</th>
      <th style="width:9%;">Wheel</th>
      <th style="width:12%;">Insns (+BE)</th>
      <th style="width:16%;">Measured Rate</th>
      <th style="width:42%;">Verified Behavior in Live 60 MHz RTL</th>
    </tr>
  </thead>
  <tbody>
    <tr><td>1</td><td><strong>UART (FD)</strong></td><td><code>[0,1,2,3]</code></td><td>5 TX + 9 RX</td><td>115.4k &amp; 1.50 Mbps</td><td>Simultaneous TX/RX at both rates, +0.16% baud error at 115.2k, 0 power-on glitches.</td></tr>
    <tr><td>2</td><td><strong>SPI Modes 0–3</strong></td><td><code>[0,1,2,3]</code></td><td>6 / mode</td><td>3.75 MHz SCLK</td><td>All four CPOL/CPHA modes full-duplex multi-byte; 0 CS_N / SCLK glitches at startup.</td></tr>
    <tr><td>3</td><td><strong>I2C Ctrl + Tgt</strong></td><td><code>[0,1,2,3]</code></td><td>19 + 11</td><td>375.0 kHz</td><td>On-chip controller + target on shared OD bus: 1-cyc TCAM ACK, 2.0 us stretch, Pin-CLC STOP, 0 OD viol.</td></tr>
    <tr><td>4</td><td><strong>CAN 2.0A</strong></td><td><code>[0,1,2,3]</code></td><td>76 + 30 (+8w)</td><td>1.000 Mbps</td><td>Uniform 60-clk bit width across 5 stuff bits, BE HW CRC-15 (<code>0x6A9F</code>), RX syndrome 0, 1-cyc TCAM arb kill.</td></tr>
    <tr><td>5</td><td><strong>USB 1.1 LS</strong></td><td><code>[0,1,2,3]</code></td><td>42 + 23 (+7w)</td><td>1.500 Mbps</td><td>NRZI + 6-ones stuffing, HW CRC-16 (<code>0x9F3F</code>), 80-clk SE0, 0-contention <code>OE_DIFF_HIZ</code> turnaround, RX ACK.</td></tr>
    <tr><td>6</td><td><strong>10BASE-T FD</strong></td><td><code>[0,1,2]</code></td><td>4 TX + 4 RX</td><td>10.000 Mbps</td><td>Simultaneous 64-bit TX &amp; RX, 384/384 active cycles <code>l1 == ~l0</code>, dual live HW CRC-32, clean EOF.</td></tr>
    <tr><td>7</td><td><strong>ARM SWD</strong></td><td><code>[0,1,2,3]</code></td><td>27</td><td>7.5 / 5.0 MHz</td><td>ADIv5 DPIDR read (<code>0x2BA01477</code>), 3-bit ACK + parity, 0 contention across both turnarounds.</td></tr>
    <tr><td>8</td><td><strong>1-Wire</strong></td><td><code>[0,1,2,3]</code></td><td>24</td><td>14.29 kbps</td><td>Real 60 MHz pulse widths (480 us reset, 6/60 us slots), 24-bit timer past 2.10 ms without wrap, 0 OD viol.</td></tr>
    <tr><td>9</td><td><strong>WS2812B LED</strong></td><td><code>[0,1,2]</code></td><td>8</td><td>800.000 kHz</td><td>48-bit GRB + 56.2 us reset; 0.0 ns timing error (0.40/0.85 us and 0.80/0.45 us) via branchless 3-slot loop.</td></tr>
    <tr><td>10</td><td><strong>PS/2 Bidir</strong></td><td><code>[0,1,2,3]</code></td><td>27</td><td>15.0 kHz</td><td>Device-to-host make/break (<code>0x1C, 0xF0, 0x1C</code>) + host-to-device RTS (<code>111 us</code> inhibit, <code>0xED</code>, ACK); 0 OD viol.</td></tr>
    <tr><td>11</td><td><strong>JTAG 1149.1</strong></td><td><code>[0,1,2,3]</code></td><td>80</td><td>3.75 MHz TCK</td><td>Single thread drives all 4 wires across 12 TAP states: <code>IDCODE = 0x1BA00477</code>, IR and DR shifts, 0 glitches.</td></tr>
    <tr><td>12</td><td><strong>NEC 38 kHz IR</strong></td><td><code>[0,1,2,3]</code></td><td>27</td><td>37.975 kHz</td><td>Baseband envelope + modulated carrier (32.9% duty, 0.07% err, 0 carrier leaks) decoding <code>0x59 / 0x1C</code>.</td></tr>
    <tr><td>D1</td><td><strong>UART↔SPI Bridge</strong></td><td><code>[0,1,2,3]</code></td><td>20 (+9w)</td><td>1.5M ↔ 3.75M</td><td>3 threads + BE bridge 6/6 bytes (<code>0.33 us</code> RX-to-CS, <code>3.42 us</code> end-to-end) with 0 host SPI ops after launch.</td></tr>
    <tr><td>D2</td><td><strong>Auto-Baud RE</strong></td><td><code>[0,1,2,3]</code></td><td>9 (+26w)</td><td>115.2k &amp; 921.6k</td><td>One binary measures both unknown rates via Pin-CLC + 24b <code>TCAP</code>, sets <code>T0_DIV</code>, decodes payload, logs RLE (755×).</td></tr>
  </tbody>
</table>

<div class="cols">
  <div class="col-2">
    <div class="card">
      <h4>RP2350 Host Loader (<code>v02/sw/rp2350_loader.py</code>)</h4>
      <p>
        Dependency-free MicroPython (<code>machine.SPI</code>) and CPython loader supporting <code>G_ID</code> probe, <code>512x32</code> dual-SRAM code loads, byte-engine SRAM loads, glitch-free <code>T_LANECFG</code>-before-<code>G_PINSEL</code> ordering, single-word FIFO reads, RLE LA decode, and sigrok CSV export. Verified by 16/16 pytest unit tests and bit-exact RTL simulation (<code>test_09</code>).
      </p>
    </div>
  </div>
  <div class="col-2">
    <div class="card">
      <h4>Standalone Extensions (<code>v02/extensions/</code>, Isolated)</h4>
      <p>
        Four optional Verilog modules were unit-tested (4/4 cocotb) and Yosys-benchmarked with +0 timing depth: <code>ext1</code> 13-pin glitch filter (+2.05% die), <code>ext2</code> 1-cycle thread crossbar + burst DMA (+1.49%), <code>ext3</code> TCAM auto-fuzzer (+1.34% gross / ~+0.90% net), and <code>ext4</code> 4B/5B + 16×6 LUT + PRBS (+2.90%). Intentionally excluded from <code>braavos_v02_top.v</code> until baseline v0.2 closes P&amp;R.
      </p>
    </div>
  </div>
</div>

<!-- ==================== PAGE 5: VERIFICATION STACK ==================== -->
<div class="page-break"></div>
<h2><span class="sec-num">5.</span> Verification Stack (<code>v02/docs/verification.md</code>)</h2>
<p>
  All four automated verification layers under <code>v02/verif/</code> were re-run on the final lint-clean RTL (<code>verilator -Wall</code> and <code>iverilog -Wall</code> at 0 warnings) with zero failures or errors.
</p>

<table class="compact">
  <thead>
    <tr><th style="width:23%;">Verification Layer</th><th style="width:27%;">Tool / Script</th><th style="width:36%;">Measured Result on Lint-Clean RC</th><th style="width:14%;">Status</th></tr>
  </thead>
  <tbody>
    <tr>
      <td><strong>Strict RTL Lint &amp; CI</strong></td>
      <td><code>verilator --lint-only -Wall</code>, <code>iverilog -g2005 -Wall</code>, <code>.github/workflows/v02_verify.yaml</code></td>
      <td>0 warnings, 0 errors across <code>v02/rtl/</code>, reused <code>src/</code>, and <code>v02/extensions/</code>.</td>
      <td><span class="badge b-pass">0 Warnings</span></td>
    </tr>
    <tr>
      <td><strong>Formal SAT Proofs</strong></td>
      <td><code>v02/verif/formal/run_formal_v02.py</code> (Yosys 0.33 MiniSAT)</td>
      <td>5/5 <code>read_verilog -formal</code> syntax pass; <strong>12/12 Q.E.D.</strong> (5.93M vars, 15.97M clauses, 0 CEXs).</td>
      <td><span class="badge b-pass">12/12 Q.E.D.</span></td>
    </tr>
    <tr>
      <td><strong>Differential Fuzzer</strong></td>
      <td><code>v02/verif/fuzz_v02_barrel.py</code> (Python golden model vs. RTL)</td>
      <td><strong>120/120 programs</strong> across 6 TDM wheels; 14,640 cycles, 322,080 signal checks, 91,744 OD checks (0 viol), 0 mismatches, 0 errata.</td>
      <td><span class="badge b-pass">120/120 Pass</span></td>
    </tr>
    <tr>
      <td><strong>Independent VCD Checkers</strong></td>
      <td><code>v02/verif/vcd_verify_v02.py</code> + <code>experiments/verif_factory/checkers/</code></td>
      <td><strong>5/5 pass, 0 violations</strong> on external pin VCDs (10BASE-T SFD+FCS, SPI0 power-on, I2C+OD <code>I6</code>, UART 0-jitter, SWD turnaround) + sigrok CSVs.</td>
      <td><span class="badge b-pass">5/5 Pass</span></td>
    </tr>
    <tr>
      <td><strong>Parallel RTL Mutation</strong></td>
      <td><code>v02/verif/mutate_v02.py --workers 4</code> (<code>WAVES=0</code>)</td>
      <td><strong>40/40 killed (100.0%)</strong>, 0 errors across <code>barrel_core</code> (16/16), <code>pin_fe</code> (12/12), <code>la_fuzzer</code> (12/12). Baseline <code>test_v02.py</code>: 14/40 (35.0%).</td>
      <td><span class="badge b-pass">40/40 Killed</span></td>
    </tr>
  </tbody>
</table>

<h3>Formal SAT Proofs Summary (12/12 Q.E.D.)</h3>
<table class="compact">
  <thead>
    <tr><th style="width:28%;">Proof Key</th><th style="width:20%;">Method</th><th style="width:52%;">Property Proven</th></tr>
  </thead>
  <tbody>
    <tr><td><code>proof1a_od_core_unbounded</code></td><td>Unbounded (all states)</td><td><code>od_mask == 4'hF</code> implies <code>lane_out_flat == 0</code> and <code>!(lane_oe_flat &amp; lane_out_flat)</code> in <code>barrel_core</code>.</td></tr>
    <tr><td><code>proof1b_od_pinfe_tcam_unbounded</code></td><td>Unbounded (all states)</td><td>OD-safe lanes and TCAM pulse/hold muxes imply <code>!(fe_uio_oe &amp; fe_uio_out)</code> in <code>pin_fe</code>.</td></tr>
    <tr><td><code>proof1c_od_combined_bmc8</code></td><td>BMC-8</td><td>Combined core + crossbar + TCAM OD safety under symbolic instructions and CSR writes.</td></tr>
    <tr><td><code>proof2_diff_manchester_v02_bmc36</code></td><td>BMC-36</td><td>10BASE-T TX <code>oe==2'b11</code> and <code>l1==~l0</code> on both phases over all 65,536 symbolic 16-bit payloads.</td></tr>
    <tr><td><code>proof3_tcam_clc_1cycle_latency</code></td><td>BMC-18</td><td>TCAM override/trap and Pin-CLC trap assert in 1 clock (16.7 ns) across symbolic TDM wheels.</td></tr>
    <tr><td><code>proof4a</code>–<code>proof4e</code> (5 proofs)</td><td>BMC-14 + 4× Unbounded</td><td>RLE LA flushes at <code>0x0FF</code> (8-ch) and <code>0xFFF</code> (4-ch), stops at SRAM addr 511, never writes after <code>la_full</code>.</td></tr>
    <tr><td><code>proof5_tdm_3slot_zero_hazard</code></td><td>BMC-14</td><td>On <code>[0,1,2]</code>, <code>if_killed_by_ex == 0</code> for all unconstrained 32-bit VLIW instructions.</td></tr>
    <tr><td><code>proof_clc_no_wrap</code></td><td>Unbounded (sustain 0..127)</td><td>Saturated <code>clc_scnt[0] == 7'h7F</code> remains <code>7'h7F</code> and never spuriously re-fires <code>clc_fire_r[0]</code>.</td></tr>
  </tbody>
</table>

<div class="cols">
  <div class="col-2">
    <div class="card">
      <h4>Erratum Found and Closed by Fuzzing</h4>
      <p>
        Earlier differential fuzzing caught a 7-bit wrap in <code>braavos_v02_pin_fe.v</code> (<code>clc_scnt[i] + 7'd1 >= clc_cfg[i][7:1]</code> wrapping at cycle 128 on steady-high inputs). Widening the compare to 8 bits eliminated all spurious re-triggers (<code>6,147 -> 6,144</code> fires, 0 errata), backed by <code>test_07_pin_clc_steady_high_no_wrap</code> and <code>proof_clc_no_wrap</code>.
      </p>
    </div>
  </div>
  <div class="col-2">
    <div class="card">
      <h4>Mutation Kill Attribution (26 Baseline Survivors)</h4>
      <p>
        Targeted regression <code>test_v02_mutkill.py</code> kills 25/26 baseline survivors; <code>fuzz_v02_barrel.py</code> independently kills 13 (and is the sole detector for <code>CORE_JNZ_X_INV</code>); formal SAT independently disproves 3/3 formally tagged survivors (<code>CORE_OD_DRIVE_HIGH</code>, <code>LA_MODE4CH_MAX</code>, <code>LA_FULL_NO_STOP</code>).
      </p>
    </div>
  </div>
</div>

<!-- ==================== PAGE 6: PHYSICAL READINESS & NEXT STEPS ==================== -->
<div class="page-break"></div>
<h2><span class="sec-num">6.</span> Multi-SRAM Physical Readiness &amp; Hardening Plan (<code>v02/docs/physical.md</code>)</h2>
<p>
  Because SG13CMOS5L provides a single-layer vertical Metal4 PDN (<code>PDN_VPITCH = 44.96 um</code>) over a <code>0.48 x 3.78 um</code> standard-cell grid, scaling from 1 SRAM in v0.1 to 4 SRAMs in v0.2 required auditing both floorplan lattice alignment and the v0.1 PDN scripts.
</p>

<div class="svg-wrap">
  <svg viewBox="0 0 740 164" width="100%" xmlns="http://www.w3.org/2000/svg" font-family="DejaVu Sans, Arial, sans-serif">
    <rect x="10" y="10" width="720" height="144" rx="4" fill="#F8FAFC" stroke="#0F172A" stroke-width="1.2"/>
    <text x="370" y="24" text-anchor="middle" font-size="8.0" font-weight="bold" fill="#0F172A">8×4 Die (1724.16 × 710.64 um) · Top-Edge Tiny Tapeout I/O Pins (118.66 um clearance below)</text>
    <line x1="16" y1="30" x2="724" y2="30" stroke="#94A3B8" stroke-dasharray="3,2"/>

    <!-- Left corridor SRAMs -->
    <rect x="20" y="38" width="110" height="44" rx="3" fill="#DBEAFE" stroke="#1D4ED8" stroke-width="1.2"/>
    <text x="75" y="55" text-anchor="middle" font-size="7.3" font-weight="bold" fill="#1E3A8A">SRAM #2 (HI16)</text>
    <text x="75" y="67" text-anchor="middle" font-size="6.7" fill="#334155">[3.36, 396.90] · N</text>
    <text x="75" y="77" text-anchor="middle" font-size="6.4" fill="#1D4ED8">Pins: BOTTOM</text>

    <rect x="20" y="104" width="110" height="44" rx="3" fill="#DBEAFE" stroke="#1D4ED8" stroke-width="1.2"/>
    <text x="75" y="121" text-anchor="middle" font-size="7.3" font-weight="bold" fill="#1E3A8A">SRAM #1 (LO16)</text>
    <text x="75" y="133" text-anchor="middle" font-size="6.7" fill="#334155">[3.36, 3.78] · FS</text>
    <text x="75" y="143" text-anchor="middle" font-size="6.4" fill="#1D4ED8">Pins: TOP</text>
    <text x="75" y="96" text-anchor="middle" font-size="6.7" fill="#475569">201.82 um bay</text>

    <!-- Central standard-cell sea -->
    <rect x="142" y="38" width="408" height="110" rx="4" fill="#FFFFFF" stroke="#64748B" stroke-dasharray="4,2"/>
    <text x="346" y="70" text-anchor="middle" font-size="9.0" font-weight="bold" fill="#0F172A">Central Standard-Cell Sea</text>
    <text x="346" y="86" text-anchor="middle" font-size="7.8" fill="#334155">1112.00 × 703.08 um (781.8k um² continuous core)</text>
    <text x="346" y="102" text-anchor="middle" font-size="7.3" fill="#475569">Corridor spacing = 10 × lcm(0.48, 44.96) = 1348.80 um (0.000 um site &amp; PDN error)</text>
    <text x="346" y="118" text-anchor="middle" font-size="7.2" fill="#065F46">4-SRAM macro area: 14.79% die · 3-SRAM fallback (drops SRAM #4): 11.09% die</text>

    <!-- Right corridor SRAMs -->
    <rect x="562" y="38" width="110" height="44" rx="3" fill="#FEF3C7" stroke="#D97706" stroke-width="1.2"/>
    <text x="617" y="55" text-anchor="middle" font-size="7.3" font-weight="bold" fill="#92400E">SRAM #4 (LA)</text>
    <text x="617" y="67" text-anchor="middle" font-size="6.7" fill="#334155">[1352.16, 396.90] · N</text>
    <text x="617" y="77" text-anchor="middle" font-size="6.4" fill="#92400E">Optional (4sram)</text>

    <rect x="562" y="104" width="110" height="44" rx="3" fill="#D1FAE5" stroke="#059669" stroke-width="1.2"/>
    <text x="617" y="121" text-anchor="middle" font-size="7.3" font-weight="bold" fill="#065F46">SRAM #3 (BE)</text>
    <text x="617" y="133" text-anchor="middle" font-size="6.7" fill="#334155">[1352.16, 3.78] · FS</text>
    <text x="617" y="143" text-anchor="middle" font-size="6.4" fill="#065F46">Pins: TOP</text>
    <text x="617" y="96" text-anchor="middle" font-size="6.7" fill="#475569">201.82 um bay</text>

    <text x="701" y="94" text-anchor="middle" font-size="6.5" fill="#64748B">132.3 um</text>
    <text x="701" y="104" text-anchor="middle" font-size="6.5" fill="#64748B">east</text>
  </svg>
  <div class="svg-caption">Figure 3: Dual-corridor 4-SRAM floorplan geometry (<code>v02/physical/config_4sram.json</code>, 9/9 validator checks pass). Exact scale SVGs live in <code>v02/physical/floorplan_{4,3}sram.svg</code>.</div>
</div>

<h3>Multi-SRAM PDN Audit Findings (<code>v02/physical/odb_stripes_v02.py</code>)</h3>
<ul>
  <li><strong>5 defects fixed in v0.1's <code>odb_stripes.py</code>:</strong> Pass-2 stacked-SRAM clobbering of Pass-1 stripes/vias, global <code>sram_cols</code> union masking misaligned-X shorts, rail-via placement and <code>tidy()</code> checking only the current macro bbox instead of all <code>sram_rects</code> (and missing coordinate deduplication), late orientation validation (<code>R0</code>/<code>MX</code>), and missing fail-fast corridor alignment check.</li>
  <li><strong>Additional fixes:</strong> Newline-delimited <code>CHECK_LEFS_LIST</code> in <code>librelane_plugin_sram_pdn_v02.py</code> / <code>irdrop_db_v02.tcl</code>, compact <code>LAYER Metal4;</code> handling in <code>irdrop_lef_v02.py</code>, and explicit 8-rule power connection logging in <code>pdn_cfg_v02.tcl</code>. Verified by 5/5 mock-OpenDB unit tests (<code>test_pdn_v02.py</code>).</li>
  <li><strong>Staging and log parsing:</strong> <code>v02/physical/stage_tapeout.py</code> builds a self-contained 25-file <code>ttihp27a</code> directory (<code>--mode 4sram</code> or <code>--mode 3sram</code>) and verifies clean <code>-Wall</code> compilation. <code>v02/physical/parse_librelane_summary.py</code> (3/3 unit tests) condenses any LibreLane run directory into &lt;=25 lines.</li>
</ul>

<h3>Immediate Action Plan to Tapeout (Dec 26 → Jan 18, 2027)</h3>
<table class="compact">
  <thead>
    <tr><th style="width:14%;">Step</th><th style="width:36%;">Action</th><th style="width:50%;">Exit Criterion / Fallback</th></tr>
  </thead>
  <tbody>
    <tr>
      <td><strong>1. Harden</strong></td>
      <td>Run <code>stage_tapeout.py --mode 4sram</code> and local LibreLane <code>ttihp27a</code> P&amp;R at 60 MHz.</td>
      <td>4 SRAMs grouped into 2 corridors; <code>irdrop.rpt</code> clean; 3-corner setup/hold WNS &gt;= 0.0 ns; DRC/LVS/antenna clean. If 4-SRAM routing overflows, re-stage <code>--mode 3sram</code>.</td>
    </tr>
    <tr>
      <td><strong>2. GL Sim</strong></td>
      <td>Run <code>make -C test GATES=yes</code> against post-P&amp;R <code>tt_um_lucasew0_braavos_v02.nl.v</code>.</td>
      <td>All core and protocol tests pass on the gate-level netlist with <code>sg13cmos5l_stdcell</code> + behavioral IHP SRAM models.</td>
    </tr>
    <tr>
      <td><strong>3. Precheck</strong></td>
      <td>Run Tiny Tapeout precheck and review <code>parse_librelane_summary.py</code> report.</td>
      <td>Precheck green by Jan 15 freeze. Optional: evaluate promoting <code>ext2</code>/<code>ext3</code> only if baseline v0.2 closes with comfortable utilization and timing margin.</td>
    </tr>
    <tr>
      <td><strong>4. Fallback</strong></td>
      <td>Keep <code>v0.1-bugfixes</code> maintained until v0.2 GL sim and precheck are green.</td>
      <td>Go/no-go gate before freeze: ship v0.2 if P&amp;R + GL sim close cleanly; otherwise harden and submit <code>v0.1-bugfixes</code>.</td>
    </tr>
  </tbody>
</table>

</body>
</html>
"""

out_pdf = Path(__file__).resolve().parents[1] / "docs" / "BRAAVOS_v0.2_Brief.pdf"
out_pdf.parent.mkdir(parents=True, exist_ok=True)
weasyprint.HTML(string=HTML).write_pdf(str(out_pdf))
print(f"Wrote {out_pdf} ({out_pdf.stat().st_size:,} bytes)")
