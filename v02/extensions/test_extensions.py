"""
Wave 4C — Next-Gen Silicon Extensions Lab: Cocotb Verification Suite

Tests all 4 standalone composable Verilog-2005 extensions:
  1. test_ext1_pin_glitch_filter : 60 MHz Majority-3 voter + 2..7-cycle symmetric deglitcher
                                   on live UART, I2C, Manchester & bypass turbo streams.
  2. test_ext2_thread_xbar_dma   : 1-cycle 4x4 thread doorbell crossbar + autonomous 64-word
                                   FIFO <-> real IHP SRAM burst DMA at peak 1.00 word/cycle.
  3. test_ext3_tcam_auto_fuzzer  : TCAM/CLC-triggered CAN CRC bit-flip + I2C mid-byte SCL
                                   clock stretch + simultaneous real v0.2 RLE LA capture.
  4. test_ext4_stream_codec_lut  : Zero-cycle rev16/rev8/nib-swap + IEEE 802.3 4B/5B <-> 5B/4B
                                   (all 16 nibbles + J/K/T/R/I/H/Q/S K-symbols) + custom 16x6 LUT
                                   + PRBS-7/15 1-bit & 8-bit scrambler/descrambler.
"""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, ReadOnly, Timer

# =============================================================================
# CSR Offsets (9-bit, from 0x8000)
# =============================================================================
# Real v0.2 RLE Logic Analyzer (from braavos_v02_defs.vh)
CSR_LA_CTRL   = 0x100
CSR_LA_STAT   = 0x101
CSR_LA_TRIG   = 0x102
CSR_LA_CYC_LO = 0x103
CSR_LA_CYC_HI = 0x104

# Extension 1
CSR_EXT1_BYPASS     = 0x110
CSR_EXT1_MAJ3_EN    = 0x111
CSR_EXT1_DEGL_EN    = 0x112
CSR_EXT1_THRESH0    = 0x113
CSR_EXT1_THRESH1    = 0x114
CSR_EXT1_THRESH2    = 0x115
CSR_EXT1_GLITCH_CNT = 0x116
CSR_EXT1_GLITCH_FLG = 0x117

# Extension 2
CSR_EXT2_XBAR_ROUTE   = 0x120
CSR_EXT2_XBAR_CTRL    = 0x121
CSR_EXT2_XBAR_STAT    = 0x122
CSR_EXT2_DMA_CTRL     = 0x123
CSR_EXT2_DMA_BASE     = 0x124
CSR_EXT2_DMA_LEN      = 0x125
CSR_EXT2_DMA_STAT     = 0x126
CSR_EXT2_DMA_CUR_ADDR = 0x127

# Extension 3
CSR_EXT3_CTRL      = 0x130
CSR_EXT3_TRIG_MASK = 0x131
CSR_EXT3_PIN_MASK  = 0x132
CSR_EXT3_DELAY     = 0x133
CSR_EXT3_WIDTH     = 0x134
CSR_EXT3_STAT      = 0x135
CSR_EXT3_TRIG_LOG  = 0x136

# Extension 4
CSR_EXT4_CODEC_DIN   = 0x140
CSR_EXT4_CODEC_REV16 = 0x141
CSR_EXT4_CODEC_REV8  = 0x142
CSR_EXT4_CODEC_NSWAP = 0x143
CSR_EXT4_CODEC_ENC5B = 0x144
CSR_EXT4_CODEC_DEC5B = 0x145
CSR_EXT4_CODEC_LUT_E = 0x146
CSR_EXT4_CODEC_LUT_D = 0x147
CSR_EXT4_LUT_WR      = 0x148
CSR_EXT4_SCRAM_CTRL  = 0x149
CSR_EXT4_SCRAM_SEED  = 0x14A
CSR_EXT4_SCRAM_DATA  = 0x14B
CSR_EXT4_SCRAM_STATE = 0x14C


# =============================================================================
# Testbench Helpers
# =============================================================================
def init_inputs(dut):
    dut.rst.value = 1
    dut.csr_we.value = 0
    dut.ca.value = 0
    dut.csr_wdata.value = 0

    dut.e1_uio_raw.value = 0xFF
    dut.e1_ui_raw.value = 0x1F

    dut.e2_t_evt_pulse.value = 0
    dut.e2_sram_gnt_en.value = 1
    dut.e2_host_sram_en.value = 0
    dut.e2_host_sram_we.value = 0
    dut.e2_host_sram_addr.value = 0
    dut.e2_host_sram_din.value = 0
    dut.e2_tb_tx_pop.value = 0
    dut.e2_tb_rx_push.value = 0
    dut.e2_tb_rx_wdata.value = 0

    dut.e3_tcam_hit_vec.value = 0
    dut.e3_clc_fire_vec.value = 0
    dut.e3_uio_obs_in.value = 0xFF
    dut.e3_fe_uio_out.value = 0xFF
    dut.e3_fe_uio_oe.value = 0x00
    dut.e3_host_la_en.value = 0
    dut.e3_host_la_we.value = 0
    dut.e3_host_la_addr.value = 0
    dut.e3_host_la_din.value = 0

    dut.e4_fast_sel.value = 0
    dut.e4_fast_op.value = 0
    dut.e4_fast_din.value = 0
    dut.e4_bt_scram_en.value = 0
    dut.e4_bt_scram_din.value = 0


async def reset_dut(dut):
    # 60 MHz clock (16.666 ns -> 16 ns in integer ps/ns sim)
    cocotb.start_soon(Clock(dut.clk, 16, unit="ns").start())
    init_inputs(dut)
    for _ in range(4):
        await RisingEdge(dut.clk)
    dut.rst.value = 0
    await RisingEdge(dut.clk)


async def csr_write(dut, addr, data):
    dut.ca.value = addr
    dut.csr_wdata.value = data & 0xFFFF
    dut.csr_we.value = 1
    await RisingEdge(dut.clk)
    dut.csr_we.value = 0


async def csr_read(dut, addr):
    dut.ca.value = addr
    dut.csr_we.value = 0
    await Timer(1, unit="ns")
    assert int(dut.csr_hit.value) == 1, f"CSR hit missing at 0x{addr:03x}"
    return int(dut.csr_rdata.value)


# =============================================================================
# TEST 1 — Extension 1: 60 MHz Majority-3 Oversampling Voter + Deglitcher
# =============================================================================
@cocotb.test()
async def test_ext1_pin_glitch_filter(dut):
    """Verify 0-cycle bypass + 100% rejection of 1-cycle & 2-cycle EMI spikes on
    live UART, I2C, and Manchester streams with exact deterministic latency."""
    await reset_dut(dut)

    # Pin assignments:
    #   uio[0]: UART RX         -> Majority-3 only (latency = 2 clks, rejects 1-clk spikes)
    #   uio[1]: I2C SCL         -> Majority-3 + Symmetric 3-clk deglitch (latency = 4 clks, rejects 1..2-clk spikes)
    #   uio[2]: I2C SDA         -> Majority-3 + Symmetric 3-clk deglitch (latency = 4 clks, rejects 1..2-clk spikes)
    #   uio[3]: Manchester RX   -> Symmetric 3-clk deglitch only (latency = 3 clks, rejects 1..2-clk spikes)
    #   uio[7]: 60 MHz Turbo    -> Bypass = 1 (latency = 0 clks!)
    #   ui[2] (pin 10): Aux RX  -> Symmetric 4-clk deglitch (rejects 1..3-clk spikes)

    # Verify reset default is bypass=0x1FFF (all transparent)
    assert await csr_read(dut, CSR_EXT1_BYPASS) == 0x1FFF

    # Configure per-pin bypass: pins 0,1,2,3 and 10 filtered; pin 7 (and others) bypassed
    bypass_mask = 0x1FFF & ~((1 << 0) | (1 << 1) | (1 << 2) | (1 << 3) | (1 << 10))
    maj3_mask   = (1 << 0) | (1 << 1) | (1 << 2)
    degl_mask   = (1 << 1) | (1 << 2) | (1 << 3) | (1 << 10)

    # Thresholds: pin0=2, pin1=3, pin2=3, pin3=3, pin4=2; pin10=4
    thresh0 = (2 << 0) | (3 << 3) | (3 << 6) | (3 << 9) | (2 << 12)
    thresh2 = (4 << 0)  # pin 10

    await csr_write(dut, CSR_EXT1_THRESH0, thresh0)
    await csr_write(dut, CSR_EXT1_THRESH2, thresh2)
    await csr_write(dut, CSR_EXT1_MAJ3_EN, maj3_mask)
    await csr_write(dut, CSR_EXT1_DEGL_EN, degl_mask)
    await csr_write(dut, CSR_EXT1_BYPASS, bypass_mask)
    await csr_write(dut, CSR_EXT1_GLITCH_CNT, 0)
    await csr_write(dut, CSR_EXT1_GLITCH_FLG, 0x1FFF)

    # 1. Verify zero-latency combinational bypass on uio[7]
    dut.e1_uio_raw.value = 0x7F  # uio[7] = 0
    await Timer(1, unit="ns")
    assert ((int(dut.e1_uio_filt.value) >> 7) & 1) == 0, "Bypass pin did not update in 0 cycles"
    dut.e1_uio_raw.value = 0xFF  # uio[7] = 1
    await Timer(1, unit="ns")
    assert ((int(dut.e1_uio_filt.value) >> 7) & 1) == 1, "Bypass pin did not update in 0 cycles"

    # Let filters settle at idle HIGH for 8 cycles
    dut.e1_uio_raw.value = 0xFF
    dut.e1_ui_raw.value = 0x1F
    for _ in range(8):
        await RisingEdge(dut.clk)

    # 2. Build clean reference waveforms (240 cycles) for UART, I2C, Manchester, Aux
    N_CYC = 240
    # UART 8N1 byte 0xA5 (LSB first: start=0, 1,0,1,0,0,1,0,1, stop=1), 16 clks/bit
    uart_bits = [1] + [0] + [(0xA5 >> b) & 1 for b in range(8)] + [1, 1, 1, 1, 1]
    clean_uart = [uart_bits[min(t // 16, len(uart_bits) - 1)] for t in range(N_CYC)]

    # I2C frame: START + 8-bit 0x5A (MSB first) + ACK(0) + STOP, SCL half-period = 10 clks
    clean_scl = [1] * N_CYC
    clean_sda = [1] * N_CYC
    # START at t=10 (SDA falls while SCL=1), SCL falls at t=20
    for t in range(10, 20):
        clean_sda[t] = 0
    i2c_bits = [(0x5A >> (7 - b)) & 1 for b in range(8)] + [0]  # 8 data + ACK=0
    t_cur = 20
    for bit in i2c_bits:
        for dt in range(20):
            if t_cur + dt < N_CYC:
                clean_scl[t_cur + dt] = 0 if dt < 10 else 1
                clean_sda[t_cur + dt] = bit
        t_cur += 20
    # STOP: SCL goes low then high while SDA rises 0->1
    for dt in range(10):
        clean_scl[t_cur + dt] = 0
        clean_sda[t_cur + dt] = 0
    for dt in range(10, 20):
        clean_scl[t_cur + dt] = 1
        clean_sda[t_cur + dt] = 0
    for t in range(t_cur + 20, N_CYC):
        clean_scl[t] = 1
        clean_sda[t] = 1

    # Manchester byte 0xC3 (MSB first, IEEE 802.3: 0 -> 10, 1 -> 01), 12 clks per half-bit
    manch_halves = [1]
    for b in range(7, -1, -1):
        bit = (0xC3 >> b) & 1
        manch_halves.extend([0, 1] if bit else [1, 0])
    manch_halves.extend([1, 1, 1, 1])
    clean_manch = [manch_halves[min(t // 12, len(manch_halves) - 1)] for t in range(N_CYC)]

    # Aux ui[2] clean square wave (period 40 clks)
    clean_aux = [1 if ((t // 20) % 2 == 0) else 0 for t in range(N_CYC)]

    # Inject heavy EMI noise spikes (away from real edges so latency check is exact!):
    noisy_uart  = list(clean_uart)
    noisy_scl   = list(clean_scl)
    noisy_sda   = list(clean_sda)
    noisy_manch = list(clean_manch)
    noisy_aux   = list(clean_aux)

    # 1-cycle spikes on UART (pin 0: maj3_en=1)
    for sp in [24, 40, 72, 104, 136, 168]:
        noisy_uart[sp] ^= 1

    # 1-cycle AND 2-cycle spikes on I2C SCL & SDA (pins 1 & 2: maj3 + degl3)
    for sp in [25, 65, 105, 145]:
        noisy_scl[sp] ^= 1
        noisy_sda[sp] ^= 1
    for sp in [45, 85, 125, 165]:
        noisy_scl[sp] ^= 1
        noisy_scl[sp + 1] ^= 1
        noisy_sda[sp] ^= 1
        noisy_sda[sp + 1] ^= 1

    # 1-cycle AND 2-cycle spikes on Manchester (pin 3: degl3)
    for sp in [18, 42, 66, 114]:
        noisy_manch[sp] ^= 1
    for sp in [30, 78, 102, 150]:
        noisy_manch[sp] ^= 1
        noisy_manch[sp + 1] ^= 1

    # 3-cycle spikes on Aux ui[2] (pin 10: degl4)
    for sp in [8, 48, 88, 128]:
        for d in range(3):
            noisy_aux[sp + d] ^= 1

    # Drive all noisy streams cycle-by-cycle and record filtered outputs
    obs_uart, obs_scl, obs_sda, obs_manch, obs_aux = [], [], [], [], []
    for t in range(N_CYC):
        uio_v = (
            (noisy_uart[t] << 0)
            | (noisy_scl[t] << 1)
            | (noisy_sda[t] << 2)
            | (noisy_manch[t] << 3)
            | (0xF0)
        )
        ui_v = (0x1B) | (noisy_aux[t] << 2)
        dut.e1_uio_raw.value = uio_v
        dut.e1_ui_raw.value = ui_v
        await RisingEdge(dut.clk)
        await Timer(1, unit="ns")
        f_uio = int(dut.e1_uio_filt.value)
        f_ui = int(dut.e1_ui_filt.value)
        obs_uart.append((f_uio >> 0) & 1)
        obs_scl.append((f_uio >> 1) & 1)
        obs_sda.append((f_uio >> 2) & 1)
        obs_manch.append((f_uio >> 3) & 1)
        obs_aux.append((f_ui >> 2) & 1)

    # Verify 100% spike rejection AND exact deterministic latency for EVERY stream!
    # Latencies after posedge sampling:
    #   maj3 only (pin 0):          exact 2 cycles
    #   maj3 + degl(3) (pins 1,2):  exact 4 cycles (1 maj3 + 3 degl)
    #   degl(3) only (pin 3):       exact 3 cycles
    #   degl(4) only (pin 10):      exact 4 cycles
    for t in range(10, N_CYC - 6):
        assert obs_uart[t + 1] == clean_uart[t], (
            f"UART mismatch at t={t}: got {obs_uart[t+1]} exp {clean_uart[t]}"
        )
        assert obs_scl[t + 3] == clean_scl[t], (
            f"I2C SCL mismatch at t={t}: got {obs_scl[t+3]} exp {clean_scl[t]}"
        )
        assert obs_sda[t + 3] == clean_sda[t], (
            f"I2C SDA mismatch at t={t}: got {obs_sda[t+3]} exp {clean_sda[t]}"
        )
        assert obs_manch[t + 2] == clean_manch[t], (
            f"Manchester mismatch at t={t}: got {obs_manch[t+2]} exp {clean_manch[t]}"
        )
        assert obs_aux[t + 3] == clean_aux[t], (
            f"Aux ui[2] mismatch at t={t}: got {obs_aux[t+3]} exp {clean_aux[t]}"
        )

    # Also decode actual UART byte, I2C byte, and Manchester byte from filtered waveforms!
    # UART start edge at t=16+1=17 -> sample mid-bit at 17 + 8 + 16*(b+1)
    uart_rx = 0
    for b in range(8):
        uart_rx |= obs_uart[17 + 8 + 16 * (b + 1)] << b
    assert uart_rx == 0xA5, f"UART decoded 0x{uart_rx:02x}, expected 0xA5"

    # I2C sample SDA on SCL rising edges
    i2c_samples = []
    for t in range(1, N_CYC):
        if obs_scl[t - 1] == 0 and obs_scl[t] == 1:
            i2c_samples.append(obs_sda[t])
    i2c_byte = 0
    for b in range(8):
        i2c_byte = (i2c_byte << 1) | i2c_samples[b]
    assert i2c_byte == 0x5A and i2c_samples[8] == 0, f"I2C decoded 0x{i2c_byte:02x} ack={i2c_samples[8]}"

    # Manchester decode mid-half-bit
    manch_rx = 0
    for b in range(8):
        h0 = obs_manch[2 + 12 + 24 * b + 6]
        h1 = obs_manch[2 + 12 + 24 * b + 18]
        assert h0 != h1, f"Manchester violation at bit {b}"
        manch_rx = (manch_rx << 1) | (1 if (h0 == 0 and h1 == 1) else 0)
    assert manch_rx == 0xC3, f"Manchester decoded 0x{manch_rx:02x}, expected 0xC3"

    # Check diagnostic glitch counter & per-pin sticky flags
    g_cnt = await csr_read(dut, CSR_EXT1_GLITCH_CNT)
    g_flg = await csr_read(dut, CSR_EXT1_GLITCH_FLG)
    assert g_cnt >= 20, f"Expected >=20 rejected glitches counted, got {g_cnt}"
    exp_flg = (1 << 0) | (1 << 1) | (1 << 2) | (1 << 3) | (1 << 10)
    assert (g_flg & exp_flg) == exp_flg, f"Missing sticky flags: got 0x{g_flg:04x}, exp 0x{exp_flg:04x}"

    # Verify W1C clear
    await csr_write(dut, CSR_EXT1_GLITCH_FLG, exp_flg)
    assert (await csr_read(dut, CSR_EXT1_GLITCH_FLG)) == 0
    cocotb.log.info(
        f"[EXT1 PASS] 0-clk bypass + UART(0xA5)/I2C(0x5A)/Manch(0xC3) 100% spike-free "
        f"({g_cnt} EMI transients rejected, deterministic latency verified)"
    )


# =============================================================================
# TEST 2 — Extension 2: 1-Cycle Thread Crossbar + Autonomous FIFO<->SRAM DMA
# =============================================================================
@cocotb.test()
async def test_ext2_thread_xbar_dma(dut):
    """Prove 1-cycle cross-thread wakeup/start/trap AND autonomous 64-word
    SRAM->TX and RX->SRAM burst DMA at peak 1.00 word/cycle throughput."""
    await reset_dut(dut)

    # -------------------------------------------------------------------------
    # Part A: 1-Cycle 4x4 Thread-to-Thread Event/Doorbell Crossbar
    # -------------------------------------------------------------------------
    # Route: Thread 0 triggers Thread 1 (WAKE), Thread 2 (START), Thread 3 (TRAP)
    #        Thread 2 triggers Thread 0 (WAKE + DMA kick)
    route = (0x4 << 0) | (0x1 << 4) | (0x1 << 8) | (0x1 << 12)
    # Actions: dest0=ACT_WAKE_DMA(3), dest1=ACT_WAKE(0), dest2=ACT_START(1), dest3=ACT_TRAP(2)
    actions = (3 << 0) | (0 << 2) | (1 << 4) | (2 << 6)
    await csr_write(dut, CSR_EXT2_XBAR_ROUTE, route)
    await csr_write(dut, CSR_EXT2_XBAR_CTRL, actions << 4)

    # Pulse Thread 0 event for 1 cycle -> measure EXACT 1-cycle arrival at targets!
    dut.e2_t_evt_pulse.value = 0b0001
    await RisingEdge(dut.clk)
    dut.e2_t_evt_pulse.value = 0
    await Timer(1, unit="ns")  # Immediately after 1st posedge = exact 1-cycle latency!

    assert int(dut.e2_t_wake.value)  == 0b0010, f"Expected t_wake=0010, got {int(dut.e2_t_wake.value):04b}"
    assert int(dut.e2_t_start.value) == 0b0100, f"Expected t_start=0100, got {int(dut.e2_t_start.value):04b}"
    assert int(dut.e2_t_trap.value)  == 0b1000, f"Expected t_trap=1000, got {int(dut.e2_t_trap.value):04b}"
    assert int(dut.e2_doorbell_pend.value) == 0b1110

    # Verify pulses auto-clear on the next cycle while sticky pending remains latched
    await RisingEdge(dut.clk)
    await Timer(1, unit="ns")
    assert int(dut.e2_t_wake.value) == 0
    assert int(dut.e2_t_start.value) == 0
    assert int(dut.e2_t_trap.value) == 0
    xstat = await csr_read(dut, CSR_EXT2_XBAR_STAT)
    assert (xstat & 0xF) == 0b1110
    # Clear sticky flags via W1C
    await csr_write(dut, CSR_EXT2_XBAR_STAT, 0x000F)
    assert ((await csr_read(dut, CSR_EXT2_XBAR_STAT)) & 0xF) == 0

    # -------------------------------------------------------------------------
    # Part B: Autonomous 64-Word SRAM -> TX FIFO Burst Triggered by Crossbar!
    # -------------------------------------------------------------------------
    # Preload 64 words into real IHP SRAM at base 0x040
    BASE_TX = 0x040
    N_WORDS = 64
    tx_pattern = [0xB000 + i * 0x11 for i in range(N_WORDS)]

    for i, word in enumerate(tx_pattern):
        dut.e2_host_sram_en.value = 1
        dut.e2_host_sram_we.value = 1
        dut.e2_host_sram_addr.value = BASE_TX + i
        dut.e2_host_sram_din.value = word
        await RisingEdge(dut.clk)
    dut.e2_host_sram_en.value = 0
    dut.e2_host_sram_we.value = 0
    await RisingEdge(dut.clk)

    # Configure DMA: DIR=0 (SRAM->TX), tid=0, sram_sel=0, wrap=0, xbar_trig_en=1, start=1 (arm)
    await csr_write(dut, CSR_EXT2_DMA_BASE, BASE_TX)
    await csr_write(dut, CSR_EXT2_DMA_LEN, N_WORDS)
    dma_ctrl_arm = (1 << 7) | (0 << 2) | (1 << 0)
    await csr_write(dut, CSR_EXT2_DMA_CTRL, dma_ctrl_arm)

    stat_armed = await csr_read(dut, CSR_EXT2_DMA_STAT)
    assert (stat_armed >> 13) & 1 == 1, "DMA should be armed waiting for crossbar doorbell"
    assert (stat_armed >> 15) & 1 == 0, "DMA should not be busy before doorbell"

    # Kick DMA autonomously via Thread 2 doorbell (ACT_WAKE_DMA -> dest 0)!
    dut.e2_t_evt_pulse.value = 0b0100
    await RisingEdge(dut.clk)
    dut.e2_t_evt_pulse.value = 0

    # Continuously drain real TX FIFO (1 word/cycle whenever non-empty) & time burst!
    rx_from_txfifo = []
    cyc_tx_burst = 0
    irq_seen = False
    for _ in range(120):
        await Timer(1, unit="ns")
        if int(dut.e2_dma_done_irq.value) == 1:
            irq_seen = True
        if int(dut.e2_tb_tx_empty.value) == 0:
            rx_from_txfifo.append(int(dut.e2_tb_tx_rdata.value))
            dut.e2_tb_tx_pop.value = 1
        else:
            dut.e2_tb_tx_pop.value = 0
        await RisingEdge(dut.clk)
        if not irq_seen:
            cyc_tx_burst += 1
        if len(rx_from_txfifo) == N_WORDS and irq_seen:
            break
    dut.e2_tb_tx_pop.value = 0

    assert rx_from_txfifo == tx_pattern, "SRAM->TX DMA data mismatch!"
    assert irq_seen, "DMA done IRQ did not pulse"
    dstat = await csr_read(dut, CSR_EXT2_DMA_STAT)
    assert (dstat & 0x3FF) == N_WORDS and ((dstat >> 14) & 1) == 1
    # 64 words with 1-cycle SRAM read latency should finish in <= 67 cycles (~1.00 word/clk!)
    assert cyc_tx_burst <= 67, f"SRAM->TX burst too slow: {cyc_tx_burst} cycles for 64 words"

    # -------------------------------------------------------------------------
    # Part C: Autonomous 64-Word RX FIFO -> SRAM Burst (Peak + Stall Stress!)
    # -------------------------------------------------------------------------
    BASE_RX = 0x100
    rx_pattern = [(0xCAFE ^ (i * 0x0103)) & 0xFFFF for i in range(N_WORDS)]

    # Pre-fill 4 words into RX FIFO before starting immediate burst so pipeline is full from cycle 0
    for i in range(4):
        dut.e2_tb_rx_push.value = 1
        dut.e2_tb_rx_wdata.value = rx_pattern[i]
        await RisingEdge(dut.clk)
    dut.e2_tb_rx_push.value = 0

    await csr_write(dut, CSR_EXT2_DMA_BASE, BASE_RX)
    await csr_write(dut, CSR_EXT2_DMA_LEN, N_WORDS)
    # DIR=1 (RX->SRAM), immediate start
    await csr_write(dut, CSR_EXT2_DMA_CTRL, (1 << 2) | (1 << 0))

    push_idx = 4
    cyc_rx_burst = 0
    irq_rx = False
    for _ in range(120):
        await Timer(1, unit="ns")
        if int(dut.e2_dma_done_irq.value) == 1:
            irq_rx = True
            break
        if push_idx < N_WORDS and int(dut.e2_tb_rx_full.value) == 0:
            dut.e2_tb_rx_push.value = 1
            dut.e2_tb_rx_wdata.value = rx_pattern[push_idx]
            push_idx += 1
        else:
            dut.e2_tb_rx_push.value = 0
        await RisingEdge(dut.clk)
        cyc_rx_burst += 1
    dut.e2_tb_rx_push.value = 0

    assert irq_rx, "RX->SRAM DMA done IRQ did not fire"
    assert cyc_rx_burst == 64, f"Expected exact 64 cycles (1.00 word/clk), got {cyc_rx_burst}"

    # Read back all 64 words from real IHP SRAM and verify bit-exact match
    for i, exp in enumerate(rx_pattern):
        dut.e2_host_sram_en.value = 1
        dut.e2_host_sram_we.value = 0
        dut.e2_host_sram_addr.value = BASE_RX + i
        await RisingEdge(dut.clk)
        await Timer(1, unit="ns")
        got = int(dut.e2_sram_dout.value)
        assert got == exp, f"RX->SRAM mismatch at [{i}]: got 0x{got:04x}, exp 0x{exp:04x}"
    dut.e2_host_sram_en.value = 0

    # Part D: Backpressure stress test (SRAM->TX with periodic FIFO full + sram_gnt stalls)
    await csr_write(dut, CSR_EXT2_DMA_BASE, BASE_RX)
    await csr_write(dut, CSR_EXT2_DMA_LEN, 32)
    await csr_write(dut, CSR_EXT2_DMA_CTRL, (0 << 2) | (1 << 0))

    stress_rx = []
    for cyc in range(250):
        # Inject alternating sram_gnt stalls and sporadic TX pops (forcing TX FIFO full!)
        dut.e2_sram_gnt_en.value = 0 if (cyc % 5 == 2) else 1
        await Timer(1, unit="ns")
        pop_now = (cyc % 3 == 0) and (int(dut.e2_tb_tx_empty.value) == 0)
        if pop_now:
            stress_rx.append(int(dut.e2_tb_tx_rdata.value))
            dut.e2_tb_tx_pop.value = 1
        else:
            dut.e2_tb_tx_pop.value = 0
        await RisingEdge(dut.clk)
        if len(stress_rx) == 32:
            break
    dut.e2_tb_tx_pop.value = 0
    dut.e2_sram_gnt_en.value = 1
    assert stress_rx == rx_pattern[:32], "Backpressure stress test lost/corrupted words!"

    cocotb.log.info(
        f"[EXT2 PASS] 1-cycle 4x4 XBAR (wake/start/trap/DMA-kick) + 64w SRAM->TX ({cyc_tx_burst} cyc) "
        f"+ 64w RX->SRAM ({cyc_rx_burst} cyc = 1.00 w/clk) + backpressure stress 100% lossless!"
    )


# =============================================================================
# TEST 3 — Extension 3: TCAM-Triggered Autonomous Protocol Compliance Fuzzer
# =============================================================================
@cocotb.test()
async def test_ext3_tcam_auto_fuzzer(dut):
    """Demonstrate:
      A) Automated CAN CRC bit-N corruption after TCAM SOF + simultaneous real RLE LA trace
      B) Automated I2C mid-byte SCL clock stretch after Pin-CLC ACK + simultaneous RLE LA trace
      C) Pulse-shorten + auto-rearm multi-shot campaign."""
    await reset_dut(dut)

    async def read_la_sram(n_words):
        words = []
        for a in range(n_words):
            dut.e3_host_la_en.value = 1
            dut.e3_host_la_we.value = 0
            dut.e3_host_la_addr.value = a
            await RisingEdge(dut.clk)
            await Timer(1, unit="ns")
            words.append(int(dut.e3_la_sram_dout.value))
        dut.e3_host_la_en.value = 0
        return words

    def decode_rle_8ch(words):
        samples = []
        for w in words:
            run = ((w >> 8) & 0xFF) + 1
            val = w & 0xFF
            samples.extend([val] * run)
        return samples

    # -------------------------------------------------------------------------
    # Scenario A: Automated CAN CRC Bit-N Corruption after TCAM SOF + RLE Capture
    # -------------------------------------------------------------------------
    # Arm real v0.2 RLE Logic Analyzer: 8-ch/8-bit, trig_en=1, trig_clc=1 (fires on e3_la_trig!)
    await csr_write(dut, CSR_LA_CTRL, (1 << 4) | (1 << 3) | (1 << 0))  # trig_clc|trig_en|arm

    # Configure Ext 3:
    #   trig_mask = bit 0 (TCAM Rule 0 = CAN SOF)
    #   pin_mask  = 0x01 (CAN TX on uio[0]), max_shots = 1
    #   delay     = 28 cycles (bit 7 = CRC bit N at 4 clks/bit!)
    #   width     = 4 cycles  (corrupt 1 full CAN bit time)
    #   mode      = FMODE_BITFLIP (0), la_trig_mode = LATRIG_ON_COND (1), arm = 1
    await csr_write(dut, CSR_EXT3_TRIG_MASK, 1 << 0)
    await csr_write(dut, CSR_EXT3_PIN_MASK, (1 << 8) | 0x01)
    await csr_write(dut, CSR_EXT3_DELAY, 28)
    await csr_write(dut, CSR_EXT3_WIDTH, 4)
    await csr_write(dut, CSR_EXT3_CTRL, (1 << 7) | (0 << 4) | (1 << 0))

    # Simulate CAN frame on uio[0] (fe_uio_oe[0]=1, 4 cycles per bit):
    # Bits 0..11: SOF(0), 1, 0, 1, 1, 0, 0, CRC_N(1), 0, 1, 1, 1
    can_bits = [0, 1, 0, 1, 1, 0, 0, 1, 0, 1, 1, 1]
    dut.e3_fe_uio_oe.value = 0x01
    dut.e3_uio_obs_in.value = 0xFF  # Victim recessive until error frame

    corrupted_cycles = []
    la_trig_cycle = None
    for cyc in range(len(can_bits) * 4 + 12):
        bit_val = can_bits[cyc // 4] if (cyc // 4) < len(can_bits) else 1
        dut.e3_fe_uio_out.value = 0xFE | bit_val
        # Victim drives CAN Error Flag (dominant 0 on uio[4]) 4 cycles after CRC corruption
        if cyc >= 36 and cyc < 48:
            dut.e3_uio_obs_in.value = 0xEF  # bit 4 = 0 (victim CAN error flag!)
        else:
            dut.e3_uio_obs_in.value = 0xFF
        # Pulse TCAM Rule 0 (CAN SOF detected) on cycle 0
        dut.e3_tcam_hit_vec.value = 0b000001 if cyc == 0 else 0

        await RisingEdge(dut.clk)
        await Timer(1, unit="ns")
        if int(dut.e3_la_trig.value) == 1:
            la_trig_cycle = cyc
        out0 = int(dut.e3_top_uio_out.value) & 1
        if int(dut.e3_fuzz_active.value) == 1:
            corrupted_cycles.append((cyc, bit_val, out0))
            assert out0 == (bit_val ^ 1), f"CAN bit-flip failed at cyc={cyc}"
        else:
            assert out0 == bit_val, f"Unexpected glitch at cyc={cyc}"

    # Stop LA and verify captured RLE trace from real SRAM #4!
    await csr_write(dut, CSR_LA_CTRL, 1 << 1)  # stop
    await RisingEdge(dut.clk)

    assert la_trig_cycle == 0, f"LA trigger should fire immediately on SOF, got cyc={la_trig_cycle}"
    assert len(corrupted_cycles) == 4, f"Expected exact 4 corrupted cycles, got {len(corrupted_cycles)}"
    assert [c[0] for c in corrupted_cycles] == [28, 29, 30, 31], (
        f"Expected fault at cycles [28..31] (exact delay=28 after cyc 0), got {[c[0] for c in corrupted_cycles]}"
    )

    la_stat = await csr_read(dut, CSR_LA_STAT)
    la_wptr = la_stat & 0x3FF
    assert la_wptr >= 4, f"Expected RLE LA capture words, got {la_wptr}"
    rle_words = await read_la_sram(la_wptr)
    trace = decode_rle_8ch(rle_words)
    # Bit 7 in trace = fuzz_active, Bit 4 = victim CAN error flag (0 when active), Bit 0 = corrupted CAN TX
    fuzz_samples = [i for i, v in enumerate(trace) if (v >> 7) & 1]
    err_flag_samples = [i for i, v in enumerate(trace) if ((v >> 4) & 1) == 0]
    assert len(fuzz_samples) == 4, f"RLE trace should contain exact 4 fault cycles, got {len(fuzz_samples)}"
    assert len(err_flag_samples) >= 8, f"RLE trace should capture victim CAN error flag, got {len(err_flag_samples)}"

    # -------------------------------------------------------------------------
    # Scenario B: Automated I2C Mid-Byte SCL Clock Stretch (stretch_sync=1)
    # -------------------------------------------------------------------------
    # Re-arm real RLE LA triggered on fault start (LATRIG_ON_FAULT = 2)
    await csr_write(dut, CSR_LA_CTRL, (1 << 4) | (1 << 3) | (1 << 0))

    # Configure Ext 3:
    #   trig_mask = bit 7 (Pin-CLC 1 = I2C Address ACK detected)
    #   pin_mask  = 0x02 (SCL on uio[1])
    #   delay     = 10 cycles (lands during SCL HIGH -> stretch_sync MUST wait for SCL LOW!)
    #   width     = 20 cycles (hold SCL LOW for 20 cycles, then release to Hi-Z)
    #   mode      = FMODE_CLK_STRETCH (3), stretch_sync = 1, la_trig_mode = LATRIG_ON_FAULT (2)
    await csr_write(dut, CSR_EXT3_TRIG_MASK, 1 << 7)
    await csr_write(dut, CSR_EXT3_PIN_MASK, (1 << 8) | 0x02)
    await csr_write(dut, CSR_EXT3_DELAY, 10)
    await csr_write(dut, CSR_EXT3_WIDTH, 20)
    ctrl_i2c = (1 << 11) | (2 << 7) | (3 << 4) | (1 << 0)
    await csr_write(dut, CSR_EXT3_CTRL, ctrl_i2c)

    dut.e3_fe_uio_oe.value = 0x00  # Open-drain idle (Hi-Z)
    dut.e3_fe_uio_out.value = 0x00

    stretch_cycles = []
    for cyc in range(60):
        # Master I2C SCL clock: 8 clks HIGH, 8 clks LOW (cycles 0..7=1, 8..15=0, 16..23=1, ...)
        # At cyc=0 pulse CLC1 -> delay=10 expires at cyc=11 (when SCL=0!)
        # Let's make SCL=1 at cyc=8..15 so delay expires DURING SCL=1 and proves stretch_sync waits until cyc=16!
        scl_master = 0 if ((cyc // 8) % 2 == 0) else 1
        dut.e3_uio_obs_in.value = 0xFD | (scl_master << 1)
        dut.e3_clc_fire_vec.value = 0b0010 if cyc == 0 else 0

        await RisingEdge(dut.clk)
        await Timer(1, unit="ns")
        oe1  = (int(dut.e3_top_uio_oe.value) >> 1) & 1
        out1 = (int(dut.e3_top_uio_out.value) >> 1) & 1
        if int(dut.e3_fuzz_active.value) == 1:
            stretch_cycles.append((cyc, scl_master, oe1, out1))
            assert oe1 == 1 and out1 == 0, "CLK_STRETCH must pull SCL low (out=0, oe=1)"
        else:
            assert oe1 == 0, "SCL must stay Hi-Z outside stretch window"

    await csr_write(dut, CSR_LA_CTRL, 1 << 1)
    await RisingEdge(dut.clk)

    assert len(stretch_cycles) == 20, f"Expected 20-cycle SCL stretch, got {len(stretch_cycles)}"
    # Verify stretch_sync waited until SCL went LOW at cyc=16 (never glitched SCL=1 at cyc=11..15!)
    assert stretch_cycles[0][0] == 16 and stretch_cycles[0][1] == 0, (
        f"stretch_sync failed to wait for SCL=0: started at {stretch_cycles[0]}"
    )
    assert (await csr_read(dut, CSR_EXT3_TRIG_LOG)) == (1 << 7)

    la_wptr2 = (await csr_read(dut, CSR_LA_STAT)) & 0x3FF
    assert la_wptr2 >= 2, "RLE LA did not capture I2C clock-stretch event"

    # -------------------------------------------------------------------------
    # Scenario C: Pulse-Shorten + Auto-Rearm 2-Shot Campaign
    # -------------------------------------------------------------------------
    await csr_write(dut, CSR_EXT3_TRIG_MASK, 1 << 2)         # TCAM Rule 2
    await csr_write(dut, CSR_EXT3_PIN_MASK, (2 << 8) | 0x04) # max_shots=2, pin uio[2]
    await csr_write(dut, CSR_EXT3_DELAY, 3)
    await csr_write(dut, CSR_EXT3_WIDTH, (2 << 8) | 3)       # holdoff=2, width=3
    # FMODE_PULSE_SHORTEN (4), idle_pol=0, auto_rearm=1, arm=1
    await csr_write(dut, CSR_EXT3_CTRL, (4 << 4) | (0 << 3) | (1 << 2) | (1 << 0))

    dut.e3_fe_uio_oe.value = 0x04
    dut.e3_fe_uio_out.value = 0x04  # Long HIGH pulse on uio[2]
    short_hits = 0
    for cyc in range(30):
        dut.e3_tcam_hit_vec.value = (1 << 2) if cyc in (0, 12, 22) else 0
        await RisingEdge(dut.clk)
        await Timer(1, unit="ns")
        if int(dut.e3_fuzz_active.value) == 1:
            assert ((int(dut.e3_top_uio_out.value) >> 2) & 1) == 0, "PULSE_SHORTEN must force idle_pol=0"
            short_hits += 1

    fstat = await csr_read(dut, CSR_EXT3_STAT)
    assert (fstat & 0xFF) == 2, f"Expected exact 2 shots fired (3rd ignored), got {fstat & 0xFF}"
    assert short_hits == 6, f"Expected 2 shots x 3 cycles = 6 active cycles, got {short_hits}"

    cocotb.log.info(
        f"[EXT3 PASS] CAN CRC bit-N flip (4 cyc, RLE={la_wptr}w + victim err captured) + "
        f"I2C SCL sync stretch (20 cyc, RLE={la_wptr2}w) + 2-shot auto-rearm pulse-shorten!"
    )


# =============================================================================
# TEST 4 — Extension 4: Zero-Cycle Bit-Reverser + 4B/5B Codec / LUT / Scrambler
# =============================================================================
@cocotb.test()
async def test_ext4_stream_codec_lut(dut):
    """Prove zero-cycle bit-reversal, full IEEE 802.3 4B/5B <-> 5B/4B round-trip
    (all 16 nibbles + J/K/T/R/I/H/Q/S), custom 16x6 LUT, and PRBS-7/15 scrambler."""
    await reset_dut(dut)

    # 1. Zero-cycle Bit-Reversal (16b, dual 8b, nibble swap, byte swap)
    # Test via BOTH direct Bit-Thread fast port (0-cycle!) AND Byte-Engine CSRs!
    test_words = [0xA53C, 0x0001, 0x8000, 0x1234, 0xDEAD, 0xF00F]
    for w in test_words:
        exp_rev16 = int(f"{w:016b}"[::-1], 2)
        exp_rev8  = (int(f"{(w >> 8) & 0xFF:08b}"[::-1], 2) << 8) | int(f"{w & 0xFF:08b}"[::-1], 2)
        exp_nswap = (((w >> 8) & 0xF) << 12) | (((w >> 12) & 0xF) << 8) | ((w & 0xF) << 4) | ((w >> 4) & 0xF)
        exp_bswap = ((w & 0xFF) << 8) | ((w >> 8) & 0xFF)

        # Direct zero-cycle Bit-Thread fast port
        dut.e4_fast_sel.value = 1
        for op, exp in [(0, exp_rev16), (1, exp_rev8), (2, exp_nswap), (7, exp_bswap)]:
            dut.e4_fast_op.value = op
            dut.e4_fast_din.value = w
            await Timer(1, unit="ns")
            assert int(dut.e4_fast_dout.value) == exp, f"Fast op={op} in=0x{w:04x}: got 0x{int(dut.e4_fast_dout.value):04x} exp 0x{exp:04x}"

        # Byte-Engine CSR port
        dut.e4_fast_sel.value = 0
        await csr_write(dut, CSR_EXT4_CODEC_DIN, w)
        assert await csr_read(dut, CSR_EXT4_CODEC_REV16) == exp_rev16
        assert await csr_read(dut, CSR_EXT4_CODEC_REV8)  == exp_rev8
        assert await csr_read(dut, CSR_EXT4_CODEC_NSWAP) == exp_nswap

    # 2. Exhaustive Round-Trip IEEE 802.3 4B/5B Encode -> 5B/4B Decode (all 256 byte pairs!)
    IEEE_4B5B = [
        0x1E, 0x09, 0x14, 0x15, 0x0A, 0x0B, 0x0E, 0x0F,
        0x12, 0x13, 0x16, 0x17, 0x1A, 0x1B, 0x1C, 0x1D,
    ]
    dut.e4_fast_sel.value = 1
    for byte_val in range(256):
        lo = byte_val & 0xF
        hi = (byte_val >> 4) & 0xF
        exp_10b = (IEEE_4B5B[hi] << 5) | IEEE_4B5B[lo]

        # Encode via fast zero-cycle port
        dut.e4_fast_op.value = 3  # ENC_4B5B
        dut.e4_fast_din.value = byte_val
        await Timer(1, unit="ns")
        enc = int(dut.e4_fast_dout.value)
        assert enc == exp_10b, f"4B/5B enc mismatch for 0x{byte_val:02x}: got 0x{enc:03x} exp 0x{exp_10b:03x}"

        # Decode round-trip via fast zero-cycle port
        dut.e4_fast_op.value = 4  # DEC_5B4B
        dut.e4_fast_din.value = enc
        await Timer(1, unit="ns")
        dec = int(dut.e4_fast_dout.value)
        assert (dec & 0xFF) == byte_val, f"5B/4B round-trip mismatch: got 0x{dec & 0xFF:02x} exp 0x{byte_val:02x}"
        assert ((dec >> 12) & 0xF) == 0, f"Unexpected K/err flags on data 0x{byte_val:02x}: 0x{dec:04x}"

    # Verify all 8 Special K-Symbols (J, K, T, R, I, H, Q, S) + dual-K pairs (/J/K/ SSD, /T/R/ ESD)
    KSYM_EXP = {
        0: 0x18,  # J (SSD1)
        1: 0x11,  # K (SSD2)
        2: 0x0D,  # T (ESD1)
        3: 0x07,  # R (ESD2)
        4: 0x1F,  # I (Idle)
        5: 0x04,  # H (Halt)
        6: 0x00,  # Q (Quiet)
        7: 0x19,  # S (Set)
    }
    dut.e4_fast_sel.value = 0
    for kcode, exp_sym in KSYM_EXP.items():
        await csr_write(dut, CSR_EXT4_CODEC_DIN, (1 << 8) | kcode)
        enc_k = await csr_read(dut, CSR_EXT4_CODEC_ENC5B)
        assert (enc_k & 0x1F) == exp_sym, f"K-sym {kcode}: got 0x{enc_k & 0x1F:02x} exp 0x{exp_sym:02x}"

        # Decode back via CSR
        await csr_write(dut, CSR_EXT4_CODEC_DIN, (exp_sym << 5) | exp_sym)
        dec_k = await csr_read(dut, CSR_EXT4_CODEC_DEC5B)
        assert (dec_k & 0xF) == kcode and ((dec_k >> 4) & 0xF) == kcode
        assert ((dec_k >> 12) & 0xF) == 0b0101, f"Expected is_k_hi=1,is_k_lo=1,err=0; got 0x{dec_k:04x}"

    # Dual-K /J/K/ SSD pair (din[9]=1, din[8]=1, hi=K(1), lo=J(0))
    dut.e4_fast_sel.value = 1
    dut.e4_fast_op.value = 3
    dut.e4_fast_din.value = (1 << 9) | (1 << 8) | (1 << 4) | 0
    await Timer(1, unit="ns")
    assert int(dut.e4_fast_dout.value) == ((0x11 << 5) | 0x18)

    # Verify all 8 invalid 5B patterns raise err=1
    valid_5b = set(IEEE_4B5B) | set(KSYM_EXP.values())
    invalid_5b = [s for s in range(32) if s not in valid_5b]
    assert len(invalid_5b) == 8
    for bad in invalid_5b:
        dut.e4_fast_op.value = 4
        dut.e4_fast_din.value = (bad << 5) | bad
        await Timer(1, unit="ns")
        dec_bad = int(dut.e4_fast_dout.value)
        assert ((dec_bad >> 15) & 1) == 1 and ((dec_bad >> 13) & 1) == 1, f"Invalid 5B 0x{bad:02x} not flagged"

    dut.e4_fast_sel.value = 0
    # 3. Custom User-Loaded 16x6-bit Symbol-Mapping LUT (DC-balanced 4B/6B table)
    # 16 unique 6-bit words with exactly three 1s and three 0s (popcount=3!)
    custom_4b6b = [v for v in range(64) if bin(v).count("1") == 3][:16]
    for idx, val in enumerate(custom_4b6b):
        await csr_write(dut, CSR_EXT4_LUT_WR, (idx << 6) | val)

    for idx, val in enumerate(custom_4b6b):
        hi_idx = (idx + 7) & 0xF
        await csr_write(dut, CSR_EXT4_CODEC_DIN, (hi_idx << 4) | idx)
        lut_e = await csr_read(dut, CSR_EXT4_CODEC_LUT_E)
        exp_e = (custom_4b6b[hi_idx] << 6) | val
        assert lut_e == exp_e, f"LUT_E mismatch for ({hi_idx},{idx}): got 0x{lut_e:03x} exp 0x{exp_e:03x}"

        # Reverse 6-bit LUT decode
        await csr_write(dut, CSR_EXT4_CODEC_DIN, val)
        lut_d = await csr_read(dut, CSR_EXT4_CODEC_LUT_D)
        assert lut_d == ((1 << 4) | idx), f"LUT_D mismatch for val 0x{val:02x}: got 0x{lut_d:02x}"

    # Verify unmapped 6-bit code returns hit=0
    await csr_write(dut, CSR_EXT4_CODEC_DIN, 0x3F)  # popcount=6, not in table
    assert ((await csr_read(dut, CSR_EXT4_CODEC_LUT_D)) >> 4) == 0

    # 4. PRBS-7 & PRBS-15 Scrambler / Descrambler (1-bit Bit-Thread + 8-bit Byte-Engine)
    def py_scram_bits(bits, seed, prbs15=False, self_sync=False, descram=False):
        lfsr = seed & 0x7FFF
        out = []
        for b in bits:
            prbs = (((lfsr >> 14) ^ (lfsr >> 13)) if prbs15 else ((lfsr >> 6) ^ (lfsr >> 5))) & 1
            o = b ^ prbs
            fb = (b if descram else o) if self_sync else prbs
            lfsr = ((lfsr << 1) | fb) & 0x7FFF
            out.append(o)
        return out, lfsr

    # 4a. PRBS-15 Additive 8-bit parallel Byte-Engine scramble -> descramble round-trip
    seed15 = 0x5A3C
    payload = [0xDE, 0xAD, 0xBE, 0xEF, 0x12, 0x34, 0x56, 0x78]
    await csr_write(dut, CSR_EXT4_SCRAM_SEED, (1 << 15) | seed15)
    await csr_write(dut, CSR_EXT4_SCRAM_CTRL, (1 << 3) | (1 << 0))  # load_seed, prbs15=1, additive

    scrambled = []
    for b in payload:
        await csr_write(dut, CSR_EXT4_SCRAM_DATA, b)
        scrambled.append((await csr_read(dut, CSR_EXT4_SCRAM_DATA)) & 0xFF)

    # Check against golden Python PRBS-15
    in_bits = [(b >> bit) & 1 for b in payload for bit in range(7, -1, -1)]
    exp_bits, exp_lfsr = py_scram_bits(in_bits, seed15, prbs15=True)
    got_bits = [(b >> bit) & 1 for b in scrambled for bit in range(7, -1, -1)]
    assert got_bits == exp_bits, "PRBS-15 8-bit parallel output mismatch!"
    assert (await csr_read(dut, CSR_EXT4_SCRAM_STATE)) == exp_lfsr

    # Descramble via 1-bit Bit-Thread streaming port from same seed -> recover exact payload!
    await csr_write(dut, CSR_EXT4_SCRAM_CTRL, (1 << 3) | (1 << 0))  # reload seed
    rec_bits = []
    for bit in got_bits:
        dut.e4_bt_scram_din.value = bit
        dut.e4_bt_scram_en.value = 1
        await Timer(1, unit="ns")
        rec_bits.append(int(dut.e4_bt_scram_dout.value))
        await RisingEdge(dut.clk)
    dut.e4_bt_scram_en.value = 0
    assert rec_bits == in_bits, "PRBS-15 1-bit Bit-Thread descramble failed!"

    # 4b. PRBS-7 Self-Synchronizing Scrambler -> Descrambler (with MISMATCHED RX seed!)
    await csr_write(dut, CSR_EXT4_SCRAM_SEED, (1 << 15) | 0x0055)
    await csr_write(dut, CSR_EXT4_SCRAM_CTRL, (1 << 3) | (1 << 1))  # prbs7, self_sync=1, descram=0
    ss_payload = [0x00, 0xA5, 0x3C, 0xF0, 0x99]  # Byte 0 locks 7-bit LFSR; bytes 1..4 recover 100%!
    ss_wire = []
    for b in ss_payload:
        await csr_write(dut, CSR_EXT4_SCRAM_DATA, b)
        ss_wire.append((await csr_read(dut, CSR_EXT4_SCRAM_DATA)) & 0xFF)

    # Descramble with completely DIFFERENT seed 0x002A!
    await csr_write(dut, CSR_EXT4_SCRAM_SEED, (1 << 15) | 0x002A)
    await csr_write(dut, CSR_EXT4_SCRAM_CTRL, (1 << 3) | (1 << 2) | (1 << 1))  # self_sync=1, descram=1
    ss_dec = []
    for b in ss_wire:
        await csr_write(dut, CSR_EXT4_SCRAM_DATA, b)
        ss_dec.append((await csr_read(dut, CSR_EXT4_SCRAM_DATA)) & 0xFF)
    assert ss_dec[1:] == ss_payload[1:], f"Self-sync PRBS-7 failed to lock: got {ss_dec} vs {ss_payload}"

    cocotb.log.info(
        "[EXT4 PASS] 0-cycle rev16/rev8/nswap + 256/256 4B/5B<->5B/4B + 8 K-syms + 8 bad-syms + "
        "custom 16x6 4B/6B LUT (fwd+rev) + PRBS-7/15 1-bit & 8-bit scrambler/descrambler!"
    )
