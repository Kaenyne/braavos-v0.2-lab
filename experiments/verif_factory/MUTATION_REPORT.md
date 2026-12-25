# BRAAVOS RTL Mutation-Testing Report

- **Target RTL:** `/home/antigravity/worktrees/track3-verif-factory/src`
- **Test Suite:** `/home/antigravity/worktrees/track3-verif-factory/test/test.py` (baseline: all 8/8 baseline tests passed)
- **Total Mutants:** **36**
- **Killed:** **20** (18 assertion fail, 2 timeout)
- **Survived:** **16**
- **Errors:** **0**
- **Overall Mutation Score:** **`55.56%`** (`20 / 36`)

- **Wall-Clock Runtime:** 120.41s (4 parallel workers)

## Per-Module Mutation Score

| Module | Total | Killed | Survived | Error | Mutation Score |
|---|---:|---:|---:|---:|---:|
| `braavos_bit_engine.v` | 16 | 9 | 7 | 0 | **56.2%** |
| `braavos_crc.v` | 6 | 5 | 1 | 0 | **83.3%** |
| `braavos_fifo.v` | 6 | 4 | 2 | 0 | **66.7%** |
| `braavos_byte_engine.v` | 8 | 2 | 6 | 0 | **25.0%** |

## Per-Category Mutation Score

| Category | Total | Killed | Survived | Mutation Score |
|---|---:|---:|---:|---:|
| `open_drain_safety` | 3 | 2 | 1 | **66.7%** |
| `alu_branch_flip` | 6 | 5 | 1 | **83.3%** |
| `bit_stuffing_coder` | 4 | 0 | 4 | **0.0%** |
| `reflex_match` | 2 | 1 | 1 | **50.0%** |
| `reset_logic` | 2 | 2 | 0 | **100.0%** |
| `crc_feedback_tap` | 6 | 5 | 1 | **83.3%** |
| `fifo_guards` | 5 | 3 | 2 | **60.0%** |
| `byte_engine_alu_branch` | 8 | 2 | 6 | **25.0%** |

## Verification Blind Spots (All SURVIVED Mutants)

| Mutant ID | Module | Category | Injected Fault (Uncaught by `test/test.py`) |
|---|---|---|---|
| `BE_TX_STUFF_OFF` | `braavos_bit_engine.v` | `bit_stuffing_coder` | Disable TX bit-stuffing detector (is_stuff forced 0) |
| `BE_NRZI_TX_POL` | `braavos_bit_engine.v` | `bit_stuffing_coder` | Invert TX NRZI polarity (toggle on 1 instead of 0) |
| `BE_MAN_RX_ERR` | `braavos_bit_engine.v` | `bit_stuffing_coder` | Invert Manchester RX mid-bit violation check (== -> !=) |
| `BE_DPLL_DISABLE` | `braavos_bit_engine.v` | `bit_stuffing_coder` | Disable DPLL edge divider reload (keep only explicit WAIT resync) |
| `BE_REFLEX_IGN_CNT` | `braavos_bit_engine.v` | `reflex_match` | Ignore bit-count match qualifier in reflex table |
| `BE_COLL_DISABLE` | `braavos_bit_engine.v` | `open_drain_safety` | Disable open-drain bus arbitration collision detection |
| `BE_SS_TOGGLE_NOP` | `braavos_bit_engine.v` | `alu_branch_flip` | Break side-set toggle (~lane_val -> lane_val) |
| `CRC_TAP_INIT_OFF` | `braavos_crc.v` | `crc_feedback_tap` | Disable hardware crcinit strobe reload |
| `FIFO_NO_OVF_GUARD` | `braavos_fifo.v` | `fifo_guards` | Remove FIFO full overflow guard on push (cnt != 4 removed) |
| `FIFO_NO_UDF_GUARD` | `braavos_fifo.v` | `fifo_guards` | Remove FIFO empty underflow guard on pop (cnt != 0 removed) |
| `BYTE_SUB_TO_ADD` | `braavos_byte_engine.v` | `byte_engine_alu_branch` | Flip register SUB to ADD |
| `BYTE_BR_EQ_INV` | `braavos_byte_engine.v` | `byte_engine_alu_branch` | Invert BEQ branch condition (fz -> ~fz) |
| `BYTE_BR_CARRY_INV` | `braavos_byte_engine.v` | `byte_engine_alu_branch` | Invert BC (carry) branch condition (fc -> ~fc) |
| `BYTE_FLAG_Z_INV` | `braavos_byte_engine.v` | `byte_engine_alu_branch` | Invert zero flag computation (== 0 -> != 0) |
| `BYTE_R0_NOT_ZERO` | `braavos_byte_engine.v` | `byte_engine_alu_branch` | Break r0 hardwired-zero read mux on vs |
| `BYTE_HALT_DISABLE` | `braavos_byte_engine.v` | `byte_engine_alu_branch` | Disable byte-engine HALT instruction |

## Full Mutant Matrix

| Mutant ID | Module | Category | Status | Mode | Time (s) | Detail |
|---|---|---|---|---|---:|---|
| `BE_OD_OE_POL` | `braavos_bit_engine.v` | `open_drain_safety` | **KILLED** | ASSERT_FAIL | 11.0 | failed 1/8: test_i2c_target_reflex_ack |
| `BE_OD_DRIVE_HIGH` | `braavos_bit_engine.v` | `open_drain_safety` | **KILLED** | ASSERT_FAIL | 10.9 | failed 1/8: test_i2c_target_reflex_ack |
| `BE_JMP_X_ZERO` | `braavos_bit_engine.v` | `alu_branch_flip` | **KILLED** | TIMEOUT | 35.1 | timed out after 35s (infinite hang / deadlock) |
| `BE_JMP_INV_XOR` | `braavos_bit_engine.v` | `alu_branch_flip` | **KILLED** | ASSERT_FAIL | 11.5 | failed 1/8: test_i2c_target_reflex_ack |
| `BE_WRAP_DISABLE` | `braavos_bit_engine.v` | `alu_branch_flip` | **KILLED** | TIMEOUT | 35.1 | timed out after 35s (infinite hang / deadlock) |
| `BE_DIV_TICK_OFF1` | `braavos_bit_engine.v` | `alu_branch_flip` | **KILLED** | ASSERT_FAIL | 11.3 | failed 3/8: test_uart_loopback, test_dual_plane_echo, test_crc_read_after_last_bit |
| `BE_TX_STUFF_OFF` | `braavos_bit_engine.v` | `bit_stuffing_coder` | **SURVIVED** | NONE | 11.7 | all 8/8 baseline tests passed |
| `BE_NRZI_TX_POL` | `braavos_bit_engine.v` | `bit_stuffing_coder` | **SURVIVED** | NONE | 10.3 | all 8/8 baseline tests passed |
| `BE_MAN_RX_ERR` | `braavos_bit_engine.v` | `bit_stuffing_coder` | **SURVIVED** | NONE | 10.1 | all 8/8 baseline tests passed |
| `BE_DPLL_DISABLE` | `braavos_bit_engine.v` | `bit_stuffing_coder` | **SURVIVED** | NONE | 9.6 | all 8/8 baseline tests passed |
| `BE_REFLEX_MASK_OR` | `braavos_bit_engine.v` | `reflex_match` | **KILLED** | ASSERT_FAIL | 9.3 | failed 1/8: test_i2c_target_reflex_ack |
| `BE_REFLEX_IGN_CNT` | `braavos_bit_engine.v` | `reflex_match` | **SURVIVED** | NONE | 9.7 | all 8/8 baseline tests passed |
| `BE_COLL_DISABLE` | `braavos_bit_engine.v` | `open_drain_safety` | **SURVIVED** | NONE | 10.1 | all 8/8 baseline tests passed |
| `BE_TX_LSB_SWAP` | `braavos_bit_engine.v` | `alu_branch_flip` | **KILLED** | ASSERT_FAIL | 9.0 | failed 4/8: test_uart_loopback, test_crc_tap, test_spi_controller_mode0, test_dual_plane_echo |
| `BE_SS_TOGGLE_NOP` | `braavos_bit_engine.v` | `alu_branch_flip` | **SURVIVED** | NONE | 10.0 | all 8/8 baseline tests passed |
| `BE_RST_LANEVAL_0` | `braavos_bit_engine.v` | `reset_logic` | **KILLED** | ASSERT_FAIL | 8.7 | failed 3/8: test_uart_loopback, test_i2c_target_reflex_ack, test_dual_plane_echo |
| `CRC_REFL_FB_AND` | `braavos_crc.v` | `crc_feedback_tap` | **KILLED** | ASSERT_FAIL | 9.0 | failed 3/8: test_crc_feed, test_crc_tap, test_crc_read_after_last_bit |
| `CRC_NORM_FB_AND` | `braavos_crc.v` | `crc_feedback_tap` | **KILLED** | ASSERT_FAIL | 9.8 | failed 1/8: test_crc_feed |
| `CRC_MASK_OFF1` | `braavos_crc.v` | `crc_feedback_tap` | **KILLED** | ASSERT_FAIL | 9.8 | failed 3/8: test_crc_feed, test_crc_tap, test_crc_read_after_last_bit |
| `CRC_TAP_DISABLE` | `braavos_crc.v` | `crc_feedback_tap` | **KILLED** | ASSERT_FAIL | 10.2 | failed 2/8: test_crc_tap, test_crc_read_after_last_bit |
| `CRC_TAP_INIT_OFF` | `braavos_crc.v` | `crc_feedback_tap` | **SURVIVED** | NONE | 11.6 | all 8/8 baseline tests passed |
| `CRC_FEED_LSB_SWAP` | `braavos_crc.v` | `crc_feedback_tap` | **KILLED** | ASSERT_FAIL | 11.6 | failed 1/8: test_crc_feed |
| `FIFO_NO_OVF_GUARD` | `braavos_fifo.v` | `fifo_guards` | **SURVIVED** | NONE | 11.4 | all 8/8 baseline tests passed |
| `FIFO_NO_UDF_GUARD` | `braavos_fifo.v` | `fifo_guards` | **SURVIVED** | NONE | 13.2 | all 8/8 baseline tests passed |
| `FIFO_EMPTY_OFF1` | `braavos_fifo.v` | `fifo_guards` | **KILLED** | ASSERT_FAIL | 10.8 | failed 5/8: test_uart_loopback, test_crc_tap, test_spi_controller_mode0, test_dual_plane_echo, test_crc_read_after_last_bit |
| `FIFO_FULL_DEPTH3` | `braavos_fifo.v` | `fifo_guards` | **KILLED** | ASSERT_FAIL | 13.2 | failed 1/8: test_uart_loopback |
| `FIFO_WP_STRIDE2` | `braavos_fifo.v` | `fifo_guards` | **KILLED** | ASSERT_FAIL | 11.0 | failed 6/8: test_uart_loopback, test_crc_tap, test_i2c_target_reflex_ack, test_spi_controller_mode0, test_dual_plane_echo, test_crc_read_after_last_bit |
| `FIFO_RST_CNT1` | `braavos_fifo.v` | `reset_logic` | **KILLED** | ASSERT_FAIL | 10.8 | failed 5/8: test_uart_loopback, test_crc_tap, test_spi_controller_mode0, test_dual_plane_echo, test_crc_read_after_last_bit |
| `BYTE_ADDI_TO_SUB` | `braavos_byte_engine.v` | `byte_engine_alu_branch` | **KILLED** | ASSERT_FAIL | 11.9 | failed 1/8: test_dual_plane_echo |
| `BYTE_SUB_TO_ADD` | `braavos_byte_engine.v` | `byte_engine_alu_branch` | **SURVIVED** | NONE | 10.6 | all 8/8 baseline tests passed |
| `BYTE_BR_EQ_INV` | `braavos_byte_engine.v` | `byte_engine_alu_branch` | **SURVIVED** | NONE | 10.5 | all 8/8 baseline tests passed |
| `BYTE_BR_CARRY_INV` | `braavos_byte_engine.v` | `byte_engine_alu_branch` | **SURVIVED** | NONE | 10.5 | all 8/8 baseline tests passed |
| `BYTE_FLAG_Z_INV` | `braavos_byte_engine.v` | `byte_engine_alu_branch` | **SURVIVED** | NONE | 10.1 | all 8/8 baseline tests passed |
| `BYTE_R0_NOT_ZERO` | `braavos_byte_engine.v` | `byte_engine_alu_branch` | **SURVIVED** | NONE | 10.2 | all 8/8 baseline tests passed |
| `BYTE_WAITEV_OR` | `braavos_byte_engine.v` | `byte_engine_alu_branch` | **KILLED** | ASSERT_FAIL | 10.9 | failed 2/8: test_dual_plane_echo, test_crc_read_after_last_bit |
| `BYTE_HALT_DISABLE` | `braavos_byte_engine.v` | `byte_engine_alu_branch` | **SURVIVED** | NONE | 10.6 | all 8/8 baseline tests passed |
