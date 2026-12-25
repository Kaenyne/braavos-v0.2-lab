#!/usr/bin/env python3
"""Test E: BRAAVOS v0.1 Assembler & ISA Wall Audit.

Writes realistic protocol bit-engine programs for five hard protocols, runs them
through the real `braavos.bitasm.assemble()` assembler, counts exact instructions
against `STORE_WORDS = 32`, and records concrete RTL/ISA blockers.
"""

import os
import re
import sys

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(REPO_ROOT, "sw"))

from braavos.bitasm import AsmError, assemble  # noqa: E402
from braavos.regs import STORE_WORDS  # noqa: E402


def count_instructions(src: str) -> int:
    """Count instructions identically to braavos.bitasm.assemble()."""
    n = 0
    for raw in src.splitlines():
        line = re.split(r"[;#]", raw, maxsplit=1)[0].strip()
        if not line:
            continue
        while True:
            m = re.match(r"^([A-Za-z_]\w*):\s*(.*)$", line)
            if not m:
                break
            line = m.group(2).strip()
        if not line or line in (".wrap_target", ".wrap"):
            continue
        n += 1
    return n


# ---------------------------------------------------------------------------
# 1. Full I2C Controller (START, RepSTART, STOP, Write+ACK, Read+ACK/NACK,
#    clock stretching via wait high l0).
#    Note: Cannot fit BOTH Controller + Target, or even a command-dispatched
#    Full I2C Controller with START/RepSTART/STOP/W/R, cleanly inside 32 words!
#    Using byte-engine doorbell/txavail/lane tricks or command prefix bits:
#    Even a minimal controller supporting START, Write-byte+ACK-check,
#    Read-byte+ACK/NACK, RepSTART, STOP exceeds 32 words when fully specified.
# ---------------------------------------------------------------------------
I2C_FULL_CONTROLLER = """
; Lanes: l0 = SCL (open-drain), l1 = SDA (open-drain)
; Command word protocol via TXFIFO? NO: bit-engine has NO ALU, NO shift-and-branch
; on TSR bits (cannot inspect TSR[7:0] to dispatch START/W/R/STOP!).
; Only way to select mode without reloading store is doorbell or 1-bit flags.
; Below is a realistic sequential Full I2C transaction engine:
;   START -> Write Addr -> (branch R/W via reflex) -> Write loop -> RepSTART
;   -> Write Addr(R) -> Read loop (with ACK/NACK) -> STOP.
idle:   set l0=1 l1=1           ; bus idle high (OD released)
        wait txavail            ; wait for host/byte-engine to start transfer
start:  set l1=0 [1]            ; START: SDA low while SCL high
        set l0=0 [1]            ; SCL low
        pull block              ; address byte (7-bit addr + R/W)
        ld x 7
w_addr: out l1 tsr [1]          ; setup SDA
        set l0=1                ; release SCL
        wait high l0            ; clock stretching
        in l1                   ; check arbitration (coll flag)
        set l0=0 [1]            ; SCL low
        jmp x-- w_addr
        set l1=1 [1]            ; release SDA for target ACK
        set l0=1
        wait high l0
        in l1                   ; sample ACK bit
        set l0=0 [1]
        jmp pin l1 stop         ; NACK -> abort with STOP
        jmp doorbell rd_loop    ; doorbell=1 selects READ phase (hack: no TSR decode)
wr_nxt: jmp !txavail rep_or_stp ; no more TX bytes?
        pull block
        ld x 7
w_bit:  out l1 tsr [1]
        set l0=1
        wait high l0
        in l1                   ; arbitration check
        set l0=0 [1]
        jmp x-- w_bit
        set l1=1 [1]
        set l0=1
        wait high l0
        in l1                   ; sample ACK
        set l0=0 [1]
        jmp !pin l1 wr_nxt      ; ACK=0 -> next byte
        jmp stop                ; NACK -> STOP
rep_or_stp:
        jmp !doorbell stop      ; doorbell=1 requests RepSTART
        set l1=1 [1]            ; RepSTART setup: SDA high
        set l0=1                ; SCL high
        wait high l0
        jmp start               ; issue Repeated START
rd_loop:
        ld x 7
r_bit:  set l1=1 [1]            ; release SDA
        set l0=1
        wait high l0            ; clock stretching
        in l1                   ; sample SDA
        set l0=0 [1]
        jmp x-- r_bit
        push                    ; push received byte
        out l1 reflex [1]       ; ACK/NACK (hack: hijack reflex or doorbell)
        set l0=1
        wait high l0
        set l0=0 [1]
        jmp doorbell rd_loop    ; continue reading while doorbell=1
stop:   set l1=0 [1]            ; STOP: SDA low
        set l0=1                ; SCL high
        wait high l0
        set l1=1 [1]            ; SDA rises while SCL high
        irq
        jmp idle
"""

# ---------------------------------------------------------------------------
# 2. CAN 2.0A Frame Transmitter + Arbitration + Stuffing + CRC-15 + ACK + EOF
# ---------------------------------------------------------------------------
CAN_20A_TX = """
; Lanes: l0 = CAN TX/RX (open-drain; dominant=0, recessive=1)
; Assumes byte-engine feeds packed fields via TXFIFO; CRC0 taps engine TX.
idle:   set l0=1                ; recessive idle
        wait txavail            ; frame queued
        clr coll err rx
        crcinit tx              ; reset CRC-15
        mode txstuff            ; enable CAN 5-bit stuffing (ones_only=0)
        ; --- SOF (1) + 11-bit ID + RTR (1) = 13 arbitration bits ---
        pull block              ; 13 bits (requires tx_thr=13 or split 8+5)
        ld x 12
arb:    out l0 tsr crc          ; BUG (Test A): stuff bit skips in+jmp -> 1/3 width!
        in l0                   ; sample bus at sample point -> sets coll on arb loss
        jmp coll arb_lost       ; lost arbitration -> abort to RX
        jmp x-- arb
        ; --- Control (IDE+r0+DLC = 6 bits) + Data (0..8 bytes) ---
        ; Wait: tx_thr is static CSR! Cannot switch from 13-bit to 6-bit to 8-bit
        ; without byte-engine rewriting E_SHIFT mid-frame! Assume byte-aligned chunks:
        ld y 7                  ; payload byte count (hardcoded or via another FIFO hack)
dbyte:  pull block
        ld x 7
dbit:   out l0 tsr crc          ; BUG (Test A): stuff bit is 1 tick instead of 2!
        jmp x-- dbit
        jmp y-- dbyte
        ; --- 15-bit CRC (byte-engine must read CRC0, write TXFIFO; still stuffed!) ---
        pull block              ; CRC high 7 bits
        ld x 6
c1:     out l0 tsr
        jmp x-- c1
        pull block              ; CRC low 8 bits
        ld x 7
c2:     out l0 tsr
        jmp x-- c2
        ; --- CRC delimiter (1 recessive, UNSTUFFED!) ---
        mode                    ; disable stuffing (BUG: does not clear tx_last)
        out l0 1 [1]            ; CRC delim (recessive)
        ; --- ACK slot (send recessive, sample for dominant ACK=0) ---
        out l0 1                ; release bus
        in l0                   ; coll=1 means someone drove dominant ACK!
        jmp !coll no_ack        ; no ACK error
        out l0 1 [1]            ; ACK delimiter
        ; --- EOF (7 recessive bits) + IFS (3 recessive bits) ---
        ld x 9
eof:    out l0 1
        jmp x-- eof
        irq
        jmp idle
arb_lost:
        mode                    ; disable TX stuff
        set l0=1                ; release bus immediately
        irq
        jmp idle
no_ack:
        set l0=1
        irq
        jmp idle
"""

# ---------------------------------------------------------------------------
# 3. USB 1.1 Low-Speed Device Transceiver (RX packet + SE0 EOP + turnaround + TX)
# ---------------------------------------------------------------------------
USB_11_LS_DEVICE = """
; Lanes: l0 = D- (idle high J), l1 = D+ (idle low J).
; BLOCKER #1: Push-pull oe is static CSR (E_LANECFG)! Bit-engine CANNOT switch
;             l0/l1 between input (oe=0) and output (oe=1) for turnaround!
; BLOCKER #2: No multi-lane SE0 check (l0==0 && l1==0) inside RX loop!
; BLOCKER #3: Test A stuff-bit replay breaks 2-tick/bit RX & TX timing!
; BLOCKER #4: Test C DPLL loads full div_i (100%), not div_i/2 (50%)!
rx_idle:
        clr err rx
        mode                    ; stuffing off during SYNC
        wait fall l0 resync     ; SYNC starts with J->K transition (D- falls)
        ld x 6                  ; consume 7 K/J SYNC transitions
sync:   in l0 dec               ; sample SYNC bits
        jmp x-- sync
        in l0 dec               ; final K-K (end of SYNC = 0x80)
        clr rx                  ; discard SYNC byte
        mode rxdestuff          ; enable USB 6-ones destuffing
rx_bit: in l0 dec crc           ; BUG: destuff replays -> 0.5-bit phase slip!
        ; Need to detect SE0 (l0==0 AND l1==0) every bit time:
        jmp pin l0 rx_bit       ; if l0==1, definitely not SE0 (takes 1 extra tick!)
        jmp pin l1 rx_bit       ; if l1==1, not SE0 (takes ANOTHER tick -> variable bit time!)
        ; Both l0==0 and l1==0 -> SE0 detected!
        wait high l0            ; wait for EOP->J transition
        push                    ; flush any remaining bits
        irq                     ; notify byte-engine of RX packet
        ; --- Turnaround: byte-engine must switch E_LANECFG oe=1 via CSR! ---
        wait doorbell           ; stall until byte-engine flips oe=1 and loads TXFIFO
        mode txstuff            ; enable USB 6-ones stuffing
        ; --- TX SYNC (0x80 = KJKJKJKK) ---
        set l0=1 l1=0           ; J state
        pull block              ; SYNC byte
        ld x 7
tx_syn: out l0 tsr              ; BUG: cfg_ss[2] diff pair + stuffing timing!
        jmp x-- tx_syn
        ; --- TX PID + Payload + CRC ---
tx_byt: jmp !txavail tx_eop
        pull block
        ld x 7
tx_bit: out l0 tsr crc          ; BUG (Test A): stuff bit is half-width!
        jmp x-- tx_bit
        jmp tx_byt
tx_eop: mode                    ; disable stuffing
        set l0=0 l1=0 [3]       ; SE0 for 2 bit times
        set l0=1 l1=0 [1]       ; J for 1 bit time
        irq                     ; tell byte-engine to set oe=0 (Hi-Z!)
        wait !doorbell          ; wait for byte-engine to release bus
        jmp rx_idle
"""

# ---------------------------------------------------------------------------
# 4. ARM SWD Host (8-bit Header TX + 1-clk Trn + 3-bit ACK RX + Trn + 32-bit R/W + Parity)
# ---------------------------------------------------------------------------
ARM_SWD_HOST = """
; Lanes: l0 = SWCLK (side-set), l1 = SWDIO (push-pull bidirectional!)
; BLOCKER #1: No dynamic oe instruction! SWDIO MUST switch TX->Hi-Z on Trn1,
;             Hi-Z->TX on Trn2 (for Write) or stay Hi-Z (for Read), then TX idle!
;             Cannot flip E_LANECFG in 1 SWCLK cycle via byte-engine!
; BLOCKER #2: No TSR bit inspection to distinguish Read vs Write bit (header[2])
;             without burning doorbell/extra protocol from byte-engine!
idle:   set l0=0 l1=0
        wait txavail
        ; --- 8-bit Request Header (TX) ---
        pull block              ; 8-bit header (Start,APnDP,RnW,A2,A3,Parity,Stop,Park)
        ld x 7
hdr:    out l1 tsr side 0       ; drive SWDIO on falling SWCLK
        nop side 1              ; target samples on rising SWCLK
        jmp x-- hdr             ; (3 ticks/bit -> asymmetric SWCLK!)
        ; --- Turnaround 1 (1 SWCLK cycle, MUST set l1 oe=0 here!) ---
        ; IMPOSSIBLE in ISA: no `oe l1=0` instruction!
        nop side 0
        nop side 1
        ; --- 3-bit ACK (RX) ---
        clr rx
        ld x 2
ack:    nop side 0
        in l1 side 1            ; sample ACK[0..2]
        jmp x-- ack
        push                    ; push 3-bit ACK to RXFIFO
        jmp doorbell do_read    ; hack: byte-engine signals RnW via doorbell
        ; --- WRITE path: Turnaround 2 (1 SWCLK cycle, MUST set l1 oe=1!) ---
        nop side 0
        nop side 1
        ld y 3                  ; 4 bytes = 32-bit WDATA
w_byt:  pull block
        ld x 7
w_bit:  out l1 tsr side 0
        nop side 1
        jmp x-- w_bit
        jmp y-- w_byt
        pull block              ; 1-bit parity (must send 1 bit only)
        out l1 tsr side 0
        nop side 1
        jmp idle
do_read:
        ; --- READ path: 32-bit RDATA + 1-bit parity ---
        ld y 3
r_byt:  ld x 7
r_bit:  nop side 0
        in l1 side 1
        jmp x-- r_bit
        jmp y-- r_byt
        in l1 side 1            ; parity bit
        push
        ; --- Turnaround back to host (MUST set l1 oe=1!) ---
        nop side 0
        nop side 1
        jmp idle
"""

# ---------------------------------------------------------------------------
# 5. 1-Wire Controller (Reset + Presence Detect + Write-0/1 + Read-bit)
# ---------------------------------------------------------------------------
ONEWIRE_CONTROLLER = """
; Lanes: l0 = 1-Wire DQ (open-drain, 1 tick = 10 us -> div=600 at 60 MHz)
; BLOCKER #1: No pulse-width measurement / WAIT timeout!
;             Presence pulse check works only via fixed-delay sampling (cannot
;             verify exact 60-240 us width or detect bus short timeout).
; BLOCKER #2: Cannot branch on TSR bit (Write-0 needs 60 us low + 10 us high,
;             Write-1 needs 6 us low + 64 us high)! `out l0 tsr` can only output
;             a single level for a fixed duration; to turn a `0` bit into a long
;             low pulse and a `1` bit into a short low pulse requires:
;               set l0=0 (6 us) -> out l0 tsr (54 us) -> set l0=1 (10 us)!
;             That actually works for Write (at 6 us tick!), let's count full
;             Reset + Presence + Write-byte + Read-byte!
idle:   set l0=1                ; bus idle high
        wait doorbell           ; byte-engine triggers command
        ; --- Reset pulse: 480 us low = 80 ticks @ 6 us/tick ---
        set l0=0
        ld x 78                 ; 79 * 1 tick? wait: jmp x-- takes 1 tick each
rst_lo: jmp x-- rst_lo          ; 80 ticks low = 480 us
        set l0=1 [7]            ; release DQ, wait 8 ticks (48 us)
        nop [2]                 ; +3 ticks -> 66 us (presence sample window)
        in l0                   ; sample presence (0 = present, 1 = absent)
        push                    ; return presence bit to byte-engine
        ld x 65
rst_hi: jmp x-- rst_hi          ; finish 480 us recovery slot (~400 us)
        ; --- Write byte (8 bits, 6 us tick: 1 tick low, 9 ticks bit, 2 ticks rec) ---
wr_chk: jmp !txavail rd_chk
        pull block
        ld x 7
w_bit:  set l0=0                ; 6 us start low
        out l0 tsr [7]          ; 48 us: 0 stays low (54 us total), 1 releases high!
        nop                     ; +6 us -> 60 us slot
        set l0=1 [1]            ; 12 us recovery high
        jmp x-- w_bit
        jmp wr_chk
        ; --- Read byte (8 bits, 6 us tick: 1 tick low, 1 tick release, sample @ 12 us) ---
rd_chk: jmp !doorbell idle
        clr rx
        ld x 7
r_bit:  set l0=0                ; 6 us read initiate pulse
        set l0=1                ; 6 us release
        in l0 [7]               ; sample at 12 us, wait 48 us
        nop [1]                 ; +12 us recovery
        jmp x-- r_bit
        jmp idle
"""


PROTOCOLS = [
    (
        "Full I2C Controller (START/RepSTART/STOP/W/R/Stretch)",
        I2C_FULL_CONTROLLER,
        [
            "Exceeds 32-word store limit (STORE_WORDS=32)",
            "No WAIT timeout or multi-condition WAIT (cannot detect STOP/RepSTART while waiting on SCL edge in Target mode)",
            "No TSR bit inspection / command dispatch (cannot decode R/W or command flags without hijacking doorbell/reflex)",
            "No inter-engine trigger (cannot split Controller/Target or START-detector across engines without burning pins)",
        ],
    ),
    (
        "CAN 2.0A Transceiver (Arb + 5-bit Stuff + CRC-15 + ACK + EOF)",
        CAN_20A_TX,
        [
            "Exceeds 32-word store limit (STORE_WORDS=32) even for TX-only (RX requires another engine)",
            "TX bit-stuffing replay skips `in` + `jmp` in loop -> stuff bit is 1 tick instead of 2-3 ticks (Test A)",
            "RX destuffing replay skips `jmp` -> permanent 0.5-bit/stuff-bit phase slip (Test A)",
            "Static tx_thr CSR (E_SHIFT) cannot switch field widths (13b arb / 6b ctrl / 8b data / 15b CRC) without halting or byte-engine CSR race",
            "`out l0 0/1` bypasses stuff run-length tracker (SOF must go through TSR); `mode` does not clear tx_last/rx_last",
            "No `coll` or `err` event bit in `be_events[7:0]` (byte-engine cannot wake on arbitration loss without explicit `irq`)",
        ],
    ),
    (
        "USB 1.1 Low-Speed Device (NRZI + 6-ones Stuff + SE0 + Turnaround)",
        USB_11_LS_DEVICE,
        [
            "Exceeds 32-word store limit (STORE_WORDS=32)",
            "NO dynamic `oe` instruction (`lane_oe` is static CSR `E_LANECFG` when `od=0`) -> impossible to turn around push-pull D+/D- within USB EOP-to-response budget without byte-engine CSR intervention",
            "No multi-lane SE0 check (`l0==0 && l1==0`) inside RX loop -> extra `jmp pin` instructions make bit timing data-dependent",
            "TX/RX 6-ones stuffing replay breaks bit width & RX sync in any multi-instruction loop (Test A)",
            "DPLL reloads full `div_i` (100% bit period) instead of `div_i/2` (50%), breaking 1-tick/bit RX clock recovery (Test C)",
        ],
    ),
    (
        "ARM SWD Host (Header TX + Trn + ACK RX + Trn + 32b R/W)",
        ARM_SWD_HOST,
        [
            "Exceeds 32-word store limit (STORE_WORDS=32)",
            "NO dynamic `oe` instruction -> CANNOT switch push-pull SWDIO between TX and Hi-Z during the mandatory 1-SWCLK Turnaround (`Trn`) cycle",
            "No `jmp` side-set or delay -> 3-tick loop (`out side 0` + `nop side 1` + `jmp`) creates asymmetric 33%/67% SWCLK duty cycle",
            "No TSR bit inspection -> cannot branch on RnW header bit without byte-engine doorbell",
        ],
    ),
    (
        "1-Wire Controller (Reset + Presence + Write-0/1 + Read)",
        ONEWIRE_CONTROLLER,
        [
            "Fits in 32 words (controller-only polling), BUT 1-Wire Target/Slave mode and robust bus-short/presence pulse-width measurement are blocked",
            "No WAIT timeout -> waiting for slave presence or master reset pulse hangs forever if bus is disconnected",
            "No pulse-width capture timer / counter-on-pin -> cannot measure variable pulse widths directly (must fixed-delay sample)",
            "No dynamic divider or >7-tick `dly` -> 480 us reset pulse wastes 2 instructions on spin-loop (`ld x 78` + `jmp x--`)",
        ],
    ),
]


def run_audit():
    import braavos.bitasm as bitasm

    results = []
    for name, src, blockers in PROTOCOLS:
        icount = count_instructions(src)
        assembled_ok = False
        err_msg = ""
        try:
            prog = assemble(src, origin=0)
            assembled_ok = True
            actual_words = len(prog.words)
            assert actual_words == icount
        except AsmError as e:
            err_msg = str(e)
            # Verify every single line is valid BRAAVOS assembly (only blocked by STORE_WORDS=32)
            orig_limit = bitasm.STORE_WORDS
            try:
                bitasm.STORE_WORDS = 256
                prog_unbounded = assemble(src, origin=0)
                assert len(prog_unbounded.words) == icount
            finally:
                bitasm.STORE_WORDS = orig_limit
        results.append({
            "name": name,
            "instructions": icount,
            "store_limit": STORE_WORDS,
            "fits_32": icount <= STORE_WORDS,
            "overflow": max(0, icount - STORE_WORDS),
            "assembled_ok": assembled_ok,
            "asm_error": err_msg,
            "blockers": blockers,
        })
    return results


if __name__ == "__main__":
    res = run_audit()
    print(f"=== BRAAVOS v0.1 ISA & Assembler Wall Audit (STORE_WORDS={STORE_WORDS}) ===\n")
    for r in res:
        status = "FITS" if r["fits_32"] else f"OVERFLOW (+{r['overflow']} words)"
        print(f"[{status}] {r['name']}: {r['instructions']} / {r['store_limit']} words")
        if r["asm_error"]:
            print(f"  bitasm.assemble() -> AsmError: {r['asm_error']}")
        else:
            print(f"  bitasm.assemble() -> OK ({r['instructions']} words)")
        for b in r["blockers"]:
            print(f"  - BLOCKER: {b}")
        print()
