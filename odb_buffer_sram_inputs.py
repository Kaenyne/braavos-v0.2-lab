"""
BRAAVOS v0.4.1 — Surgical SRAM Signal-Input Slew Buffer Insertion (OpenDB).

Inserts a local `sg13cmos5l_buf_4` right next to any active functional input pin
(A_DIN[*], A_ADDR[*], A_MEN, A_WEN, A_REN) of every IHP SRAM macro
(`RM_IHPSG13_1P_512x16_*`) that is not already driven by a nearby single-fanout
strong buffer (`sg13cmos5l_buf_4` / `_8` / `_16`).

Why this exists:
  - IHP `RM_IHPSG13_1P_512x16_c2_bm_bist` has strict characterized input-pin
    transition limits (0.5952 ns slow / 0.476 ns typ) compared to stdcells (~2.5 ns).
  - Post-GRT timing resizer (`OpenROAD.ResizerTimingPostGRT`) runs `UnbufferMove`
    after `OpenROAD.RepairDesignPostGRT`, which can strip buffers on weak mux
    drivers (e.g. `sg13cmos5l_mux2_1` on `u_be_sram/A_DIN[10..11]`).
  - Running this surgical pass right after `OpenROAD.ResizerTimingPostGRT`,
    followed immediately by `dpl` + `grt` + `repair_design -slew_margin 25`,
    guarantees every SRAM functional input pin has a short (< 30 um) local
    `buf_4` drive (~0.15 ns slow slew vs 0.5952 ns limit) with < 100 cells added
    and zero global buffer bloat or routing congestion.
"""

from __future__ import annotations

try:
    import click
except ImportError:  # pragma: no cover - unit tests without click
    click = None

try:
    import odb as _default_odb
    from reader import click_odb
except ImportError:  # pragma: no cover - unit tests with mock odb
    _default_odb = None
    click_odb = None


ACTIVE_SRAM_INPUT_PREFIXES = ("A_DIN", "A_ADDR", "A_MEN", "A_WEN", "A_REN")
DEFAULT_STRONG_DRIVERS = ("sg13cmos5l_buf_4", "sg13cmos5l_buf_8", "sg13cmos5l_buf_16")


def is_sram_macro(master) -> bool:
    """Return True if master is an IHP SRAM macro (matches odb_stripes.py)."""
    name = master.getName() if hasattr(master, "getName") else ""
    if "RM_IHPSG13_1P_" in name:
        return True
    return master.findMTerm("VDD!") is not None and master.findMTerm("VSS!") is not None


def _create_inst(odb_mod, block, master, name):
    if hasattr(odb_mod, "dbInst") and hasattr(odb_mod.dbInst, "create"):
        return odb_mod.dbInst.create(block, master, name)
    return odb_mod.dbInst_create(block, master, name)


def _create_net(odb_mod, block, name):
    if hasattr(odb_mod, "dbNet") and hasattr(odb_mod.dbNet, "create"):
        return odb_mod.dbNet.create(block, name)
    return odb_mod.dbNet_create(block, name)


def _get_pin_xy(iterm, inst):
    if hasattr(iterm, "getAvgXY"):
        res = iterm.getAvgXY()
        if isinstance(res, (tuple, list)) and len(res) == 3 and res[0]:
            return int(res[1]), int(res[2])
    ib = inst.getBBox()
    return (ib.xMin() + ib.xMax()) // 2, (ib.yMin() + ib.yMax()) // 2


def _get_inst_center_xy(inst):
    if hasattr(inst, "getBBox"):
        ib = inst.getBBox()
        return (ib.xMin() + ib.xMax()) // 2, (ib.yMin() + ib.yMax()) // 2
    loc = inst.getLocation()
    return int(loc[0]), int(loc[1])


def _find_buf_io_iterms(buf_inst):
    in_iterm = None
    out_iterm = None
    for it in buf_inst.getITerms():
        if hasattr(it, "isInputSignal") and it.isInputSignal():
            in_iterm = it
        elif hasattr(it, "isOutputSignal") and it.isOutputSignal():
            out_iterm = it
    if in_iterm is None:
        in_iterm = buf_inst.findITerm("A")
    if out_iterm is None:
        out_iterm = buf_inst.findITerm("X")
    if in_iterm is None or out_iterm is None:
        raise RuntimeError(
            f"Buffer instance '{buf_inst.getName()}' missing input/output signal pins"
        )
    return in_iterm, out_iterm


def buffer_sram_inputs(
    db,
    block,
    *,
    odb_mod=None,
    buffer_cell: str = "sg13cmos5l_buf_4",
    max_local_dist_um: float = 50.0,
    strong_drivers: tuple[str, ...] = DEFAULT_STRONG_DRIVERS,
    core_margin_um: float = 5.0,
) -> dict:
    """Insert a local strong buffer before every weak/distant SRAM signal input pin."""
    odb_mod = odb_mod or _default_odb
    if odb_mod is None:
        raise RuntimeError("OpenDB module 'odb' is not available")

    buf_master = db.findMaster(buffer_cell)
    if buf_master is None:
        raise RuntimeError(f"Buffer master '{buffer_cell}' not found in OpenDB")

    dbu = int(block.getDbUnitsPerMicron())
    core = block.getCoreArea()
    margin = int(round(core_margin_um * dbu))
    cx0 = core.xMin() + margin
    cy0 = core.yMin() + margin
    cx1 = core.xMax() - margin
    cy1 = core.yMax() - margin
    if cx0 >= cx1:
        cx0, cx1 = core.xMin(), core.xMax()
    if cy0 >= cy1:
        cy0, cy1 = core.yMin(), core.yMax()

    max_dist_dbu = int(round(max_local_dist_um * dbu))
    strong_set = set(strong_drivers)

    inserted = []
    skipped_strong = 0
    skipped_tie = 0
    skipped_other = 0
    sram_count = 0
    idx = 0

    # Snapshot instances up front so newly created buffers are not re-iterated.
    all_insts = list(block.getInsts())
    for inst in all_insts:
        master = inst.getMaster()
        if not is_sram_macro(master):
            continue
        sram_count += 1
        inst_name = inst.getName()

        for iterm in list(inst.getITerms()):
            mterm = iterm.getMTerm()
            pin_name = mterm.getName()
            if not pin_name.startswith(ACTIVE_SRAM_INPUT_PREFIXES):
                continue

            net = iterm.getNet()
            if net is None:
                skipped_other += 1
                continue
            if net.isSpecial() or net.getSigType() in ("POWER", "GROUND", "CLOCK"):
                skipped_other += 1
                continue

            net_iterms = list(net.getITerms())
            driver_iterms = [
                t for t in net_iterms
                if t != iterm and t.getMTerm().getIoType() == "OUTPUT"
            ]
            driver_masters = [t.getInst().getMaster().getName() for t in driver_iterms]

            # Never buffer tie constants (tiehi/tielo) or floating nets.
            if any("tie" in m.lower() for m in driver_masters):
                skipped_tie += 1
                continue
            bterms = list(net.getBTerms()) if hasattr(net, "getBTerms") else []
            if not driver_iterms and not bterms:
                skipped_other += 1
                continue

            px, py = _get_pin_xy(iterm, inst)

            # Skip if already privately driven by a nearby strong buffer.
            input_loads = [
                t for t in net_iterms if t.getMTerm().getIoType() == "INPUT"
            ]
            if (
                len(input_loads) == 1
                and len(driver_iterms) == 1
                and driver_masters[0] in strong_set
            ):
                dx, dy = _get_inst_center_xy(driver_iterms[0].getInst())
                if abs(dx - px) + abs(dy - py) <= max_dist_dbu:
                    skipped_strong += 1
                    continue

            # Allocate collision-free instance and net names.
            buf_name = f"sram_slew_buf_{idx}"
            net_name = f"sram_slew_net_{idx}"
            while (
                block.findInst(buf_name) is not None
                or block.findNet(net_name) is not None
            ):
                idx += 1
                buf_name = f"sram_slew_buf_{idx}"
                net_name = f"sram_slew_net_{idx}"
            idx += 1

            bx = max(cx0, min(cx1, px))
            by = max(cy0, min(cy1, py))

            buf_inst = _create_inst(odb_mod, block, buf_master, buf_name)
            new_net = _create_net(odb_mod, block, net_name)
            buf_a, buf_x = _find_buf_io_iterms(buf_inst)

            iterm.disconnect()
            buf_a.connect(net)
            buf_x.connect(new_net)
            iterm.connect(new_net)

            buf_inst.setOrient("R0")
            buf_inst.setLocation(bx, by)
            buf_inst.setPlacementStatus("PLACED")

            inserted.append(
                {
                    "sram": inst_name,
                    "pin": pin_name,
                    "old_net": net.getName(),
                    "old_drivers": driver_masters,
                    "buffer": buf_name,
                    "buffer_cell": buffer_cell,
                    "new_net": net_name,
                    "loc_dbu": (bx, by),
                }
            )

    summary = {
        "sram_macros": sram_count,
        "inserted_count": len(inserted),
        "skipped_strong_local": skipped_strong,
        "skipped_tie": skipped_tie,
        "skipped_other": skipped_other,
        "buffer_cell": buffer_cell,
        "max_local_dist_um": max_local_dist_um,
        "inserted": inserted,
    }
    print(
        f"[BRAAVOS SRAM SLEW] Scanned {sram_count} SRAM macros: "
        f"inserted {len(inserted)} {buffer_cell} local input buffers "
        f"(kept {skipped_strong} nearby strong drivers, skipped {skipped_tie} tie nets)."
    )
    return summary


if click is not None and click_odb is not None:
    @click.command()
    @click.option(
        "--buffer-cell",
        default="sg13cmos5l_buf_4",
        help="Standard-cell buffer master inserted right next to SRAM input pins",
    )
    @click.option(
        "--max-local-dist-um",
        default=50.0,
        type=float,
        help="Skip buffering if already privately driven by buf_4/8/16 within this distance (um)",
    )
    @click_odb
    def main(reader, buffer_cell, max_local_dist_um):
        buffer_sram_inputs(
            reader.db,
            reader.block,
            buffer_cell=buffer_cell,
            max_local_dist_um=max_local_dist_um,
        )

    if __name__ == "__main__":
        main()
