# BRAAVOS v0.2 Multi-SRAM Power Stripe Extension (patched from odb_stripes.py)
# Original source: https://github.com/kdp1965/ihp-um-janestreet-prism (Apache-2.0, (c) Ken Pettit)
#
# Multi-SRAM fixes in v0.2:
#   1. Upfront macro orientation validation (R0 / MX) BEFORE computing any pin or
#      column x-coordinates (previously checked too late at line 571).
#   2. Per-instance SRAM power column tracking (`sram_entries`) so `on_sram_column`
#      verifies every crossed SRAM against ITS OWN same-net columns rather than a
#      merged global union (which previously masked stacked-SRAM misalignment).
#   3. X-corridor grouping + fail-fast stacked-SRAM alignment check: vertically
#      overlapping SRAMs are grouped into corridors, checked for exact column
#      alignment, allocated ONCE on their shared legal columns, and drawn ONCE
#      per corridor — fixing the Pass-2 stripe/via clobber bug in v0.1.
#   4. Global `point_inside_any_sram(cx, ry)` guard and `(cx, ry)` via-coordinate
#      deduplication in both SRAM rail-via generation and `tidy()`, preventing
#      illegal vias inside stacked macros or duplicate overlapping vias.
#   5. Pure-Python `extend_block()` entrypoint for deterministic multi-SRAM unit testing.

import collections

try:
    import click
except ImportError:  # pragma: no cover - fallback for minimal test environments
    click = None

try:
    import odb as _default_odb
    from reader import click_odb
except ImportError:  # pragma: no cover - allows unit testing with mock odb
    _default_odb = None
    click_odb = None


SRAM_PINS = {"VPWR": ("VDD!", "VDDARRAY!"), "VGND": ("VSS!",)}
SUPPORTED_ORIENTS = ("R0", "MX")


class StripeError(RuntimeError):
    """Raised on illegal floorplan / PDN preconditions (mapped to ClickException in CLI)."""


def is_sram(master):
    return master.findMTerm("VDD!") is not None and master.findMTerm("VSS!") is not None


def group_sram_corridors(sram_entries):
    """Group SRAM entries whose X footprints overlap into vertical X-corridors.

    Each entry is a dict with keys: inst, name, ib, x0, x1, y0, y1, cols, vdd_full, vdd_rest, vss.
    Returns a list of corridors (each a list of entries sorted bottom-to-top by y0).
    """
    ordered = sorted(sram_entries, key=lambda e: (e["x0"], e["y0"], e["name"]))
    corridors = []
    for entry in ordered:
        merged = False
        for corr in corridors:
            cx0 = min(e["x0"] for e in corr)
            cx1 = max(e["x1"] for e in corr)
            if entry["x0"] < cx1 and entry["x1"] > cx0:
                corr.append(entry)
                merged = True
                break
        if not merged:
            corridors.append([entry])
    for corr in corridors:
        corr.sort(key=lambda e: (e["y0"], e["name"]))
    return corridors


def validate_corridor_alignment(corridor, dbu, tol_um=0.02):
    """Verify every SRAM in a vertical X-corridor shares matching same-net power columns.

    Returns shared_cols = {"VPWR": [...], "VGND": [...]} (intersection across all SRAMs
    in the corridor) and shared region sets (vdd_full, vdd_rest, vss).
    Raises StripeError if any two SRAMs in the corridor are misaligned in X.
    """
    tol = int(round(tol_um * dbu))
    if len(corridor) == 1:
        e = corridor[0]
        return (
            {"VPWR": list(e["cols"]["VPWR"]), "VGND": list(e["cols"]["VGND"])},
            set(e["vdd_full"]),
            set(e["vdd_rest"]),
            set(e["vss"]),
        )

    ref = corridor[0]
    for other in corridor[1:]:
        if abs(other["x0"] - ref["x0"]) > tol or abs(other["x1"] - ref["x1"]) > tol:
            # Check if every column of ref matches a same-net column in other (e.g. different widths)
            for nn in ("VPWR", "VGND"):
                ref_cols = ref["cols"][nn]
                oth_cols = other["cols"][nn]
                unmatched = [
                    c for c in ref_cols
                    if not any(abs(c[0] - o[0]) <= tol and abs(c[1] - o[1]) <= tol for o in oth_cols)
                ]
                if unmatched:
                    raise StripeError(
                        f"Stacked SRAM misalignment in X-corridor: {ref['name']} "
                        f"(x=[{ref['x0']/dbu:.2f}, {ref['x1']/dbu:.2f}] um) and {other['name']} "
                        f"(x=[{other['x0']/dbu:.2f}, {other['x1']/dbu:.2f}] um) have {len(unmatched)} "
                        f"mismatched {nn} power columns (dx={(other['x0']-ref['x0'])/dbu:+.2f} um). "
                        f"Vertically stacked SRAMs on SG13CMOS5L must share the exact same X."
                    )

    # Intersect columns (matching within tol) across all instances in the corridor
    shared = {"VPWR": [], "VGND": []}
    for nn in ("VPWR", "VGND"):
        for c in ref["cols"][nn]:
            if all(
                any(abs(c[0] - o[0]) <= tol and abs(c[1] - o[1]) <= tol for o in e["cols"][nn])
                for e in corridor[1:]
            ):
                shared[nn].append(c)
        if not shared[nn]:
            names = ", ".join(e["name"] for e in corridor)
            raise StripeError(f"SRAM corridor [{names}] has zero shared {nn} power columns")

    shared_vdd_full = {
        c for c in ref["vdd_full"]
        if any(abs(c[0] - s[0]) <= tol and abs(c[1] - s[1]) <= tol for s in shared["VPWR"])
    }
    shared_vdd_rest = {
        c for c in ref["vdd_rest"]
        if any(abs(c[0] - s[0]) <= tol and abs(c[1] - s[1]) <= tol for s in shared["VPWR"])
    }
    shared_vss = {
        c for c in ref["vss"]
        if any(abs(c[0] - s[0]) <= tol and abs(c[1] - s[1]) <= tol for s in shared["VGND"])
    }
    return shared, shared_vdd_full, shared_vdd_rest, shared_vss


def extend_block(
    block,
    tech,
    layer="Metal4",
    sram_layer=None,
    clearance_um=0.24,
    stack_pitch=10.0,
    pin_face_margin=3.0,
    sram_all_columns=False,
    sram_array_every_other=False,
    odb_mod=None,
):
    """Core multi-SRAM power-stripe extension engine operating on an OpenDB block."""
    odb = odb_mod or _default_odb
    if odb is None:
        raise RuntimeError("OpenDB (`odb`) module is not available")
    if sram_all_columns and sram_array_every_other:
        raise StripeError("--sram-all-columns already covers every column; drop --sram-array-every-other")

    m = tech.findLayer(layer)
    if m is None:
        raise StripeError(f"Layer {layer} not found in tech LEF")
    core = block.getCoreArea()
    ylo, yhi = core.yMin(), core.yMax()
    dbu = block.getDefUnits()
    sram_layer = sram_layer or layer
    same_layer = sram_layer == layer

    # ---- Step 0: Upfront orientation check across ALL hard macros (fixes v0.1 late check)
    for inst in block.getInsts():
        master = inst.getMaster()
        if not master.isBlock():
            continue
        orient = inst.getOrient()
        if orient not in SUPPORTED_ORIENTS:
            raise StripeError(
                f"{inst.getName()} is placed with orientation {orient}; "
                "only R0 (N) and MX (FS) are supported by this step"
            )

    # pdngen's via masters by layer pair (bottom -> top)
    routing = sorted(
        (l for l in tech.getLayers() if l.getType() == "ROUTING"),
        key=lambda l: l.getRoutingLevel(),
    )
    names = [l.getName() for l in routing]
    by_pair = {}
    for v in block.getVias():
        if v.getBottomLayer() is not None and v.getTopLayer() is not None:
            by_pair.setdefault((v.getBottomLayer().getName(), v.getTopLayer().getName()), []).append(v)

    def stack(lo, hi, pick):
        out = []
        for a, b in zip(names[names.index(lo):names.index(hi)], names[names.index(lo) + 1:names.index(hi) + 1]):
            cands = by_pair.get((a, b), [])
            if not cands:
                print(f"[WARNING] no via master between {a} and {b} in the design: stacks through it are skipped")
                return []
            out.append(pick(cands))
        return out

    def height(v):
        bb = v.getBBox()
        return bb.yMax() - bb.yMin()

    rail_vias = stack("Metal1", layer, lambda c: min(c, key=height))
    sram_vias = [] if same_layer else stack(sram_layer, layer, lambda c: max(c, key=height))
    print(f"[INFO] rail via stack: {' + '.join(v.getName() for v in rail_vias) or 'none'}")
    if not same_layer:
        print(f"[INFO] SRAM column via stack ({sram_layer} -> {layer}): {' + '.join(v.getName() for v in sram_vias) or 'none'}")

    # Signal pins of the tile on the stripe layer
    pin_xs = []
    for bterm in block.getBTerms():
        if bterm.getSigType() in ("POWER", "GROUND"):
            continue
        for bpin in bterm.getBPins():
            for box in bpin.getBoxes():
                if box.getTechLayer() is not None and box.getTechLayer().getName() == layer:
                    pin_xs.append((box.xMin(), box.xMax()))

    # Signal pins of hard macros on the stripe layer (R0 / MX preserve pin X)
    macro_pin_xs = []
    for inst in block.getInsts():
        master = inst.getMaster()
        if not master.isBlock():
            continue
        mox = inst.getBBox().xMin()
        for mterm in master.getMTerms():
            if mterm.getSigType() in ("POWER", "GROUND"):
                continue
            for mpin in mterm.getMPins():
                for box in mpin.getGeometry():
                    if box.getTechLayer() is not None and box.getTechLayer().getName() == layer:
                        macro_pin_xs.append((mox + box.xMin(), mox + box.xMax()))
    print(f"[INFO] {len(macro_pin_xs)} macro signal pin shapes on {layer}: SRAM column stripes keep clear of them")

    # ---- Step 1: Collect per-instance SRAM entries & non-SRAM macro rails (fixes global union bug)
    sram_entries = []
    sram_rects = []
    macro_rails = {"VPWR": [], "VGND": []}
    rail_sets = []
    for inst in block.getInsts():
        master = inst.getMaster()
        if not master.isBlock():
            continue
        ib = inst.getBBox()
        ox = ib.xMin()
        if is_sram(master):
            h = master.getHeight()
            inst_cols = {"VPWR": set(), "VGND": set()}
            vdd_full, vdd_rest, vss = set(), set(), set()
            for nn, pins in SRAM_PINS.items():
                for pin_name in pins:
                    mterm = master.findMTerm(pin_name)
                    if mterm is None:
                        continue
                    for mpin in mterm.getMPins():
                        for box in mpin.getGeometry():
                            if box.getTechLayer().getName() != sram_layer:
                                continue
                            c = (ox + box.xMin(), ox + box.xMax())
                            inst_cols[nn].add(c)
                            if pin_name == "VSS!":
                                vss.add(c)
                            elif pin_name == "VDD!" and (box.yMax() - box.yMin()) >= 0.9 * h:
                                vdd_full.add(c)
                            else:
                                vdd_rest.add(c)
            sram_entries.append({
                "inst": inst,
                "name": inst.getName(),
                "ib": ib,
                "x0": ib.xMin(),
                "x1": ib.xMax(),
                "y0": ib.yMin(),
                "y1": ib.yMax(),
                "cols": {nn: sorted(inst_cols[nn]) for nn in ("VPWR", "VGND")},
                "vdd_full": vdd_full,
                "vdd_rest": vdd_rest,
                "vss": vss,
            })
            sram_rects.append(odb.Rect(ib.xMin(), ib.yMin(), ib.xMax(), ib.yMax()))
            continue

        rail_sets.append((inst.getName(), ib.xMin(), ib.xMax(), {"VPWR": [], "VGND": []}))
        for nn in ("VPWR", "VGND"):
            mterm = master.findMTerm(nn)
            if mterm is None:
                continue
            for mpin in mterm.getMPins():
                for box in mpin.getGeometry():
                    if box.getTechLayer().getName() == layer:
                        macro_rails[nn].append((ox + box.xMin(), ox + box.xMax()))
                        rail_sets[-1][3][nn].append((ox + box.xMin(), ox + box.xMax()))

    # Group SRAMs into X-corridors & validate stacked alignment up front
    corridors = group_sram_corridors(sram_entries)
    corridor_shared = []
    for corr in corridors:
        shared_cols, vdd_full, vdd_rest, vss = validate_corridor_alignment(corr, dbu)
        corridor_shared.append({
            "entries": corr,
            "names": [e["name"] for e in corr],
            "label": "+".join(e["name"] for e in corr),
            "x0": min(e["x0"] for e in corr),
            "x1": max(e["x1"] for e in corr),
            "cols": shared_cols,
            "vdd_full": vdd_full,
            "vdd_rest": vdd_rest,
            "vss": vss,
        })
    print(f"[INFO] discovered {len(sram_entries)} SRAM macro(s) grouped into {len(corridor_shared)} X-corridor(s)")

    clearance = int(clearance_um * dbu)

    # Macro edges carrying signal pins
    pin_faces = []
    edge_tol = int(3.0 * dbu)
    for inst in block.getInsts():
        if not inst.getMaster().isBlock():
            continue
        ib = inst.getBBox()
        top = bottom = 0
        for it in inst.getITerms():
            if it.getMTerm().getSigType() != "SIGNAL":
                continue
            bb = it.getBBox()
            if ib.yMax() - bb.yMax() <= edge_tol:
                top += 1
            if bb.yMin() - ib.yMin() <= edge_tol:
                bottom += 1
        if top:
            pin_faces.append((ib.xMin(), ib.xMax(), ib.yMax()))
        if bottom:
            pin_faces.append((ib.xMin(), ib.xMax(), ib.yMin()))
    face_margin = int(pin_face_margin * dbu)

    def near_pin_face(x, y):
        return any(fx0 - face_margin <= x <= fx1 + face_margin and abs(y - fy) <= face_margin for fx0, fx1, fy in pin_faces)

    def inside_sram(b):
        return any(
            r.xMin() <= b.xMin() and b.xMax() <= r.xMax() and r.yMin() <= b.yMin() and b.yMax() <= r.yMax()
            for r in sram_rects
        )

    def point_inside_any_sram(x, y):
        return any(r.xMin() <= x <= r.xMax() and r.yMin() <= y <= r.yMax() for r in sram_rects)

    def on_sram_column(x0, x1, nn):
        """Per-instance check: [x0, x1] must match a same-net column of EVERY SRAM it crosses."""
        if not same_layer:
            return True
        col_tol = 0.02 * dbu
        for entry in sram_entries:
            if x1 <= entry["x0"] or x0 >= entry["x1"]:
                continue
            if not any(c0 - col_tol <= x0 and x1 <= c1 + col_tol for (c0, c1) in entry["cols"][nn]):
                return False
        return True

    def clear_of_rails(x0, x1, nn):
        other = "VGND" if nn == "VPWR" else "VPWR"
        return all(x1 + clearance <= r0 or x0 - clearance >= r1 for (r0, r1) in macro_rails[other])

    aligned = []
    for name, mx0, mx1, rs in rail_sets:
        over = [
            (nn, r) for nn in rs for r in rs[nn]
            if any(r[1] > e["x0"] and r[0] < e["x1"] for e in sram_entries)
        ]
        if over and all(on_sram_column(r[0], r[1], nn) for nn, r in over):
            aligned.append((mx0, mx1, rs))
            print(f"[INFO] {name}: SRAM-aligned ({len(over)} rails on SRAM columns): "
                  f"SRAM stripes cross it on its rails only")
    rail_tol = int(0.05 * dbu)

    def on_aligned_rails(x0, x1, nn):
        cx = (x0 + x1) // 2
        return all(
            x1 <= mx0 or x0 >= mx1
            or any(abs((r[0] + r[1]) // 2 - cx) <= rail_tol for r in rs[nn])
            for mx0, mx1, rs in aligned
        )

    def clear_of_pins(x0, x1):
        return all(x1 + clearance <= px0 or x0 - clearance >= px1 for (px0, px1) in pin_xs)

    full_tol = int(1.0 * dbu)

    def is_full(b):
        return b.yMin() <= ylo + full_tol and b.yMax() >= yhi - full_tol

    def xkey(b):
        return int(((b.xMin() + b.xMax()) // 2) // (0.01 * dbu))

    def tidy(net_name, swire, bpin, rails):
        boxes = [
            b for b in swire.getWires()
            if b.getTechLayer() is not None and b.getTechLayer().getName() == layer
            and (b.yMax() - b.yMin()) > (b.xMax() - b.xMin())
        ]
        vias = [b for b in swire.getWires() if b.getTechLayer() is None]
        pboxes = []
        if bpin is not None:
            pboxes = [
                p for p in bpin.getBoxes()
                if p.getTechLayer() is not None and p.getTechLayer().getName() == layer
                and (p.yMax() - p.yMin()) > (p.xMax() - p.xMin())
            ]
        groups, pgroups = {}, {}
        for b in boxes:
            groups.setdefault(xkey(b), []).append(b)
        for p in pboxes:
            pgroups.setdefault(xkey(p), []).append(p)
        dropped = extended = pins_dropped = orphans = 0
        for k, sb in sorted(groups.items()):
            x0 = min(b.xMin() for b in sb)
            x1 = max(b.xMax() for b in sb)
            cx = (x0 + x1) // 2
            full = [b for b in sb if is_full(b)]
            if full:
                keep = max(full, key=lambda b: b.yMax() - b.yMin())
                for b in sb:
                    if b is not keep:
                        odb.dbSBox_destroy(b)
                        dropped += 1
            else:
                if not (on_sram_column(x0, x1, net_name) and clear_of_rails(x0, x1, net_name) and clear_of_pins(x0, x1)):
                    print(f"[WARNING] {net_name}: partial-height stripe at x={cx/dbu:.2f} um is blocked from running "
                          f"full height; the Tiny Tapeout pin check will reject its pin boxes")
                    continue
                for b in sb:
                    odb.dbSBox_destroy(b)
                keep = odb.dbSBox_create(swire, m, x0, ylo, x1, yhi, "STRIPE")
                have = [(v.yMin() + v.yMax()) // 2 for v in vias if abs((v.xMin() + v.xMax()) // 2 - cx) < 0.5 * dbu]
                new_vias = 0
                for r in rails:
                    if r.xMin() <= cx <= r.xMax():
                        ry = (r.yMin() + r.yMax()) // 2
                        if point_inside_any_sram(cx, ry) or near_pin_face(cx, ry):
                            continue
                        if not any(abs(h - ry) < 0.3 * dbu for h in have):
                            for via in rail_vias:
                                odb.dbSBox_create(swire, via, cx, ry, "STRIPE")
                            have.append(ry)
                            new_vias += 1
                extended += 1
                print(f"[INFO] {net_name}: {len(sb)} partial-height segments at x={cx/dbu:.2f} um replaced by one "
                      f"full-height stripe (+{new_vias} rail via stacks)")
            if bpin is not None:
                for p in pgroups.pop(k, []):
                    odb.dbBox_destroy(p)
                    pins_dropped += 1
                odb.dbBox_create(bpin, m, keep.xMin(), keep.yMin(), keep.xMax(), keep.yMax())
                pins_dropped -= 1
        for k, ps in pgroups.items():
            for p in ps:
                odb.dbBox_destroy(p)
                orphans += 1
        print(f"[INFO] {net_name}: tidy: {dropped} redundant stripe segments dropped, {extended} partial-height "
              f"stripes extended to full height, {pins_dropped} duplicate and {orphans} orphan pin boxes dropped, "
              f"{len(groups)} stripes remain")

    pair_gap = int(6.5 * dbu)
    band_margin = int(8.0 * dbu)
    pin_margin = int(0.5 * dbu)

    def allocate_corridor(corr, grid):
        """Allocate full-height stripe columns ONCE for an entire SRAM X-corridor."""
        vdd_full = corr["vdd_full"]
        vdd_rest = corr["vdd_rest"]
        vss = corr["vss"]
        label = corr["label"]

        def centre(c):
            return (c[0] + c[1]) // 2

        band_lo = band_hi = None
        if vdd_full:
            band_lo = min(centre(c) for c in vdd_full) - band_margin
            band_hi = max(centre(c) for c in vdd_full) + band_margin

        def region_of(c):
            x = centre(c)
            if band_lo is None or x < band_lo:
                return "array L"
            return "band" if x <= band_hi else "array R"

        cols = {
            "VPWR": {c: region_of(c) for c in vdd_full | vdd_rest},
            "VGND": {c: region_of(c) for c in vss},
        }
        regions = [
            r for r in ("array L", "band", "array R")
            if r in set(cols["VPWR"].values()) | set(cols["VGND"].values())
        ]
        chosen = {"VPWR": [], "VGND": []}
        other_of = {"VPWR": "VGND", "VGND": "VPWR"}

        def clear(c, nn):
            return (
                all(c[1] + pin_margin < px0 or c[0] - pin_margin > px1 for (px0, px1) in pin_xs)
                and all(c[1] + pin_margin < px0 or c[0] - pin_margin > px1 for (px0, px1) in macro_pin_xs)
                and on_sram_column(c[0], c[1], nn)
                and clear_of_rails(c[0], c[1], nn)
                and on_aligned_rails(c[0], c[1], nn)
            )

        def free(nn, region=None):
            return [
                c for c, r in cols[nn].items()
                if c not in chosen[nn] and (region is None or r == region) and clear(c, nn)
            ]

        def partnered(c, nn):
            return any(abs(centre(o) - centre(c)) <= pair_gap for o in chosen[other_of[nn]])

        def pairs(r):
            return sum(1 for c in chosen["VPWR"] if cols["VPWR"][c] == r and partnered(c, "VPWR"))

        def where(c):
            return f"x={centre(c)/dbu:.2f} um ({cols['VPWR'].get(c) or cols['VGND'].get(c)})"

        n_grid = {}
        for nn in ("VPWR", "VGND"):
            targets = sorted(set(
                centre((b.xMin(), b.xMax())) for b in grid[nn]
                if b.xMax() > corr["x0"] and b.xMin() < corr["x1"]
            ))
            n_grid[nn] = len(targets)
            for tx in targets:
                cands = free(nn)
                if not cands:
                    print(f"[WARNING] {label}: no free {nn} column for the stripe at x={tx/dbu:.2f}")
                    continue
                c = min(cands, key=lambda c: abs(centre(c) - tx))
                chosen[nn].append(c)
                shift = (centre(c) - tx) / dbu
                if abs(shift) > 0.05:
                    print(f"[INFO] {label}: {nn} stripe at x={tx/dbu:.2f} moved {shift:+.2f} um onto a column")

        def complete_pairs():
            for nn in ("VPWR", "VGND"):
                other = other_of[nn]
                for c in list(chosen[nn]):
                    if partnered(c, nn):
                        continue
                    r = cols[nn][c]
                    cands = free(other, r)
                    if not cands:
                        print(f"[WARNING] {label}: no free {other} column in the {r} to pair with the {nn} stripe at {where(c)}")
                        continue
                    same = [centre(e) for e in chosen[other] if cols[other][e] == r]
                    o = min(cands, key=lambda o: (
                        abs(centre(o) - centre(c)),
                        -min((abs(centre(o) - x) for x in same), default=0),
                    ))
                    chosen[other].append(o)
                    print(f"[INFO] {label}: {other} stripe added at {where(o)} to pair with the {nn} stripe at {where(c)}")

        complete_pairs()

        if "band" in regions:
            while pairs("band") < 2:
                cands = free("VPWR", "band")
                if not cands:
                    print(f"[WARNING] {label}: the band has only {pairs('band')} VPWR/VGND pair(s) and no free VPWR column")
                    break
                have = [centre(c) for c in chosen["VPWR"] if cols["VPWR"][c] == "band"]
                c = max(cands, key=lambda c: (min((abs(centre(c) - x) for x in have), default=0), -centre(c)))
                chosen["VPWR"].append(c)
                print(f"[INFO] {label}: VPWR stripe added at {where(c)} so the band has two pairs")
                complete_pairs()

        if sram_all_columns:
            added_cnt = {"VPWR": 0, "VGND": 0}
            for nn in ("VPWR", "VGND"):
                for c in sorted(free(nn), key=centre):
                    chosen[nn].append(c)
                    added_cnt[nn] += 1
            print(f"[INFO] {label}: all-columns: +{added_cnt['VPWR']} VPWR / +{added_cnt['VGND']} VGND stripes")

        if sram_array_every_other:
            col_pitch = int(5.62 * dbu)
            tol = int(1.0 * dbu)
            for r in ("array L", "array R"):
                vps = sorted((c for c, rr in cols["VPWR"].items() if rr == r), key=centre)
                vgs = sorted((c for c, rr in cols["VGND"].items() if rr == r), key=centre)
                locs = []
                for c in vps:
                    right = [g for g in vgs if abs(centre(g) - centre(c) - col_pitch) <= tol]
                    if right:
                        locs.append((c, right[0]))
                if not locs:
                    continue
                held = [i for i, (c, g) in enumerate(locs) if c in chosen["VPWR"] or g in chosen["VGND"]]
                phase = collections.Counter(i % 2 for i in held).most_common(1)[0][0] if held else 0
                n = blocked = 0
                for i, (c, g) in enumerate(locs):
                    if i % 2 != phase or c in chosen["VPWR"] or g in chosen["VGND"]:
                        continue
                    if not (clear(c, "VPWR") and clear(g, "VGND")):
                        blocked += 1
                        continue
                    chosen["VPWR"].append(c)
                    chosen["VGND"].append(g)
                    n += 1
                print(f"[INFO] {label}: array-every-other: {r}: {len(locs)} pair positions, "
                      f"{len(held)} held by the grid, +{n} pairs ({blocked} blocked)")

        print(f"[INFO] {label}: " + ", ".join(f"{r}: {pairs(r)} pairs" for r in regions) +
              f"; VPWR {len(chosen['VPWR'])} / VGND {len(chosen['VGND'])} stripes for the "
              f"{n_grid['VPWR']} / {n_grid['VGND']} tile stripes crossing the corridor")
        return {nn: sorted(chosen[nn]) for nn in chosen}

    grid = {}
    for net_name in ("VPWR", "VGND"):
        net = block.findNet(net_name)
        if net is None:
            raise StripeError(f"net {net_name} not found")
        grid[net_name] = [
            b for sw in net.getSWires() for b in sw.getWires()
            if b.getTechLayer() is not None and b.getTechLayer().getName() == layer
            and (b.yMax() - b.yMin()) > (b.xMax() - b.xMin())
        ]

    # Allocate ONCE per X-corridor and share with every SRAM in that corridor
    corridor_alloc = []
    sram_alloc = {}
    for corr in corridor_shared:
        alloc = allocate_corridor(corr, grid)
        corridor_alloc.append((corr, alloc))
        for entry in corr["entries"]:
            sram_alloc[entry["name"]] = alloc

    summary = {"corridors": len(corridor_shared), "srams": len(sram_entries), "nets": {}}

    for net_name in ("VPWR", "VGND"):
        net = block.findNet(net_name)
        swires = net.getSWires()
        swire = swires[0] if swires else odb.dbSWire_create(net, "ROUTED")
        stripes = [
            b for b in swire.getWires()
            if b.getTechLayer() is not None
            and b.getTechLayer().getName() == layer
            and (b.yMax() - b.yMin()) > (b.xMax() - b.xMin())
        ]
        rails = [
            b for b in swire.getWires()
            if b.getTechLayer() is not None
            and b.getTechLayer().getName() == "Metal1"
            and (b.xMax() - b.xMin()) > (b.yMax() - b.yMin())
        ]
        bpin = None
        for bterm in net.getBTerms():
            pins = bterm.getBPins()
            if pins:
                bpin = pins[0]
                break

        added = 0
        placed_via_coords = set()

        # ---- Step 2A: Process each SRAM X-corridor ONCE (fixes stacked pass-2 clobber bug)
        for corr, alloc in corridor_alloc:
            x0, x1 = corr["x0"], corr["x1"]
            columns = alloc[net_name]
            if not columns:
                print(f"[WARNING] {corr['label']}: no {net_name} columns on {layer}")
                continue
            crossing = [b for b in stripes if b.xMax() > x0 and b.xMin() < x1]
            removed_x = [(b.xMin(), b.xMax()) for b in crossing]

            def on_removed(box):
                return any(box.xMax() > rx0 and box.xMin() < rx1 for (rx0, rx1) in removed_x)

            removed = 0
            for b in crossing:
                odb.dbSBox_destroy(b)
                removed += 1
            if bpin is not None:
                for box in list(bpin.getBoxes()):
                    if box.getTechLayer() is not None and box.getTechLayer().getName() == layer and on_removed(box):
                        odb.dbBox_destroy(box)
            for b in list(swire.getWires()):
                if inside_sram(b) or not on_removed(b):
                    continue
                lyr = b.getTechLayer()
                if lyr is None:
                    odb.dbSBox_destroy(b)
                elif lyr.getName() not in (layer, "Metal1") and (b.xMax() - b.xMin()) < (b.yMax() - b.yMin()) * 8:
                    odb.dbSBox_destroy(b)
            stripes = [b for b in stripes if b not in crossing]

            new_via_stacks = 0
            for c in columns:
                stripes.append(odb.dbSBox_create(swire, m, c[0], ylo, c[1], yhi, "STRIPE"))
                if bpin is not None:
                    odb.dbBox_create(bpin, m, c[0], ylo, c[1], yhi)
                added += 1
                cx = (c[0] + c[1]) // 2
                for r in rails:
                    if r.xMin() <= cx <= r.xMax():
                        ry = (r.yMin() + r.yMax()) // 2
                        if point_inside_any_sram(cx, ry) or near_pin_face(cx, ry):
                            continue
                        key = (cx, ry)
                        if key in placed_via_coords:
                            continue
                        placed_via_coords.add(key)
                        for via in rail_vias:
                            odb.dbSBox_create(swire, via, cx, ry, "STRIPE")
                        new_via_stacks += 1
            print(f"[INFO] {corr['label']}: {net_name}: {removed} tile stripes replaced by {len(columns)} on corridor tracks "
                  f"({new_via_stacks} rail via stacks placed outside all SRAMs)")

        # ---- Step 2B: Non-SRAM hard macros (CFGMEM-style)
        for inst in block.getInsts():
            master = inst.getMaster()
            if not master.isBlock() or is_sram(master):
                continue
            ib = inst.getBBox()
            ox, oy = ib.xMin(), ib.yMin()
            mterm = master.findMTerm(net_name)
            if mterm is None:
                print(f"[WARNING] macro {inst.getName()} has no pin {net_name}")
                continue
            for mpin in mterm.getMPins():
                for box in mpin.getGeometry():
                    if box.getTechLayer().getName() != layer:
                        continue
                    r = odb.Rect(ox + box.xMin(), oy + box.yMin(), ox + box.xMax(), oy + box.yMax())
                    cx = (r.xMin() + r.xMax()) / 2
                    if not on_sram_column(r.xMin(), r.xMax(), net_name):
                        print(f"[WARNING] {inst.getName()} {net_name} rail at x={cx/dbu:.2f} um crosses an SRAM off its "
                              f"columns: no tile stripe on it")
                        continue
                    if not all(r.xMax() + clearance <= px0 or r.xMin() - clearance >= px1 for (px0, px1) in pin_xs):
                        print(f"[WARNING] {inst.getName()} {net_name} rail at x={cx/dbu:.2f} um sits under a tile signal pin")
                        continue
                    nearest = min((abs((e.xMin() + e.xMax()) / 2 - cx) for e in stripes), default=None)
                    over_sram = any(r.xMax() > e["x0"] and r.xMin() < e["x1"] for e in sram_entries)
                    if not over_sram and (nearest is None or nearest > 0.05 * dbu):
                        print(
                            f"[WARNING] {inst.getName()} {net_name} pin column at x={cx/dbu:.3f} um is "
                            f"{'not near any' if nearest is None else f'{nearest/dbu:.3f} um off the nearest'} tile stripe"
                        )
                    stripes.append(odb.dbSBox_create(swire, m, r.xMin(), ylo, r.xMax(), yhi, "STRIPE"))
                    if bpin is not None:
                        odb.dbBox_create(bpin, m, r.xMin(), ylo, r.xMax(), yhi)
                    added += 1

        print(f"[INFO] {net_name}: {len(stripes)} tile stripes kept, {added} full-height stripes added over macro pin columns")

        # Remove pdngen rail stacks / patches inside pin-face bands
        cleared = 0
        for b in list(swire.getWires()):
            if inside_sram(b):
                continue
            lyr = b.getTechLayer()
            is_via = lyr is None
            is_patch = (not is_via) and lyr.getName() not in (layer, "Metal1") and (b.xMax() - b.xMin()) < (b.yMax() - b.yMin()) * 8
            if (is_via or is_patch) and near_pin_face((b.xMin() + b.xMax()) // 2, (b.yMin() + b.yMax()) // 2):
                odb.dbSBox_destroy(b)
                cleared += 1
        print(f"[INFO] {net_name}: {cleared} via / patch shapes removed from the {pin_face_margin} um bands beside {len(pin_faces)} macro pin faces")

        # Lower-layer SRAM column via stacks (when --sram-layer != --layer)
        if sram_vias:
            stacks = 0
            tol = int(0.05 * dbu)
            margin = int(2.0 * dbu)
            step = max(int(stack_pitch * dbu), 1)
            for entry in sram_entries:
                inst = entry["inst"]
                master = inst.getMaster()
                cols = sram_alloc[entry["name"]][net_name]
                ib = entry["ib"]
                ox, oy, h = ib.xMin(), ib.yMin(), master.getHeight()
                flipped = inst.getOrient() == "MX"
                for pin_name in SRAM_PINS[net_name]:
                    mterm = master.findMTerm(pin_name)
                    if mterm is None:
                        continue
                    for mpin in mterm.getMPins():
                        for box in mpin.getGeometry():
                            if box.getTechLayer().getName() != sram_layer:
                                continue
                            rx0, rx1 = ox + box.xMin(), ox + box.xMax()
                            if flipped:
                                ry0, ry1 = oy + h - box.yMax(), oy + h - box.yMin()
                            else:
                                ry0, ry1 = oy + box.yMin(), oy + box.yMax()
                            if not any(abs(c[0] - rx0) <= tol and abs(c[1] - rx1) <= tol for c in cols):
                                continue
                            cx = (rx0 + rx1) // 2
                            ys = list(range(ry0 + margin, ry1 - margin + 1, step)) or [(ry0 + ry1) // 2]
                            for y in ys:
                                for via in sram_vias:
                                    odb.dbSBox_create(swire, via, cx, y, "STRIPE")
                                stacks += 1
            print(f"[INFO] {net_name}: {stacks} via stacks from the {layer} stripes down to the SRAM {sram_layer} columns")

        tidy(net_name, swire, bpin, rails)
        summary["nets"][net_name] = {
            "final_stripes": sum(
                1 for b in swire.getWires()
                if b.getTechLayer() is not None and b.getTechLayer().getName() == layer
                and (b.yMax() - b.yMin()) > (b.xMax() - b.xMin())
            ),
            "final_vias": sum(1 for b in swire.getWires() if b.getTechLayer() is None),
        }

    return summary


if click is not None and click_odb is not None:
    @click.command()
    @click.option("--layer", default="Metal4", help="Vertical PDN layer of the tile")
    @click.option("--sram-layer", default=None, help="Layer of the IHP SRAM's power columns when not the tile's stripe layer")
    @click.option("--clearance", "clearance_um", default=0.24, type=float, help="Spacing (um) kept between a drawn stripe and other nets / tile pins")
    @click.option("--stack-pitch", default=10.0, type=float, help="Spacing (um) of the via stacks along an SRAM power column")
    @click.option("--pin-face-margin", default=3.0, type=float, help="No rail via stack within this distance (um) of a macro pin edge")
    @click.option("--sram-all-columns/--sram-grid-columns", default=False, help="Put a stripe on every legal supply column of an IHP SRAM")
    @click.option("--sram-array-every-other/--no-sram-array-every-other", default=False, help="In each bit-cell array, add a VPWR/VGND pair on every other pair position")
    @click_odb
    def extend(reader, layer, sram_layer, clearance_um, stack_pitch, pin_face_margin, sram_all_columns, sram_array_every_other):
        try:
            extend_block(
                reader.block,
                reader.tech,
                layer=layer,
                sram_layer=sram_layer,
                clearance_um=clearance_um,
                stack_pitch=stack_pitch,
                pin_face_margin=pin_face_margin,
                sram_all_columns=sram_all_columns,
                sram_array_every_other=sram_array_every_other,
            )
        except StripeError as exc:
            raise click.ClickException(str(exc)) from exc

    if __name__ == "__main__":
        extend()
