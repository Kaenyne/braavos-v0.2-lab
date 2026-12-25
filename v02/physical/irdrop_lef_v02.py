"""
BRAAVOS v0.2 Multi-Macro Real-Metal LEF Converter (patched from irdrop_lef.py).

Copies a macro LEF, replacing its obstructions on one layer with the metal that
the macro's GDS really has on that layer outside the LEF's pins.

Fixes vs. v0.1 irdrop_lef.py:
  1. Guards CLI invocation behind `if __name__ == "__main__":` so `convert()`
     can be imported and unit-tested cleanly.
  2. Strips trailing `;` on `LAYER <name>;` tokens (robust against compact LEF formatting).
  3. Gracefully passes through non-SRAM macros that have no pins on `layer`
     (with a `[WARNING]`) instead of crashing with ValueError in mixed-macro designs.
"""
import os
import re
import shutil

try:
    import klayout.db as kdb
except ImportError:
    try:
        import pya as kdb
    except ImportError:
        kdb = None  # Allows pure-Python LEF parsing unit tests without KLayout installed


def parse_lef_pin_rects(lef_text, layer):
    """Return list of (x0, y0, x1, y1) float tuples for all PIN rects on `layer`."""
    rects = []
    for _, body in re.findall(r"\n\s*PIN\s+(\S+)(.*?)\n\s*END\s+\1\b", "\n" + lef_text, re.S):
        current = None
        for new_layer, rect in re.findall(r"LAYER\s+(\S+?)\s*;|RECT\s+([-\d.eE+\s]+?)\s*;", body):
            if new_layer:
                current = new_layer.rstrip(";")
            elif current == layer:
                coords = [float(v) for v in rect.split()]
                if len(coords) == 4:
                    rects.append(tuple(coords))
    return rects


def rewrite_lef_obs(lef_text, layer, real_boxes):
    """Replace OBS shapes on `layer` with `real_boxes` = [(left, bottom, right, top), ...]."""
    lines = []
    in_obs, on_layer = False, False
    for line in lef_text.splitlines():
        words = line.split()
        first = words[0].rstrip(";") if words else ""
        if first == "OBS":
            in_obs = True
        elif in_obs and first == "LAYER" and len(words) >= 2:
            on_layer = words[1].rstrip(";") == layer
        elif in_obs and first == "END":
            if real_boxes:
                lines.append(f"    LAYER {layer} ;")
                for left, bottom, right, top in real_boxes:
                    lines.append(f"      RECT {left} {bottom} {right} {top} ;")
            in_obs = on_layer = False
        if not on_layer:
            lines.append(line)
    return "\n".join(lines) + "\n"


def convert(lef_in, gds_in, cell, layer, gds_layer, lef_out):
    if kdb is None:
        raise RuntimeError("KLayout Python module (`klayout.db` or `pya`) is required to read GDS.")
    with open(lef_in, encoding="utf8") as f:
        lef = f.read()

    pin_rects = parse_lef_pin_rects(lef, layer)
    if not pin_rects:
        print(f"[WARNING] {cell}: LEF has no {layer} pins; copying LEF unmodified for IR-drop check")
        shutil.copyfile(lef_in, lef_out)
        return 0

    layout = kdb.Layout()
    layout.read(gds_in)
    top = layout.cell(cell)
    index = layout.find_layer(*(int(n) for n in gds_layer.split("/")))
    if top is None or index is None:
        raise ValueError(f"{gds_in} has no cell {cell} with layer {gds_layer}")
    metal = kdb.Region(top.begin_shapes_rec(index)).merged()

    pins = kdb.Region()
    for coords in pin_rects:
        pins.insert(kdb.DBox(*coords).to_itype(layout.dbu))
    if not (pins - metal).is_empty():
        raise ValueError(f"{cell}: the LEF's {layer} pins do not match the GDS")
    real = metal - pins

    real_boxes = []
    if not real.is_empty():
        for polygon in real.decompose_trapezoids():
            box = polygon.bbox().to_dtype(layout.dbu)
            real_boxes.append((box.left, box.bottom, box.right, box.top))

    out_text = rewrite_lef_obs(lef, layer, real_boxes)
    print(f"[INFO] {cell}: {real.count()} {layer} shapes in the GDS outside the LEF's pins")
    with open(lef_out, "w", encoding="utf8") as f:
        f.write(out_text)
    return real.count()


if __name__ == "__main__":
    convert(*(os.environ[f"IRDROP_{name}"] for name in ("LEF_IN", "GDS", "CELL", "LAYER", "GDS_LAYER", "LEF_OUT")))
