"""
Copies a macro LEF, replacing its obstructions on one layer with the metal that
the macro's GDS really has on that layer outside the LEF's pins.

Project.IRDropReport (librelane_plugin_sram_pdn.py) runs this in Python or in
KLayout's own interpreter, so the arguments come from the environment.
"""
import os
import re

try:
    import klayout.db as kdb
except ImportError:
    import pya as kdb


def convert(lef_in, gds_in, cell, layer, gds_layer, lef_out):
    with open(lef_in) as f:
        lef = f.read()
    layout = kdb.Layout()
    layout.read(gds_in)
    top = layout.cell(cell)
    index = layout.find_layer(*(int(n) for n in gds_layer.split("/")))
    if top is None or index is None:
        raise ValueError(f"{gds_in} has no cell {cell} with layer {gds_layer}")
    metal = kdb.Region(top.begin_shapes_rec(index)).merged()

    pins = kdb.Region()
    for _, body in re.findall(r"\n\s*PIN (\S+)(.*?)\n\s*END \1", lef, re.S):
        current = None
        for new_layer, rect in re.findall(r"LAYER (\S+)|RECT ([-\d. ]+)", body):
            if new_layer:
                current = new_layer
            elif current == layer:
                pins.insert(kdb.DBox(*map(float, rect.split())).to_itype(layout.dbu))
    if pins.is_empty() or not (pins - metal).is_empty():
        raise ValueError(f"{cell}: the LEF's {layer} pins do not match the GDS")
    real = metal - pins

    lines = []
    in_obs, on_layer = False, False
    for line in lef.splitlines():
        words = line.split()
        if words[:1] == ["OBS"]:
            in_obs = True
        elif in_obs and words[:1] == ["LAYER"]:
            on_layer = words[1] == layer
        elif in_obs and words[:1] == ["END"]:
            if not real.is_empty():
                lines.append(f"    LAYER {layer} ;")
            for polygon in real.decompose_trapezoids():
                box = polygon.bbox().to_dtype(layout.dbu)
                lines.append(f"      RECT {box.left} {box.bottom} {box.right} {box.top} ;")
            in_obs = on_layer = False
        if not on_layer:
            lines.append(line)
    print(f"[INFO] {cell}: {real.count()} {layer} shapes in the GDS outside the LEF's pins")
    with open(lef_out, "w") as f:
        f.write("\n".join(lines) + "\n")


convert(*(os.environ[f"IRDROP_{name}"] for name in ("LEF_IN", "GDS", "CELL", "LAYER", "GDS_LAYER", "LEF_OUT")))
