#!/usr/bin/env python3
"""
Unit test suite for BRAAVOS v0.2 multi-SRAM PDN & IR-drop scripts:
  - odb_stripes_v02.py (corridor grouping, stacked SRAM alignment, rail-via guards,
    via deduplication, upfront orientation checks, 4-SRAM & 3-SRAM end-to-end runs)
  - irdrop_lef_v02.py (LEF PIN rect parsing, compact `LAYER Metal4;` handling,
    OBS rewriting)

Runs cleanly with standard Python 3 (no OpenROAD/KLayout installation required).
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import odb_stripes_v02 as stripes
import irdrop_lef_v02 as irdrop_lef


# ---------------------------------------------------------------------------
# Lightweight OpenDB (`odb`) mock implementing the exact API used by odb_stripes_v02
# ---------------------------------------------------------------------------
class MockRect:
    def __init__(self, x0, y0, x1, y1):
        self._x0, self._y0, self._x1, self._y1 = int(x0), int(y0), int(x1), int(y1)

    def xMin(self): return self._x0
    def yMin(self): return self._y0
    def xMax(self): return self._x1
    def yMax(self): return self._y1


class MockLayer:
    def __init__(self, name, level, ltype="ROUTING"):
        self._name, self._level, self._type = name, level, ltype

    def getName(self): return self._name
    def getType(self): return self._type
    def getRoutingLevel(self): return self._level


class MockVia:
    def __init__(self, name, bot, top, h=200):
        self._name, self._bot, self._top = name, bot, top
        self._bb = MockRect(0, 0, 200, h)

    def getName(self): return self._name
    def getBottomLayer(self): return self._bot
    def getTopLayer(self): return self._top
    def getBBox(self): return self._bb


class MockBox:
    def __init__(self, layer, x0, y0, x1, y1, via=None):
        self._layer = layer
        self._via = via
        self._x0, self._y0, self._x1, self._y1 = int(x0), int(y0), int(x1), int(y1)
        self.alive = True

    def getTechLayer(self): return self._layer
    def xMin(self): return self._x0
    def yMin(self): return self._y0
    def xMax(self): return self._x1
    def yMax(self): return self._y1


class MockBPin:
    def __init__(self):
        self._boxes = []

    def getBoxes(self):
        return [b for b in self._boxes if b.alive]


class MockBTerm:
    def __init__(self, name, sig_type, bpins=None):
        self._name, self._sig_type = name, sig_type
        self._bpins = bpins if bpins is not None else [MockBPin()]

    def getSigType(self): return self._sig_type
    def getBPins(self): return self._bpins


class MockSWire:
    def __init__(self):
        self._wires = []

    def getWires(self):
        return [w for w in self._wires if w.alive]


class MockNet:
    def __init__(self, name):
        self._name = name
        self._swires = [MockSWire()]
        self._bterms = [MockBTerm(name, "POWER" if name == "VPWR" else "GROUND")]

    def getSWires(self): return self._swires
    def getBTerms(self): return self._bterms


class MockMPin:
    def __init__(self, boxes):
        self._boxes = boxes

    def getGeometry(self): return self._boxes


class MockMTerm:
    def __init__(self, name, sig_type, boxes):
        self._name, self._sig_type = name, sig_type
        self._mpins = [MockMPin(boxes)]

    def getSigType(self): return self._sig_type
    def getMPins(self): return self._mpins


class MockMaster:
    def __init__(self, name, w, h, mterms, is_block=True):
        self._name, self._w, self._h = name, int(w), int(h)
        self._mterms = {mt._name: mt for mt in mterms}
        self._is_block = is_block

    def isBlock(self): return self._is_block
    def getWidth(self): return self._w
    def getHeight(self): return self._h
    def findMTerm(self, name): return self._mterms.get(name)
    def getMTerms(self): return list(self._mterms.values())


class MockITerm:
    def __init__(self, mterm, bbox):
        self._mterm, self._bbox = mterm, bbox

    def getMTerm(self): return self._mterm
    def getBBox(self): return self._bbox


class MockInst:
    def __init__(self, name, master, x0, y0, orient="MX"):
        self._name, self._master = name, master
        self._x0, self._y0 = int(x0), int(y0)
        self._orient = orient

    def getName(self): return self._name
    def getMaster(self): return self._master
    def getOrient(self): return self._orient

    def getBBox(self):
        return MockRect(self._x0, self._y0, self._x0 + self._master.getWidth(), self._y0 + self._master.getHeight())

    def getITerms(self):
        # Place signal pin on bottom edge for R0 (N) or top edge for MX (FS)
        sig_mt = MockMTerm("A_CLK", "SIGNAL", [])
        if self._orient == "MX":
            bb = MockRect(self._x0 + 1000, self._y0 + self._master.getHeight() - 500, self._x0 + 2000, self._y0 + self._master.getHeight())
        else:
            bb = MockRect(self._x0 + 1000, self._y0, self._x0 + 2000, self._y0 + 500)
        return [MockITerm(sig_mt, bb)]


class MockTech:
    def __init__(self):
        self._layers = [
            MockLayer("Metal1", 1),
            MockLayer("Metal2", 2),
            MockLayer("Metal3", 3),
            MockLayer("Metal4", 4),
        ]

    def getLayers(self): return self._layers
    def findLayer(self, name):
        return next((l for l in self._layers if l.getName() == name), None)


class MockBlock:
    def __init__(self, tech, dbu=1000):
        self._tech = tech
        self._dbu = dbu
        self._core = MockRect(int(2.88 * dbu), int(3.78 * dbu), int(1721.28 * dbu), int(706.86 * dbu))
        self._insts = []
        self._bterms = []
        self._nets = {"VPWR": MockNet("VPWR"), "VGND": MockNet("VGND")}
        m1, m2, m3, m4 = tech.getLayers()
        self._vias = [
            MockVia("Via1_rail", m1, m2),
            MockVia("Via2_rail", m2, m3),
            MockVia("Via3_rail", m3, m4),
        ]

    def getCoreArea(self): return self._core
    def getDefUnits(self): return self._dbu
    def getInsts(self): return self._insts
    def getBTerms(self): return self._bterms
    def getVias(self): return self._vias
    def findNet(self, name): return self._nets.get(name)


class MockOdb:
    Rect = MockRect

    @staticmethod
    def dbSBox_create(swire, layer_or_via, *args):
        if isinstance(layer_or_via, MockVia):
            cx, cy, _ = args
            box = MockBox(None, cx - 100, cy - 100, cx + 100, cy + 100, via=layer_or_via)
        else:
            x0, y0, x1, y1, _ = args
            box = MockBox(layer_or_via, x0, y0, x1, y1)
        swire._wires.append(box)
        return box

    @staticmethod
    def dbSBox_destroy(box):
        box.alive = False

    @staticmethod
    def dbBox_create(bpin, layer, x0, y0, x1, y1):
        box = MockBox(layer, x0, y0, x1, y1)
        bpin._boxes.append(box)
        return box

    @staticmethod
    def dbBox_destroy(box):
        box.alive = False


def make_ihp_sram_master(tech, dbu=1000):
    """Build a realistic RM_IHPSG13_1P_512x16_c2_bm_bist master with array-L, band, array-R M4 columns."""
    m4 = tech.findLayer("Metal4")
    w = int(236.80 * dbu)
    h = int(191.30 * dbu)
    col_w = int(2.81 * dbu)

    vdd_boxes, vddarr_boxes, vss_boxes = [], [], []
    # 18 columns across the 236.8 um macro at 11.24 um pair pitch (5.62 um VPWR->VGND)
    # Columns 0..6: array L; columns 8..9: central stdcell band (full-height VDD!); columns 11..17: array R
    for i in range(18):
        x_vpwr = int((5.32 + i * 11.24) * dbu)
        x_vgnd = int((5.32 + i * 11.24 + 5.62) * dbu)
        if x_vgnd + col_w > w:
            break
        if i in (8, 9):
            # Central standard-cell band: full-height VDD! + VSS!
            vdd_boxes.append(MockBox(m4, x_vpwr, 0, x_vpwr + col_w, h))
            vss_boxes.append(MockBox(m4, x_vgnd, 0, x_vgnd + col_w, h))
        else:
            # Bit-cell array: lower periphery VDD! + upper array VDDARRAY! + full VSS!
            vdd_boxes.append(MockBox(m4, x_vpwr, 0, x_vpwr + col_w, int(40 * dbu)))
            vddarr_boxes.append(MockBox(m4, x_vpwr, int(45 * dbu), x_vpwr + col_w, h))
            vss_boxes.append(MockBox(m4, x_vgnd, 0, x_vgnd + col_w, h))

    mterms = [
        MockMTerm("VDD!", "POWER", vdd_boxes),
        MockMTerm("VDDARRAY!", "POWER", vddarr_boxes),
        MockMTerm("VSS!", "GROUND", vss_boxes),
    ]
    return MockMaster("RM_IHPSG13_1P_512x16_c2_bm_bist", w, h, mterms)


def populate_pdngen_grid(block, tech):
    """Simulate OpenROAD pdngen vertical M4 stripes + horizontal M1 stdcell rails."""
    dbu = block.getDefUnits()
    m1 = tech.findLayer("Metal1")
    m4 = tech.findLayer("Metal4")
    core = block.getCoreArea()
    x = core.xMin() + int(6.15 * dbu)
    vwidth = int(2.10 * dbu)
    vpitch = int(44.96 * dbu)
    vpair = int(5.62 * dbu)
    while x + vwidth <= core.xMax():
        MockOdb.dbSBox_create(block.findNet("VPWR").getSWires()[0], m4, x, core.yMin(), x + vwidth, core.yMax(), "STRIPE")
        if x + vpair + vwidth <= core.xMax():
            MockOdb.dbSBox_create(block.findNet("VGND").getSWires()[0], m4, x + vpair, core.yMin(), x + vpair + vwidth, core.yMax(), "STRIPE")
        x += vpitch
    # Add M1 followpin rails every 3.78 um across full core width (even spanning macros to test inside-SRAM via guard!)
    row = 0
    y = core.yMin()
    while y <= core.yMax():
        net = "VPWR" if row % 2 == 0 else "VGND"
        MockOdb.dbSBox_create(block.findNet(net).getSWires()[0], m1, core.xMin(), y - 100, core.xMax(), y + 100, "FOLLOWPIN")
        row += 1
        y += int(3.78 * dbu)


class TestMultiSramPdnV02(unittest.TestCase):
    def test_4sram_dual_corridor_no_clobber_no_duplicate_vias_no_inside_sram_vias(self):
        tech = MockTech()
        block = MockBlock(tech)
        dbu = block.getDefUnits()
        sram = make_ihp_sram_master(tech, dbu)
        block._insts = [
            MockInst("u_core.u_code_sram_lo", sram, 3.36 * dbu, 3.78 * dbu, "MX"),
            MockInst("u_core.u_code_sram_hi", sram, 3.36 * dbu, 396.90 * dbu, "R0"),
            MockInst("u_be_sram", sram, 1352.16 * dbu, 3.78 * dbu, "MX"),
            MockInst("u_la_fuzz.u_la_sram", sram, 1352.16 * dbu, 396.90 * dbu, "R0"),
        ]
        populate_pdngen_grid(block, tech)

        summary = stripes.extend_block(
            block, tech, sram_array_every_other=True, odb_mod=MockOdb
        )
        self.assertEqual(summary["srams"], 4)
        self.assertEqual(summary["corridors"], 2)

        # Verify ZERO vias placed inside ANY SRAM bbox and ZERO duplicate (via_name, cx, ry) vias!
        sram_bbs = [inst.getBBox() for inst in block.getInsts()]
        for net_name in ("VPWR", "VGND"):
            swire = block.findNet(net_name).getSWires()[0]
            seen_vias = set()
            via_count = 0
            for w in swire.getWires():
                if w.getTechLayer() is None:
                    via_count += 1
                    cx = (w.xMin() + w.xMax()) // 2
                    cy = (w.yMin() + w.yMax()) // 2
                    for bb in sram_bbs:
                        inside = bb.xMin() <= cx <= bb.xMax() and bb.yMin() <= cy <= bb.yMax()
                        self.assertFalse(inside, f"Illegal {net_name} via at ({cx},{cy}) inside SRAM bbox!")
                    key = (w._via.getName(), cx, cy)
                    self.assertNotIn(key, seen_vias, f"Duplicate {net_name} via at {key}!")
                    seen_vias.add(key)
            self.assertGreater(via_count, 0)
            self.assertGreater(summary["nets"][net_name]["final_stripes"], 30)

    def test_3sram_fallback_clean(self):
        tech = MockTech()
        block = MockBlock(tech)
        dbu = block.getDefUnits()
        sram = make_ihp_sram_master(tech, dbu)
        block._insts = [
            MockInst("u_core.u_code_sram_lo", sram, 3.36 * dbu, 3.78 * dbu, "MX"),
            MockInst("u_core.u_code_sram_hi", sram, 3.36 * dbu, 396.90 * dbu, "R0"),
            MockInst("u_be_sram", sram, 1352.16 * dbu, 3.78 * dbu, "MX"),
        ]
        populate_pdngen_grid(block, tech)

        summary = stripes.extend_block(block, tech, sram_array_every_other=True, odb_mod=MockOdb)
        self.assertEqual(summary["srams"], 3)
        self.assertEqual(summary["corridors"], 2)

    def test_misaligned_stacked_srams_fail_fast(self):
        tech = MockTech()
        block = MockBlock(tech)
        dbu = block.getDefUnits()
        sram = make_ihp_sram_master(tech, dbu)
        # Deliberately shift upper SRAM by +0.96 um -> off-column short!
        block._insts = [
            MockInst("u_core.u_code_sram_lo", sram, 3.36 * dbu, 3.78 * dbu, "MX"),
            MockInst("u_core.u_code_sram_hi", sram, 4.32 * dbu, 396.90 * dbu, "R0"),
        ]
        populate_pdngen_grid(block, tech)
        with self.assertRaises(stripes.StripeError) as ctx:
            stripes.extend_block(block, tech, odb_mod=MockOdb)
        self.assertIn("Stacked SRAM misalignment", str(ctx.exception))

    def test_unsupported_orientation_fails_upfront(self):
        tech = MockTech()
        block = MockBlock(tech)
        dbu = block.getDefUnits()
        sram = make_ihp_sram_master(tech, dbu)
        block._insts = [
            MockInst("u_be_sram", sram, 3.36 * dbu, 3.78 * dbu, "R180"),
        ]
        populate_pdngen_grid(block, tech)
        with self.assertRaises(stripes.StripeError) as ctx:
            stripes.extend_block(block, tech, odb_mod=MockOdb)
        self.assertIn("R180", str(ctx.exception))

    def test_irdrop_lef_v02_compact_layer_and_obs_rewrite(self):
        sample_lef = (
            "MACRO RM_TEST\n"
            "  PIN VDD!\n"
            "    PORT\n"
            "      LAYER Metal4;\n"
            "        RECT 1.0 0.0 3.81 10.0 ;\n"
            "    END\n"
            "  END VDD!\n"
            "  OBS\n"
            "    LAYER Metal3 ;\n"
            "      RECT 0.0 0.0 10.0 10.0 ;\n"
            "    LAYER Metal4;\n"
            "      RECT 0.0 0.0 10.0 10.0 ;\n"
            "  END\n"
            "END RM_TEST\n"
        )
        rects = irdrop_lef.parse_lef_pin_rects(sample_lef, "Metal4")
        self.assertEqual(rects, [(1.0, 0.0, 3.81, 10.0)])
        out = irdrop_lef.rewrite_lef_obs(sample_lef, "Metal4", [(5.0, 1.0, 8.0, 9.0)])
        self.assertIn("LAYER Metal3 ;", out)
        self.assertIn("RECT 5.0 1.0 8.0 9.0 ;", out)
        self.assertNotIn("LAYER Metal4;\n      RECT 0.0 0.0 10.0 10.0 ;", out)


if __name__ == "__main__":
    unittest.main(verbosity=2)
