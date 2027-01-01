"""Unit tests for BRAAVOS v0.4.1 surgical SRAM input slew buffer ODB helper."""

from __future__ import annotations

import os
import sys
import types

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

import odb_buffer_sram_inputs as sut


class _Rect:
    def __init__(self, x0, y0, x1, y1):
        self._coords = (x0, y0, x1, y1)

    def xMin(self):
        return self._coords[0]

    def yMin(self):
        return self._coords[1]

    def xMax(self):
        return self._coords[2]

    def yMax(self):
        return self._coords[3]


class _MTerm:
    def __init__(self, name, io_type="INPUT"):
        self._name = name
        self._io_type = io_type

    def getName(self):
        return self._name

    def getIoType(self):
        return self._io_type


class _Master:
    def __init__(self, name, mterms):
        self._name = name
        self._mterms = {m.getName(): m for m in mterms}

    def getName(self):
        return self._name

    def findMTerm(self, name):
        return self._mterms.get(name)

    def getMTerms(self):
        return list(self._mterms.values())


class _Net:
    def __init__(self, name, sig_type="SIGNAL", special=False):
        self._name = name
        self._sig_type = sig_type
        self._special = special
        self._iterms = []
        self._bterms = []

    def getName(self):
        return self._name

    def isSpecial(self):
        return self._special

    def getSigType(self):
        return self._sig_type

    def getITerms(self):
        return list(self._iterms)

    def getBTerms(self):
        return list(self._bterms)


class _ITerm:
    def __init__(self, inst, mterm, xy=None):
        self._inst = inst
        self._mterm = mterm
        self._net = None
        self._xy = xy

    def getInst(self):
        return self._inst

    def getMTerm(self):
        return self._mterm

    def getNet(self):
        return self._net

    def isInputSignal(self):
        return self._mterm.getIoType() == "INPUT"

    def isOutputSignal(self):
        return self._mterm.getIoType() == "OUTPUT"

    def getAvgXY(self):
        if self._xy is None:
            return (False, 0, 0)
        return (True, self._xy[0], self._xy[1])

    def connect(self, net):
        self.disconnect()
        self._net = net
        if self not in net._iterms:
            net._iterms.append(self)

    def disconnect(self):
        if self._net is not None and self in self._net._iterms:
            self._net._iterms.remove(self)
        self._net = None


class _Inst:
    def __init__(self, block, master, name, bbox=(0, 0, 1000, 1000), pin_xys=None):
        self._block = block
        self._master = master
        self._name = name
        self._bbox = _Rect(*bbox)
        self._loc = (bbox[0], bbox[1])
        self._orient = "R0"
        self._status = "PLACED"
        pin_xys = pin_xys or {}
        self._iterms = {
            m.getName(): _ITerm(self, m, xy=pin_xys.get(m.getName()))
            for m in master.getMTerms()
        }

    def getName(self):
        return self._name

    def getMaster(self):
        return self._master

    def getITerms(self):
        return list(self._iterms.values())

    def findITerm(self, name):
        return self._iterms.get(name)

    def getBBox(self):
        return self._bbox

    def getLocation(self):
        return self._loc

    def setLocation(self, x, y):
        self._loc = (x, y)
        self._bbox = _Rect(x, y, x + 1000, y + 1000)

    def setOrient(self, o):
        self._orient = o

    def setPlacementStatus(self, s):
        self._status = s


class _Block:
    def __init__(self, dbu=1000, core=(0, 0, 1600_000, 800_000)):
        self._dbu = dbu
        self._core = _Rect(*core)
        self._insts = []
        self._nets = []

    def getDbUnitsPerMicron(self):
        return self._dbu

    def getCoreArea(self):
        return self._core

    def getInsts(self):
        return list(self._insts)

    def findInst(self, name):
        for i in self._insts:
            if i.getName() == name:
                return i
        return None

    def findNet(self, name):
        for n in self._nets:
            if n.getName() == name:
                return n
        return None


class _DB:
    def __init__(self, masters):
        self._masters = {m.getName(): m for m in masters}

    def findMaster(self, name):
        return self._masters.get(name)


def _mock_odb():
    mod = types.SimpleNamespace()

    class dbInst:
        @staticmethod
        def create(block, master, name):
            inst = _Inst(block, master, name)
            block._insts.append(inst)
            return inst

    class dbNet:
        @staticmethod
        def create(block, name):
            net = _Net(name)
            block._nets.append(net)
            return net

    mod.dbInst = dbInst
    mod.dbNet = dbNet
    return mod


def test_buffers_weak_and_distant_sram_inputs_only():
    buf4_m = _Master("sg13cmos5l_buf_4", [_MTerm("A", "INPUT"), _MTerm("X", "OUTPUT")])
    mux1_m = _Master("sg13cmos5l_mux2_1", [_MTerm("A0", "INPUT"), _MTerm("X", "OUTPUT")])
    tie_m = _Master("sg13cmos5l_tiehi", [_MTerm("L_HI", "OUTPUT")])
    buf2_m = _Master("sg13cmos5l_buf_2", [_MTerm("A", "INPUT"), _MTerm("X", "OUTPUT")])
    inv_m = _Master("sg13cmos5l_inv_1", [_MTerm("A", "INPUT"), _MTerm("Y", "OUTPUT")])
    sram_m = _Master(
        "RM_IHPSG13_1P_512x16_c2_bm_bist",
        [
            _MTerm("A_DIN[11]", "INPUT"),
            _MTerm("A_DIN[10]", "INPUT"),
            _MTerm("A_DIN[0]", "INPUT"),
            _MTerm("A_WEN", "INPUT"),
            _MTerm("A_BM[0]", "INPUT"),
            _MTerm("A_CLK", "INPUT"),
            _MTerm("A_DOUT[0]", "OUTPUT"),
            _MTerm("VDD!", "INOUT"),
            _MTerm("VSS!", "INOUT"),
        ],
    )

    db = _DB([buf4_m, buf2_m, mux1_m, tie_m, inv_m, sram_m])
    block = _Block(dbu=1000, core=(0, 0, 1600_000, 800_000))
    odb = _mock_odb()

    sram = _Inst(
        block,
        sram_m,
        "u_be_sram",
        bbox=(1352_000, 3_000, 1590_000, 350_000),
        pin_xys={
            "A_DIN[11]": (1352_000, 100_000),
            "A_DIN[10]": (1352_000, 110_000),
            "A_DIN[0]": (1352_000, 120_000),
            "A_WEN": (1352_000, 130_000),
            "A_BM[0]": (1352_000, 140_000),
            "A_CLK": (1352_000, 150_000),
        },
    )
    block._insts.append(sram)

    # 1) A_DIN[11]: weak sg13cmos5l_mux2_1 driver -> MUST buffer
    mux11 = _Inst(block, mux1_m, "_43562_", bbox=(1280_000, 100_000, 1285_000, 105_000))
    block._insts.append(mux11)
    n11 = odb.dbNet.create(block, "sram3_din[11]")
    mux11.findITerm("X").connect(n11)
    sram.findITerm("A_DIN[11]").connect(n11)

    # 2) A_DIN[10]: distant sg13cmos5l_buf_4 (120 um away > 50 um) -> MUST buffer
    far_buf = _Inst(block, buf4_m, "far_buf_10", bbox=(1232_000, 110_000, 1235_000, 115_000))
    block._insts.append(far_buf)
    n10 = odb.dbNet.create(block, "sram3_din[10]")
    far_buf.findITerm("X").connect(n10)
    sram.findITerm("A_DIN[10]").connect(n10)

    # 3) A_DIN[0]: nearby single-fanout sg13cmos5l_buf_4 (12 um away <= 50 um) -> MUST skip
    near_buf = _Inst(block, buf4_m, "near_buf_0", bbox=(1340_000, 120_000, 1343_000, 125_000))
    block._insts.append(near_buf)
    n0 = odb.dbNet.create(block, "net_near_0")
    near_buf.findITerm("X").connect(n0)
    sram.findITerm("A_DIN[0]").connect(n0)

    # 4) A_WEN: multi-fanout net (also feeds inverter for A_REN) -> MUST buffer ONLY A_WEN, keep inverter on old net
    wen_drv = _Inst(block, buf4_m, "wen_buf", bbox=(1340_000, 130_000, 1343_000, 135_000))
    wen_inv = _Inst(block, inv_m, "wen_inv", bbox=(1340_000, 135_000, 1343_000, 140_000))
    block._insts.extend([wen_drv, wen_inv])
    n_wen = odb.dbNet.create(block, "sram3_wen")
    wen_drv.findITerm("X").connect(n_wen)
    wen_inv.findITerm("A").connect(n_wen)
    sram.findITerm("A_WEN").connect(n_wen)

    # 5) A_BM[0]: tiehi constant -> MUST skip (and A_BM not in ACTIVE_SRAM_INPUT_PREFIXES)
    tie = _Inst(block, tie_m, "tie_hi_0", bbox=(1340_000, 140_000, 1343_000, 145_000))
    block._insts.append(tie)
    n_bm = odb.dbNet.create(block, "tie_hi_net")
    tie.findITerm("L_HI").connect(n_bm)
    sram.findITerm("A_BM[0]").connect(n_bm)

    # 6) A_CLK: clock net -> MUST skip
    clk_net = _Net("clk", sig_type="CLOCK")
    block._nets.append(clk_net)
    sram.findITerm("A_CLK").connect(clk_net)

    summary = sut.buffer_sram_inputs(db, block, odb_mod=odb)

    assert summary["sram_macros"] == 1
    assert summary["inserted_count"] == 3
    assert summary["skipped_strong_local"] == 1
    buffered_pins = {row["pin"] for row in summary["inserted"]}
    assert buffered_pins == {"A_DIN[11]", "A_DIN[10]", "A_WEN"}

    # Verify A_DIN[11] is now driven by a new local sg13cmos5l_buf_4 on a private net
    new_n11 = sram.findITerm("A_DIN[11]").getNet()
    assert new_n11 != n11
    drivers_11 = [t.getInst() for t in new_n11.getITerms() if t.getMTerm().getIoType() == "OUTPUT"]
    assert len(drivers_11) == 1
    assert drivers_11[0].getMaster().getName() == "sg13cmos5l_buf_4"
    assert drivers_11[0].findITerm("A").getNet() == n11

    # Verify A_WEN inverter remained on original sram3_wen net
    assert wen_inv.findITerm("A").getNet() == n_wen
    assert sram.findITerm("A_WEN").getNet() != n_wen

    # Verify A_DIN[0], A_BM[0], A_CLK untouched
    assert sram.findITerm("A_DIN[0]").getNet() == n0
    assert sram.findITerm("A_BM[0]").getNet() == n_bm
    assert sram.findITerm("A_CLK").getNet() == clk_net
