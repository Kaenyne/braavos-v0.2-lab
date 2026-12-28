"""
BRAAVOS v0.2 VLIW Protocol Compiler Package.

Multi-pass compiler translating high-level, timing-annotated `.bproto` protocol
descriptions into verified BRAAVOS v0.2 32-bit VLIW instruction images, TDM
wheels, Pin-CLC LUT4 truth tables, Wildcard TCAM reflex rules, and CRC CSRs.
"""

from .backend import CompiledProtocol, CompiledThread, compile_file, compile_protocol
from .errors import (
    CompilerError,
    ParseError,
    PinSafetyError,
    ResourceError,
    SemanticError,
    SourceLoc,
    TimingError,
)
from .frontend import ProtocolAST, Quantity, parse_bproto, tokenize
from .lut_synth import FrontEndSynthesis, SynthesizedCLC, SynthesizedTCAM, synthesize_frontend
from .scheduler import (
    DepEdge,
    DepGraph,
    VliwBundle,
    WheelSolution,
    build_dep_graph,
    pack_block_dag,
    solve_tdm_wheel,
    synthesize_tdm_wheel,
    wheel_gap_stats,
)
from .timing_verifier import TimingReportEntry, verify_protocol, worst_slots_cycles
from .superopt import SuperoptConfig, SuperoptReport, superopt_protocol

__all__ = [
    "CompiledProtocol",
    "CompiledThread",
    "CompilerError",
    "DepEdge",
    "DepGraph",
    "FrontEndSynthesis",
    "ParseError",
    "PinSafetyError",
    "ProtocolAST",
    "Quantity",
    "ResourceError",
    "SemanticError",
    "SourceLoc",
    "SuperoptConfig",
    "SuperoptReport",
    "SynthesizedCLC",
    "SynthesizedTCAM",
    "TimingError",
    "TimingReportEntry",
    "VliwBundle",
    "WheelSolution",
    "build_dep_graph",
    "compile_file",
    "compile_protocol",
    "pack_block_dag",
    "parse_bproto",
    "solve_tdm_wheel",
    "superopt_protocol",
    "synthesize_frontend",
    "synthesize_tdm_wheel",
    "tokenize",
    "verify_protocol",
    "wheel_gap_stats",
    "worst_slots_cycles",
]
