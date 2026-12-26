"""
BRAAVOS v0.2 VLIW Protocol Compiler — Structured Diagnostics & Exceptions.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class SourceLoc:
    """1-indexed source file location."""

    line: int
    col: int
    filename: str = "<input>"

    def __str__(self) -> str:
        return f"{self.filename}:{self.line}:{self.col}"


class CompilerError(Exception):
    """Base class for all BRAAVOS v0.2 protocol compiler diagnostics."""

    phase: str = "compiler"

    def __init__(
        self,
        message: str,
        loc: Optional[SourceLoc] = None,
        source: Optional[str] = None,
    ):
        self.message = message
        self.loc = loc
        self.source = source
        super().__init__(self.format())

    def format(self) -> str:
        prefix = f"{self.loc}: " if self.loc is not None else ""
        out = f"{prefix}[{self.phase}] {self.message}"
        if self.loc is not None and self.source is not None:
            lines = self.source.splitlines()
            if 1 <= self.loc.line <= len(lines):
                src_line = lines[self.loc.line - 1]
                caret = " " * max(0, self.loc.col - 1) + "^"
                out += f"\n  {src_line}\n  {caret}"
        return out


class ParseError(CompilerError):
    """Lexical or syntactic error in `.bproto` input."""

    phase = "parse"


class SemanticError(CompilerError):
    """Undefined symbol, invalid attribute, or semantic violation."""

    phase = "semantic"


class PinSafetyError(CompilerError):
    """Static pin electrical safety violation (e.g. push-pull drive-high on open_drain pin)."""

    phase = "pin_safety"


class TimingError(CompilerError):
    """Static real-time timing budget violation in an `at_rate` region or pulse."""

    phase = "timing"


class ResourceError(CompilerError):
    """Hardware architectural limit exceeded (code SRAM, Pin-CLC, TCAM, lanes, registers)."""

    phase = "resource"
