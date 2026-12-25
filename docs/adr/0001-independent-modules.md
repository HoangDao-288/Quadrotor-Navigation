# 1. Independent modules, combined in Python

**Status:** accepted, 2026-12-25

**Context.** Algorithms should be replaceable and testable alone, and most experiments change how they are
combined.

**Decision.** Planning, trajectory, control and allocation depend only on `common`. Each owns its abstract
interface. Python's orchestrator is the only place where implementations are chosen and connected.

**Alternatives.** A C++ pipeline class would avoid language crossings but couple all modules. A single
`interfaces` library would let every module see every interface.

**Consequences.** Each control step crosses between Python and C++ a few times, which costs microseconds
against RotorPy's 1.8 ms step. Running without Python would need a small C++ composition program.
