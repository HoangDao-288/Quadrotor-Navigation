# 5. Read-only Python values and no callbacks into Python

**Status:** accepted, 2026-12-25

**Context.** A pybind11 prototype showed that arrays read from a bound object are views: an array read
earlier changed when the object was written later. pybind11 can also let C++ call Python subclasses, which
adds trampoline classes and GIL rules.

**Decision.** Bound types are built once and then read-only. C++ never calls Python: Python makes every call
between modules. A controller written in Python only needs the same methods as `CoreController`.

**Alternatives.** Mutable objects save building a new state each step, but building the state and calling
C++ took only about 3 µs. Trampolines are needed only if a C++ component calls another component.

**Consequences.** No stale views, and inputs cannot change while the GIL is released. If a C++ pipeline is
added later, trampolines may be needed.
