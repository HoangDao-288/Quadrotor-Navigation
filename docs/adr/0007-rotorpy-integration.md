# 7. The adapter drives RotorPy through simulate()

**Status:** accepted, 2026-12-25

**Context.** `Environment.run()` always builds a plotter that needs commands we do not produce, such as
`cmd_q`. `simulate()` has no such need, but it returns history only if it finishes.

**Decision.** Use `Environment` for its default sensors and wind, then call `simulate()`. The adapter
copies state, validates commands, supplies a `terminate` callback that checks bounds and keeps its own log.

**Alternatives.** Writing our own loop around `Multirotor.step()` gives full control, including separate
rates, but reimplements sensor, wind and exit logic. It remains the fallback.

**Consequences.** We depend on the argument order of `simulate()`, which contract tests cover and an exact
version pin protects.
