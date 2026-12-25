# 4. Statuses for expected failures, exceptions for misuse

**Status:** accepted, 2026-12-25

**Context.** "No path exists" is a valid answer that experiments count. A NaN state is a bug. C++17 has no
`std::expected`.

**Decision.** Planner and generator return a result with a status, a value and a message. Broken
preconditions throw `InvalidInput`. Default-constructed results are failures.

**Alternatives.** Exceptions for everything turn normal outcomes into control flow. Statuses for everything
clutter the control loop.

**Consequences.** Callers must check the status. An exception in the loop ends the run, which is right in
simulation; real hardware would need a fallback controller.
