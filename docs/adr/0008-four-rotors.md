# 8. Exactly four rotors

**Status:** accepted, 2026-12-25

**Context.** RotorPy's `Multirotor` hardcodes a 20-element state vector, which allows only four rotors.

**Decision.** `VehicleParameters` holds four rotors and `ActuatorCommand` a `Vector4d`. Rotor order is the
vehicle's own.

**Alternatives.** Dynamic sizes would support hexarotors that the simulator cannot fly, and would allow
size mismatches at run time.

**Consequences.** No allocation in the control loop, and sizes are checked at compile time. Other
multirotors would change these two types and the allocator, but not the controller.
