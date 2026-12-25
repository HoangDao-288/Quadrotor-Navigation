# 2. Separate wrench control from actuator allocation

**Status:** accepted, 2026-12-25. Replaces the earlier suggestion that the controller output motor speeds.

**Context.** RotorPy accepts several command levels, including thrust and moment, and can allocate rotors
itself. The Crazyflie's thrust-to-weight ratio is only about 1.95, so rotor limits matter.

**Decision.** The controller outputs a `WrenchCommand`. A `CoreActuatorAllocator` converts it to rotor
speeds and reports the achieved wrench and saturation. RotorPy receives `cmd_motor_speeds`.

**Alternatives.** Sending the wrench to RotorPy (`cmd_ctbm`) is simpler, but it clips each rotor
separately and does not say so. A controller that outputs rotor speeds mixes two concerns.

**Consequences.** Control laws are independent of rotor layout, and allocation can be tested exactly. The
controller does not learn about saturation unless a feedback path is added.
