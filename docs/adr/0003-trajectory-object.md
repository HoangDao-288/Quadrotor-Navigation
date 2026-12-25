# 3. Trajectories are immutable and defined for all times

**Status:** accepted, 2026-12-25

**Context.** RotorPy samples the reference at every step, runs past the end by up to a step, and may call it
with `inf`. A list of points would need interpolation, which breaks the consistency of derivatives.

**Decision.** The generator returns a `CoreTrajectory` that owns its data. `sample(t)` accepts any time
except NaN and holds the end point at rest after `duration()`.

**Alternatives.** Sampling through the generator would give it hidden mutable state and prevent comparing
two trajectories. Throwing outside the time range would crash at the end of every run.

**Consequences.** One more interface. Trajectories are safe to share, and replanning means switching to a
new object. A caller that samples far past the end gets no warning.
