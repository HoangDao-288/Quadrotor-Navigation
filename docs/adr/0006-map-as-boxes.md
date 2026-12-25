# 6. The map is a set of boxes shared through common

**Status:** accepted, 2026-12-25

**Context.** RotorPy worlds are axis-aligned boxes inside a bounding box. Both the planner and the
trajectory generator need obstacle data.

**Decision.** `Map3D` holds bounds and boxes, and space outside the bounds is occupied. Clearance applies to
obstacles and bounds. Planners that need a grid build one internally.

**Alternatives.** A voxel grid fixes a resolution for everyone and loses exactness. An abstract collision
checker is more flexible but has only one implementation today.

**Consequences.** Exact and cheap, but limited to known static worlds. Maps from sensors, rotated obstacles
or moving obstacles would need a new record. Our bounds rule is stricter than RotorPy's.
