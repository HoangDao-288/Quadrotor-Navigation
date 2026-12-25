"""Autonomous quadrotor navigation: Python side of the C++ core."""

try:
    from quadnav._core import version
except ImportError as error:
    raise ImportError(
        "The quadnav C++ extension is not built or does not load. Run scripts/check.sh."
    ) from error

__all__ = ["version"]
