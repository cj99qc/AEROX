"""Research-only, simulator-independent controller experiments."""

from .comparison import ComparisonConfig, ComparisonReport, ObservationNoise, observe_state, run_comparison

__all__ = ["ComparisonConfig", "ComparisonReport", "ObservationNoise", "observe_state", "run_comparison"]
