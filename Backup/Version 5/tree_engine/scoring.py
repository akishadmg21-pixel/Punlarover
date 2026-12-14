"""Configurable fuzzy compatibility functions.

Tolerance fractions are engineering heuristics, not experimentally validated
biological thresholds. They can be changed without modifying the dataset.
"""

from typing import Any, Dict, Optional


FUZZY_TOLERANCE = {
    "ph": 0.50,
    "moisture": 0.25,
    "temperature": 0.25,
    "ec": 0.25,
}


def score_range(value: float, low: float, high: float, tolerance_fraction: float) -> float:
    """Score a trapezoid with a linear falloff around an inclusive range."""
    if low > high:
        raise ValueError("Range low bound cannot exceed high bound")
    if not 0 <= tolerance_fraction <= 1:
        raise ValueError("Tolerance fraction must be between 0 and 1")
    if low <= value <= high:
        return 100.0
    width = max(high - low, abs(low) * 0.1, 0.1)
    margin = width * tolerance_fraction
    distance = low - value if value < low else value - high
    return round(max(0.0, 100.0 * (1.0 - distance / max(margin, 1e-12))), 2)


def score_maximum(value: float, maximum: float, tolerance_fraction: float) -> float:
    """Score an upper constraint without rewarding values merely for being zero."""
    if value <= maximum:
        return 100.0
    margin = max(abs(maximum) * tolerance_fraction, 0.1)
    return round(max(0.0, 100.0 * (1.0 - (value - maximum) / margin)), 2)


def score_parameter(value: Optional[float], parameter: str, requirement: Any) -> Optional[float]:
    if value is None or requirement is None or requirement.get("kind") == "uncertain_threshold":
        return None
    tolerance = FUZZY_TOLERANCE[parameter]
    if requirement["kind"] == "range":
        return score_range(value, requirement["low"], requirement["high"], tolerance)
    if requirement["kind"] == "maximum":
        return score_maximum(value, requirement["maximum"], tolerance)
    raise ValueError(f"Unknown requirement kind: {requirement['kind']}")


def weighted_score(parameter_scores: Dict[str, Optional[float]], weights: Dict[str, float]) -> float:
    available = [(score, weights[key]) for key, score in parameter_scores.items() if score is not None]
    total_weight = sum(weight for _, weight in available)
    if total_weight == 0:
        return 0.0
    return round(sum(score * weight for score, weight in available) / total_weight, 2)
