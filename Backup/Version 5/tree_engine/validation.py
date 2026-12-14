"""Validation for sensor readings used by the recommendation engine."""

from math import isfinite
from typing import Any, Dict, List, Tuple

from .dataset import PARAMETER_KEYS, PARAMETER_METADATA


# Broad physical sanity bounds only; they are not species suitability ranges.
SANITY_LIMITS = {
    "ph": (0.0, 14.0),
    "moisture": (0.0, 100.0),
    "temperature": (-20.0, 60.0),
    "ec": (0.0, 100.0),
}


class RecommendationInputError(ValueError):
    """Raised when recommendation input is not a usable mapping."""


def validate_soil_data(soil_data: Any) -> Tuple[Dict[str, float], List[str], List[str]]:
    if not isinstance(soil_data, dict):
        raise RecommendationInputError("soil_data must be a JSON object")

    values: Dict[str, float] = {}
    warnings: List[str] = []
    missing: List[str] = []
    for key in PARAMETER_KEYS:
        raw = soil_data.get(key)
        if raw is None or (isinstance(raw, str) and not raw.strip()):
            missing.append(key)
            continue
        if isinstance(raw, bool):
            warnings.append(f"{key} is not numeric and was ignored.")
            missing.append(key)
            continue
        try:
            value = float(raw)
        except (TypeError, ValueError):
            warnings.append(f"{key} is not numeric and was ignored.")
            missing.append(key)
            continue
        if not isfinite(value):
            warnings.append(f"{key} is not finite and was ignored.")
            missing.append(key)
            continue
        low, high = SANITY_LIMITS[key]
        if not low <= value <= high:
            warnings.append(
                f"{key}={value:g} {PARAMETER_METADATA[key]['unit']} is outside the "
                f"accepted sensor sanity range {low:g}–{high:g} and was ignored."
            )
            missing.append(key)
            continue
        values[key] = value
    return values, missing, warnings
