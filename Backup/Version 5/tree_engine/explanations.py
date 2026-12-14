"""Explanations derived from the same values used by the scorer."""

from typing import Any, Dict, List, Optional

from .dataset import PARAMETER_METADATA


def explain_parameter(parameter: str, value: Optional[float], score: Optional[float], requirement: Any) -> str:
    label = PARAMETER_METADATA[parameter]["label"]
    unit = PARAMETER_METADATA[parameter]["unit"]
    if requirement is None:
        return f"{label}: no supplied requirement is available; compatibility was not scored."
    if requirement.get("kind") == "uncertain_threshold":
        return f"{label}: the supplied EC threshold is ambiguous and was not scored."
    if value is None:
        return f"{label}: no valid measurement is available; compatibility was not scored."

    formatted = f"{value:g} {unit}".strip()
    if requirement["kind"] == "range":
        low, high = requirement["low"], requirement["high"]
        if low <= value <= high:
            relation = f"within the supplied range {low:g}–{high:g} {unit}"
        elif score == 100.0:
            relation = "compatible with the supplied range under the heuristic tolerance"
        elif score > 0:
            relation = f"outside the supplied range {low:g}–{high:g} {unit}, with partial fuzzy compatibility"
        else:
            relation = f"far outside the supplied range {low:g}–{high:g} {unit}"
    else:
        maximum = requirement["maximum"]
        if value <= maximum:
            relation = f"within the supplied upper constraint of <{maximum:g} {unit}"
        elif score > 0:
            relation = f"above the supplied upper constraint of <{maximum:g} {unit}, with partial fuzzy compatibility"
        else:
            relation = f"well above the supplied upper constraint of <{maximum:g} {unit}"
    return f"{label}: {formatted} is {relation} ({score:.2f}/100)."


def contextual_warnings(parameters: List[str]) -> List[str]:
    warnings: List[str] = []
    if "moisture" in parameters:
        warnings.append("Soil moisture compatibility depends on an unverified sensor and source measurement method; it does not represent rainfall.")
    if "temperature" in parameters:
        warnings.append("Temperature context requires verification: the supplied species ranges may describe ambient air temperature rather than soil temperature.")
    if "ec" in parameters:
        warnings.append("EC compatibility requires verification of sensor calibration and EC measurement method.")
    return warnings
