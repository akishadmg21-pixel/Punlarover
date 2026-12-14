"""Deterministic fuzzy range suitability engine."""

from copy import deepcopy
from typing import Any, Dict, Optional

from .dataset import PARAMETER_KEYS, PARAMETER_METADATA, SPECIES, WEIGHTS
from .explanations import contextual_warnings, explain_parameter
from .scoring import score_parameter, weighted_score
from .validation import RecommendationInputError, validate_soil_data


def get_all_species():
    """Return safe copies of all editable species records."""
    return [dict({"species_id": species_id}, **deepcopy(record))
            for species_id, record in SPECIES.items()]


def get_species_details(species_id: str):
    record = SPECIES.get(str(species_id).strip().casefold())
    if record is None:
        raise KeyError(f"Unknown species_id: {species_id}")
    return dict({"species_id": str(species_id).strip().casefold()}, **deepcopy(record))


def evaluate_species(soil_data: Dict[str, Any], species_id: str) -> Dict[str, Any]:
    values, absent_measurements, input_warnings = validate_soil_data(soil_data)
    normalized_id = str(species_id).strip().casefold()
    if normalized_id not in SPECIES:
        raise KeyError(f"Unknown species_id: {species_id}")

    species = SPECIES[normalized_id]
    scores: Dict[str, Optional[float]] = {}
    missing_parameters = []
    explanations = []
    dataset_warnings = list(species.get("warnings", []))

    for parameter in PARAMETER_KEYS:
        requirement = species["ranges"].get(parameter)
        value = values.get(parameter)
        score = score_parameter(value, parameter, requirement)
        scores[parameter] = score
        if score is None:
            missing_parameters.append(parameter)
        explanations.append(explain_parameter(parameter, value, score, requirement))

    available_parameters = [key for key, score in scores.items() if score is not None]
    data_weight = sum(WEIGHTS[key] for key in available_parameters)
    parameter_weight = sum(WEIGHTS.values())
    completeness = round(100.0 * data_weight / parameter_weight, 2)
    warnings = dataset_warnings + input_warnings + contextual_warnings(available_parameters)
    if missing_parameters:
        warnings.append(
            "Suitability is partial because these parameters were not scored: "
            + ", ".join(missing_parameters) + "."
        )

    return {
        "species_id": normalized_id,
        "common_name": species["common_name"],
        "scientific_name": species["scientific_name"],
        "suitability_score": weighted_score(scores, WEIGHTS),
        "data_completeness": completeness,
        "available_parameters": available_parameters,
        "missing_parameters": missing_parameters,
        "parameter_scores": scores,
        "explanations": explanations,
        "warnings": list(dict.fromkeys(warnings)),
        "measurement_status": {
            key: ("available" if key in values else "missing_or_invalid")
            for key in PARAMETER_KEYS
        },
        "parameter_metadata": deepcopy(PARAMETER_METADATA),
        "model_disclaimer": (
            "Environmental range compatibility only; this score is not a growth "
            "prediction or survival probability."
        ),
    }


def recommend_trees(soil_data: Dict[str, Any], top_n: int = 5) -> Dict[str, Any]:
    if isinstance(top_n, bool) or not isinstance(top_n, int) or top_n < 1:
        raise RecommendationInputError("top_n must be a positive integer")
    if not isinstance(soil_data, dict):
        raise RecommendationInputError("soil_data must be a JSON object")

    results = [evaluate_species(soil_data, species_id) for species_id in SPECIES]
    # Preserve owner-supplied dataset order for exact ties.
    results.sort(key=lambda item: (-item["suitability_score"], -item["data_completeness"],
                                   list(SPECIES).index(item["species_id"])))
    _, missing, input_warnings = validate_soil_data(soil_data)
    return {
        "status": "success" if any(item["available_parameters"] for item in results) else "error",
        "recommendations": results[:min(top_n, len(results))],
        "metadata": {
            "algorithm": "fuzzy_range_weighted_scoring",
            "model_type": "rule_based_fuzzy_suitability",
            "dataset_species_count": len(SPECIES),
            "weights": deepcopy(WEIGHTS),
            "weights_validated": False,
            "scoring_note": "Engineering weights and fuzzy tolerances require validation.",
            "missing_measurements": missing,
            "input_warnings": input_warnings,
            "climate_group": "not_evaluated_no_rainfall_or_climate_input",
            "future_ml_hook": "A separately trained predictor may consume validated observations later without changing this API.",
        },
        "disclaimer": (
            "This system compares supplied environmental ranges. It does not predict "
            "biological growth, survival, or site suitability by itself."
        ),
    }
