"""Backward-compatible public interface for the tree suitability engine.

New code should prefer ``recommend_trees`` and its structured result.  The
legacy ``recommend_tree`` helper remains for existing backend callers.
"""

from tree_engine import (
    RecommendationInputError,
    evaluate_species,
    get_all_species,
    get_species_details,
    recommend_trees,
)
from tree_engine.dataset import PARAMETER_METADATA, SPECIES, WEIGHTS

TREE_DATABASE = SPECIES


def recommend_tree(sample):
    """Return the highest-ranked candidate in the legacy compact shape."""
    result = recommend_trees(sample, top_n=len(SPECIES))
    if result["status"] != "success" or not result["recommendations"]:
        return {
            "species": None,
            "scientific_name": None,
            "score": None,
            "all_scores": {},
            "warnings": result["metadata"]["input_warnings"],
        }
    winner = result["recommendations"][0]
    return {
        "species": winner["common_name"],
        "scientific_name": winner["scientific_name"],
        "score": winner["suitability_score"],
        "species_id": winner["species_id"],
        "all_scores": {
            item["common_name"]: item["suitability_score"]
            for item in result["recommendations"]
        },
        "recommendations": result["recommendations"],
        "metadata": result["metadata"],
        "explanations": winner["explanations"],
        "warnings": winner["warnings"],
    }


__all__ = [
    "RecommendationInputError",
    "evaluate_species",
    "get_all_species",
    "get_species_details",
    "recommend_tree",
    "recommend_trees",
]
