"""Public API for the PunlaRover tree suitability engine."""

from .dataset import SPECIES
from .engine import evaluate_species, get_all_species, get_species_details, recommend_trees
from .validation import RecommendationInputError

__all__ = [
    "RecommendationInputError",
    "evaluate_species",
    "get_all_species",
    "get_species_details",
    "recommend_trees",
]
