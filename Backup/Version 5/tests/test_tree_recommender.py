import math
import unittest

from tree_engine.dataset import SPECIES
from tree_engine.scoring import FUZZY_TOLERANCE, score_range
from tree_engine.validation import RecommendationInputError
from tree_recommender import evaluate_species, get_all_species, recommend_trees


IDEAL = {"ph": 6.1, "moisture": 60.0, "temperature": 27.0, "ec": 1.2}


class RecommendationTests(unittest.TestCase):
    def test_dataset_has_exactly_owner_supplied_species_count(self):
        self.assertEqual(len(get_all_species()), 13)
        self.assertEqual(set(SPECIES), {
            "narra", "molave", "ipil", "ilang-ilang", "degway", "tuai", "banaba",
            "talisay-gubat", "kamagong", "breadfruit", "bagras", "galip", "katmon",
        })

    def test_fully_inside_ranges(self):
        result = evaluate_species({"ph": 6.0, "moisture": 60, "temperature": 27, "ec": 1}, "narra")
        self.assertEqual(result["suitability_score"], 100.0)
        self.assertEqual(result["data_completeness"], 100.0)
        self.assertTrue(all(score == 100.0 for score in result["parameter_scores"].values()))

    def test_slightly_outside_has_partial_score(self):
        score = score_range(5.7, 5.8, 6.4, FUZZY_TOLERANCE["ph"])
        self.assertGreater(score, 0.0)
        self.assertLess(score, 100.0)

    def test_far_outside_is_zero(self):
        self.assertEqual(score_range(9.0, 5.8, 6.4, FUZZY_TOLERANCE["ph"]), 0.0)

    def test_missing_ec_reduces_completeness(self):
        result = evaluate_species({"ph": 6, "moisture": 60, "temperature": 27}, "narra")
        self.assertIsNone(result["parameter_scores"]["ec"])
        self.assertEqual(result["data_completeness"], 85.0)
        self.assertIn("ec", result["missing_parameters"])

    def test_missing_moisture_reduces_completeness(self):
        result = evaluate_species({"ph": 6, "temperature": 27, "ec": 1}, "narra")
        self.assertEqual(result["data_completeness"], 70.0)
        self.assertIsNone(result["parameter_scores"]["moisture"])

    def test_invalid_input_type(self):
        with self.assertRaises(RecommendationInputError):
            recommend_trees([6, 60, 27, 1])

    def test_non_numeric_values_are_missing(self):
        result = recommend_trees({"ph": "soil", "moisture": 50, "temperature": 25, "ec": 1})
        self.assertTrue(result["metadata"]["input_warnings"])
        self.assertIn("ph", result["metadata"]["missing_measurements"])

    def test_nan_and_infinite_are_ignored(self):
        result = recommend_trees({"ph": math.nan, "moisture": math.inf, "temperature": 25, "ec": 1})
        self.assertIn("ph", result["metadata"]["missing_measurements"])
        self.assertIn("moisture", result["metadata"]["missing_measurements"])

    def test_species_with_unknown_ec(self):
        result = evaluate_species(IDEAL, "degway")
        self.assertIsNone(result["parameter_scores"]["ec"])
        self.assertIn("ec", result["missing_parameters"])
        self.assertTrue(any("unknown" in warning.lower() for warning in result["warnings"]))

    def test_uncertain_breadfruit_ec_not_scored(self):
        result = evaluate_species(IDEAL, "breadfruit")
        self.assertIsNone(result["parameter_scores"]["ec"])
        self.assertTrue(any("ambiguous" in text.lower() for text in result["explanations"]))

    def test_ranking_returns_five_by_default_and_is_deterministic(self):
        first = recommend_trees(IDEAL)
        second = recommend_trees(IDEAL)
        self.assertEqual(len(first["recommendations"]), 5)
        self.assertEqual(first, second)
        scores = [item["suitability_score"] for item in first["recommendations"]]
        self.assertEqual(scores, sorted(scores, reverse=True))

    def test_exact_ties_follow_dataset_order(self):
        result = recommend_trees({})
        self.assertEqual([item["species_id"] for item in result["recommendations"]],
                         ["narra", "molave", "ipil", "ilang-ilang", "degway"])

    def test_explanations_match_scores(self):
        result = evaluate_species({"ph": 5.0, "moisture": 60, "temperature": 27, "ec": 1}, "narra")
        ph_text = next(text for text in result["explanations"] if text.startswith("Soil pH"))
        self.assertIn(f"{result['parameter_scores']['ph']:.2f}/100", ph_text)
        self.assertIn("outside", ph_text)

    def test_temperature_context_warning(self):
        result = evaluate_species(IDEAL, "narra")
        self.assertTrue(any("ambient air temperature" in warning for warning in result["warnings"]))
        self.assertIn("not a growth prediction or survival probability", result["model_disclaimer"].lower())

    def test_empty_sensor_input_returns_explicit_incomplete_error(self):
        result = recommend_trees({})
        self.assertEqual(result["status"], "error")
        self.assertTrue(all(item["data_completeness"] == 0 for item in result["recommendations"]))
        self.assertEqual(result["metadata"]["missing_measurements"],
                         ["ph", "moisture", "temperature", "ec"])

    def test_dataset_uncertainties_are_exposed(self):
        katmon = evaluate_species(IDEAL, "katmon")
        talisay = evaluate_species(IDEAL, "talisay-gubat")
        self.assertTrue(any("22–30%" in warning for warning in katmon["warnings"]))
        self.assertTrue(any("Terminalia catappa" in warning for warning in talisay["warnings"]))


if __name__ == "__main__":
    unittest.main()
