"""Owner-supplied Philippine tree soil-compatibility reference records.

The ranges describe supplied environmental requirements, not validated growth
observations. References remain null unless a source was actually supplied.
"""

from typing import Any, Dict


PARAMETER_KEYS = ("ph", "moisture", "temperature", "ec")

PARAMETER_METADATA: Dict[str, Dict[str, Any]] = {
    "ph": {
        "label": "Soil pH",
        "unit": "pH",
        "measurement_context": "soil_sensor",
        "validation_status": "requires_source_verification",
    },
    "moisture": {
        "label": "Soil moisture",
        "unit": "%",
        "measurement_context": "soil_sensor",
        "validation_status": "measurement_method_requires_verification",
    },
    "temperature": {
        "label": "Soil temperature",
        "unit": "°C",
        "measurement_context": "soil_sensor",
        "dataset_context": "Some supplied ranges may describe ambient air temperature.",
        "validation_status": "ambient_vs_soil_context_requires_verification",
    },
    "ec": {
        "label": "Electrical conductivity",
        "unit": "dS/m",
        "measurement_context": "soil_sensor_converted",
        "validation_status": "sensor_calibration_and_measurement_method_require_verification",
    },
}


def _range(low: float, high: float, note: str = "") -> Dict[str, Any]:
    record = {"kind": "range", "low": low, "high": high}
    if note:
        record["note"] = note
    return record


def _maximum(value: float, note: str = "") -> Dict[str, Any]:
    record = {"kind": "maximum", "maximum": value}
    if note:
        record["note"] = note
    return record


def _uncertain_threshold(value: float) -> Dict[str, Any]:
    return {
        "kind": "uncertain_threshold",
        "threshold": value,
        "note": "Supplied without an explicit inequality; do not treat as an exact optimum or verified maximum.",
    }


SPECIES: Dict[str, Dict[str, Any]] = {
    "narra": {
        "common_name": "Narra", "scientific_name": "Pterocarpus indicus",
        "ranges": {"ph": _range(5.8, 6.4), "moisture": _range(50.0, 70.0),
                   "temperature": _range(22.0, 32.0), "ec": _maximum(2.0)},
        "references": [], "warnings": [],
    },
    "molave": {
        "common_name": "Molave", "scientific_name": "Vitex parviflora",
        "ranges": {"ph": _range(6.0, 8.0), "moisture": _range(50.0, 70.0),
                   "temperature": _range(22.0, 32.0), "ec": _maximum(2.0)},
        "references": [], "warnings": [],
    },
    "ipil": {
        "common_name": "Ipil", "scientific_name": "Intsia bijuga",
        "ranges": {"ph": _range(5.5, 6.5), "moisture": _range(25.0, 45.0),
                   "temperature": _range(22.0, 28.0), "ec": _maximum(4.0)},
        "references": [], "warnings": [],
    },
    "ilang-ilang": {
        "common_name": "Ilang-ilang", "scientific_name": "Cananga odorata",
        "ranges": {"ph": _range(5.0, 6.5), "moisture": _range(25.0, 45.0),
                   "temperature": _range(20.0, 30.0), "ec": _maximum(4.0)},
        "references": [], "warnings": [],
    },
    "degway": {
        "common_name": "Degway", "scientific_name": "Saurauia bontocensis",
        "ranges": {"ph": _range(3.0, 6.2), "moisture": _range(1.0, 8.0),
                   "temperature": _range(19.9, 26.2), "ec": None},
        "references": [],
        "warnings": ["The supplied moisture range is notably different from the other species and is preserved exactly for verification.",
                     "EC requirements are unknown; no EC suitability score is assigned."],
    },
    "tuai": {
        "common_name": "Tuai", "scientific_name": "Bischofia javanica",
        "ranges": {"ph": _range(5.0, 8.0), "moisture": _range(25.0, 40.0),
                   "temperature": _range(20.0, 30.0), "ec": _range(0.8, 1.8)},
        "references": [], "warnings": [],
    },
    "banaba": {
        "common_name": "Banaba", "scientific_name": "Lagerstroemia speciosa",
        "ranges": {"ph": _range(5.5, 6.5), "moisture": _range(25.0, 40.0),
                   "temperature": _range(25.0, 28.0), "ec": _maximum(2.0)},
        "references": [], "warnings": [],
    },
    "talisay-gubat": {
        "common_name": "Talisay Gubat", "scientific_name": "Terminalia copelandii",
        "ranges": {"ph": _range(5.5, 7.5), "moisture": _range(20.0, 35.0),
                   "temperature": _range(21.0, 32.0), "ec": _maximum(2.0)},
        "references": [],
        "warnings": ["Scientific-name/source discrepancy: Terminalia copelandii is listed, while the cited material reportedly refers to Terminalia catappa; verify before relying on it."],
    },
    "kamagong": {
        "common_name": "Kamagong", "scientific_name": "Diospyros blancoi / Diospyros philippinensis",
        "ranges": {"ph": _range(5.5, 6.5), "moisture": _range(25.0, 40.0),
                   "temperature": _range(24.0, 30.0), "ec": _range(0.2, 2.0)},
        "references": [], "warnings": [],
    },
    "breadfruit": {
        "common_name": "Breadfruit", "scientific_name": "Artocarpus altilis",
        "ranges": {"ph": _range(5.5, 6.5), "moisture": _range(20.0, 35.0),
                   "temperature": _range(21.0, 33.0), "ec": _uncertain_threshold(4.0)},
        "references": [],
        "warnings": ["The supplied EC value has no inequality operator and is conservatively left unevaluated as an uncertain threshold."],
    },
    "bagras": {
        "common_name": "Bagras", "scientific_name": "Eucalyptus deglupta",
        "ranges": {"ph": _range(5.5, 7.5), "moisture": _range(20.0, 35.0),
                   "temperature": _range(24.0, 32.0), "ec": _maximum(4.0)},
        "references": [], "warnings": [],
    },
    "galip": {
        "common_name": "Galip", "scientific_name": "Canarium indicum",
        "ranges": {"ph": _range(6.0, 7.5), "moisture": _range(20.0, 35.0),
                   "temperature": _range(22.0, 28.0), "ec": _maximum(2.0)},
        "references": [], "warnings": [],
    },
    "katmon": {
        "common_name": "Katmon", "scientific_name": "Dillenia philippinensis",
        "ranges": {"ph": _range(5.5, 6.5), "moisture": _range(25.0, 40.0),
                   "temperature": _range(22.0, 30.0), "ec": _range(0.2, 2.0)},
        "references": [],
        "warnings": ["Temperature was supplied as 22–30% and corrected to 22–30 °C only for use pending project-owner/source verification."],
    },
}

WEIGHTS = {"ph": 0.30, "moisture": 0.30, "temperature": 0.25, "ec": 0.15}
