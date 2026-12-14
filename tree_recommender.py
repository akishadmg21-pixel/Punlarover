TREE_DATABASE = {
    "Tuai": {
        "scientific_name": "Bischofia javanica",
        "ranges": {
            "ph": (5.0, 8.0),
            "moisture": (25.0, 40.0),
            "temperature": (20.0, 30.0),
            "ec": (0.8, 1.8),
        },
    },
    "Ipil": {
        "scientific_name": "Intsia bijuga",
        "ranges": {
            "ph": (5.5, 6.5),
            "moisture": (20.0, 35.0),
            "temperature": (24.0, 28.0),
            "ec": (0.2, 1.0),
        },
    },
}


def recommend_tree(sample):
    """Return one closest tree match and its score."""

    scores = {}

    for species, tree in TREE_DATABASE.items():
        points = []

        for reading, (low, high) in tree["ranges"].items():
            value = sample.get(reading)

            # Skip missing or invalid readings.
            if value is None:
                continue

            try:
                value = float(value)
            except (TypeError, ValueError):
                continue

            # Score how closely the reading fits the range.
            width = high - low

            if low <= value <= high:
                score = 1.0
            else:
                distance = low - value if value < low else value - high
                score = max(0.0, 1.0 - distance / width)

            points.append(score)

        scores[species] = (
            sum(points) / len(points) * 100 if points else 0.0
        )

    # Return one species, using database order to break ties.
    winner = max(scores, key=scores.get)

    return {
        "species": winner,
        "scientific_name": TREE_DATABASE[winner]["scientific_name"],
        "score": round(scores[winner], 1),
        "all_scores": {
            name: round(score, 1)
            for name, score in scores.items()
        },
    }
