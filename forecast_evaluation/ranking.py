"""Top-basket evaluation for scores and realized excess returns from one quarter."""
from math import fsum, isfinite
from statistics import correlation


def top_weights(scores, count):
    if type(count) is not int or not 1 <= count <= len(scores):
        raise ValueError("Basket size must be between one and the number of scores.")
    if not all(isfinite(value) for value in scores):
        raise ValueError("Scores and returns must be finite.")
    cutoff = sorted(scores, reverse=True)[count - 1]
    shared = (count - sum(v > cutoff for v in scores)) / sum(v == cutoff for v in scores)
    return [1.0 if v > cutoff else shared if v == cutoff else 0.0 for v in scores]


def score_quarter(scores, actual, count):
    if len(scores) != len(actual):
        raise ValueError("Expected a realized excess return for every score.")
    weights = top_weights(scores, count)
    actual_top = top_weights(actual, count)
    return {"excess_pp": 100 * fsum(v * w for v, w in zip(actual, weights, strict=True)) / count,
            "top_overlap": sum(w * a for w, a in zip(weights, actual_top, strict=True)),
            "rank_correlation": correlation(scores, actual, method="ranked")
            if len(set(scores)) > 1 and len(set(actual)) > 1 else None}
