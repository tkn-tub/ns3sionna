"""Stage-6 KPI library: distribution summaries, fairness and confidence intervals.

Contract is fixed by tests/stage6/test_kpis.py (do not modify its assertions):

* ``empirical_cdf(x) -> (xs, ps)`` -- sorted support ``xs`` (unique, ascending)
  and the empirical CDF values ``ps`` at those points, ``ps[-1] == 1.0``.
* ``jain_fairness(x)`` -- Jain's fairness index
  ``(sum x)^2 / (n * sum x^2)``; 1.0 for perfectly equal, 1/n for one non-zero.
* ``confidence_interval(x, level)`` -- two-sided confidence interval for the
  mean of ``x`` using the Student-t distribution with ``ddof = 1``; matches
  ``scipy.stats.t.interval(level, n - 1, loc=mean, scale=sem)`` within
  ``rel = 1e-6`` (verified bitwise against scipy 1.18.1 on ai1).

Only numpy/scipy are required at import time (the contract test imports this
module without a GPU, ns-3 or a running server). Matplotlib is used by the
Stage-6 baseline plotting script, not here.
"""
from __future__ import annotations

import numpy as np
from scipy import stats

__all__ = ["empirical_cdf", "jain_fairness", "confidence_interval"]


def empirical_cdf(x) -> tuple[np.ndarray, np.ndarray]:
    """Empirical cumulative distribution function of the samples ``x``.

    Returns ``(xs, ps)`` where ``xs`` is the sorted support (unique values of
    ``x`` in ascending order) and ``ps[i] = P(X <= xs[i])`` is the fraction of
    samples at or below ``xs[i]``. ``ps`` is non-decreasing and ``ps[-1] == 1.0``.

    Parameters
    ----------
    x : array-like
        One-dimensional sample (e.g. per-STA throughputs). NaNs are rejected.

    Returns
    -------
    (xs, ps) : tuple of numpy.ndarray
        Sorted support and the matching cumulative probabilities.
    """
    x = np.asarray(x, dtype=float).ravel()
    if x.size == 0:
        raise ValueError("empirical_cdf needs at least one sample")
    if not np.all(np.isfinite(x)):
        raise ValueError("empirical_cdf received non-finite samples")
    xs = np.sort(np.unique(x))
    # P(X <= xs[i]) = #{samples <= xs[i]} / n; searchsorted right on the sorted
    # samples counts how many are <= each support value.
    x_sorted = np.sort(x)
    ps = np.searchsorted(x_sorted, xs, side="right") / x.size
    return xs, ps


def jain_fairness(x) -> float:
    """Jain's fairness index of the non-negative quantities ``x``.

    ``J(x) = (sum_i x_i)^2 / (n * sum_i x_i^2)``. ``J == 1.0`` when all entries
    are equal, ``J == 1/n`` when exactly one entry is non-zero (e.g. 0.25 for
    ``[1, 0, 0, 0]``). Undefined (raises) for the all-zero input.
    """
    x = np.asarray(x, dtype=float).ravel()
    if x.size == 0:
        raise ValueError("jain_fairness needs at least one entry")
    if not np.all(np.isfinite(x)):
        raise ValueError("jain_fairness received non-finite entries")
    if np.any(x < 0):
        raise ValueError("jain_fairness expects non-negative entries")
    denom = float(np.sum(x * x))
    if denom == 0.0:
        raise ValueError("jain_fairness is undefined for an all-zero input")
    return float(np.sum(x) ** 2 / (x.size * denom))


def confidence_interval(x, level: float) -> tuple[float, float]:
    """Two-sided confidence interval for the mean of ``x`` (Student-t, ddof=1).

    ``confidence_interval(x, level)`` returns ``(lo, hi)`` with

        lo, hi = mean +- t.ppf((1 + level) / 2, n - 1) * sem(x),

    where ``sem(x) = std(x, ddof=1) / sqrt(n)``. This matches
    ``scipy.stats.t.interval(level, n - 1, loc=mean, scale=sem)`` to machine
    precision (scipy 1.18.1: ``sem`` defaults to ``ddof=1``).

    Parameters
    ----------
    x : array-like
        Sample of at least two finite values.
    level : float
        Confidence level in ``(0, 1)`` (e.g. 0.95 for a 95% CI).
    """
    x = np.asarray(x, dtype=float).ravel()
    if x.size < 2:
        raise ValueError("confidence_interval needs at least two samples")
    if not np.all(np.isfinite(x)):
        raise ValueError("confidence_interval received non-finite samples")
    if not (0.0 < level < 1.0):
        raise ValueError("level must be in the open interval (0, 1)")
    n = x.size
    df = n - 1
    mean = float(np.mean(x))
    sem = float(stats.sem(x))  # ddof=1 by default in scipy >= 1.10
    t_crit = float(stats.t.ppf(0.5 * (1.0 + level), df))
    return (mean - t_crit * sem, mean + t_crit * sem)