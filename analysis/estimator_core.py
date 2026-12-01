"""Logistic maximum-likelihood estimator of the 50 % threshold A50 and its Fisher standard error."""
import numpy as np
GRID = np.arange(-8, 8.0001, 0.01)
def p_succ(A, a50, s):
    return 1.0 / (1.0 + np.exp((A - a50) / s))
def mle(A, y, s, center):
    g = center + GRID
    P = np.clip(p_succ(A[None, :], g[:, None], s), 1e-9, 1 - 1e-9)
    ll = (y[None, :] * np.log(P) + (1 - y[None, :]) * np.log(1 - P)).sum(1)
    a = g[np.argmax(ll)]
    p = p_succ(A, a, s)
    se = 1 / np.sqrt(np.sum(p * (1 - p)) / s**2)
    return a, se
def mle_free(A, y):
    best = None
    for s in np.arange(0.2, 1.5, 0.01):
        a, _ = mle(A, y, s, np.median(A))
        P = np.clip(p_succ(A, a, s), 1e-9, 1 - 1e-9)
        ll = np.sum(y * np.log(P) + (1 - y) * np.log(1 - P))
        if best is None or ll > best[0]: best = (ll, a, s)
    return best[1], best[2]

