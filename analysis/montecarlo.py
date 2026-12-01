"""Monte Carlo check of the staircase + logistic ML estimator of A50.

Simulates the 1-up/1-down staircase on the SDR attenuation (0.5 dB steps,
15 test packets per minute) with a logistic success probability of width s,
and reports bias, standard deviation and the mean Fisher prediction for
several window lengths.

    python montecarlo.py --s 0.58 --runs 1500
"""
import argparse
import numpy as np
from estimator_core import p_succ, mle

ap = argparse.ArgumentParser()
ap.add_argument("--s", type=float, default=0.58, help="logistic width (dB)")
ap.add_argument("--runs", type=int, default=1500)
ap.add_argument("--ppm", type=int, default=15, help="test packets per minute")
ap.add_argument("--step", type=float, default=0.5, help="staircase step (dB)")
ap.add_argument("--seed", type=int, default=1)
a = ap.parse_args()
rng = np.random.default_rng(a.seed)


def staircase(n, start):
    A = np.empty(n); y = np.empty(n); x = start
    for i in range(n):
        A[i] = x
        y[i] = rng.random() < p_succ(x, 0.0, a.s)
        x += a.step if y[i] else -a.step
    return A, y


for wmin in (1, 2, 5, 10, 20):
    n = wmin * a.ppm
    est, ses = [], []
    for _ in range(a.runs):
        A, y = staircase(n + 30, rng.normal(0, 0.5))
        e, se = mle(A[30:], y[30:], a.s, 0.0)
        est.append(e); ses.append(se)
    print(f"{wmin:2d} min: bias {np.mean(est):+.3f} dB, sd {np.std(est):.3f} dB, Fisher {np.mean(ses):.3f} dB")
