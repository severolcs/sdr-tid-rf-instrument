#!/usr/bin/env python3
"""
PoC8 - Real-time sensitivity analysis of the Si4468 RX (TID).

Reads one or more ciclo_*.csv files written by ciclo_txrx.py with --escada and/or --varredura and estimates,
in sliding time (or dose) windows, the reception threshold by maximum likelihood:

    P(success | A) = 1 / (1 + exp((A - A50) / s))        A = Pluto TX attenuation (dB)

  - s (slope of the "waterfall") is fitted once with all the data (or fixed with --s);
  - in each window only A50 is fitted (more robust with few packets) and the standard error comes
    from the Fisher information;
  - A90 (10 % PER) = A50 - s*ln(9).
Approximate sensitivity in dBm = RSSI of the reference cycles (approx. dBm) - (A - atten_ref).
The quantity of interest is the CHANGE dA50 relative to the baseline of the same board.

Dose: --feixe "17:17:00-18:05:39@73.06" (start-end@krad(Si)/h), may be repeated for several
phases. The dose of each packet is the integral of the phases up to its time stamp.

Usage:
  python analisar_sensibilidade.py ciclo_20261125_*.csv --janela-min 5 \
         --feixe "09:30-13:30@23.86" --png sens_placa02.png --csv sens_placa02.csv
Offline analysis (can also be run during the campaign, on the CSV being written).
"""
import argparse
import glob
import math
import sys
from datetime import datetime

import numpy as np
import pandas as pd


def p_sucesso(A, a50, s):
    z = np.clip((A - a50) / s, -50, 50)
    return 1.0 / (1.0 + np.exp(z))


def nll(A, y, a50, s):
    p = np.clip(p_sucesso(A, a50, s), 1e-9, 1 - 1e-9)
    return -np.sum(y * np.log(p) + (1 - y) * np.log(1 - p))


def ajustar(A, y, s=None, a_grade=None):
    """Grid-search MLE (robust, no dependencies). Returns a50, s, standard error of a50."""
    if a_grade is None:
        a_grade = np.arange(A.min() - 5, A.max() + 5, 0.02)
    s_grade = [s] if s else np.arange(0.2, 4.0, 0.02)
    melhor = (np.inf, None, None)
    for ss in s_grade:
        v = np.array([nll(A, y, a, ss) for a in a_grade])
        k = int(v.argmin())
        if v[k] < melhor[0]:
            melhor = (v[k], a_grade[k], ss)
    _, a50, ss = melhor
    p = p_sucesso(A, a50, ss)
    info = np.sum(p * (1 - p)) / ss ** 2
    ep = 1 / math.sqrt(info) if info > 0 else float("nan")
    return a50, ss, ep


def dose_krad(t, fases):
    """t: epoch (array); phases: [(t_start, t_end, krad/h)]"""
    d = np.zeros_like(t, dtype=float)
    for ti, tf, taxa in fases:
        d += np.clip(np.minimum(t, tf) - ti, 0, None) / 3600.0 * taxa
    return d


def ler_fases(textos, dia):
    fases = []
    for txt in textos or []:
        faixa, taxa = txt.split("@")
        hi, hf = faixa.split("-")

        def ep(h):
            fmt = "%H:%M:%S" if h.count(":") == 2 else "%H:%M"
            hh = datetime.strptime(h, fmt).time()
            return datetime.combine(dia, hh).timestamp()
        fases.append((ep(hi), ep(hf), float(taxa)))
    return fases


def main():
    ap = argparse.ArgumentParser(description="RX sensitivity vs time/dose (PoC8)")
    ap.add_argument("arquivos", nargs="+")
    ap.add_argument("--janela-min", type=float, default=5.0, help="window width (min)")
    ap.add_argument("--passo-min", type=float, default=1.0, help="window step (min)")
    ap.add_argument("--min-pacotes", type=int, default=30, help="minimum packets per window")
    ap.add_argument("--s", type=float, default=None, help="fix the slope s (dB)")
    ap.add_argument("--feixe", action="append", help='beam phase "HH:MM-HH:MM@krad/h" (repeatable)')
    ap.add_argument("--base-min", type=float, default=None,
                    help="initial minutes used as baseline (default: everything before the beam)")
    ap.add_argument("--csv", default="sensibilidade.csv")
    ap.add_argument("--png", default="sensibilidade.png")
    a = ap.parse_args()

    # the Windows shell does not expand "ciclo_*.csv": expand it here
    arqs = sorted({f for padrao in a.arquivos for f in (glob.glob(padrao) or [padrao])})
    print("files:", ", ".join(arqs))
    d = pd.concat([pd.read_csv(f) for f in arqs], ignore_index=True)
    d = d.sort_values("t_epoch").reset_index(drop=True)
    if "rx_modo" not in d:
        sys.exit("the files have no rx_modo column: run ciclo_txrx.py with --escada/--varredura")
    d["rx_modo"] = d["rx_modo"].fillna("")
    teste = d[d.rx_modo.isin(["esc", "varr"]) & d.rx_atten_db.notna()].copy()
    ref = d[d.rx_modo == "ref"]
    if len(teste) < a.min_pacotes:
        sys.exit(f"only {len(teste)} staircase/sweep packets: too few to fit")
    A, y = teste.rx_atten_db.to_numpy(float), teste.rx_sucesso.to_numpy(float)

    dia = datetime.fromtimestamp(d.t_epoch.iloc[0]).date()
    fases = ler_fases(a.feixe, dia)
    t_feixe = min(f[0] for f in fases) if fases else None

    # ---- global slope (baseline) ----
    if a.base_min is not None:
        mb = teste.t_epoch < teste.t_epoch.iloc[0] + 60 * a.base_min
    elif t_feixe:
        mb = teste.t_epoch < t_feixe
    else:
        mb = np.ones(len(teste), bool)
    mb = np.asarray(mb, bool)
    if mb.sum() < a.min_pacotes:
        mb = np.ones(len(teste), bool)
    a50_b, s_g, ep_b = ajustar(A[mb], y[mb], a.s)
    print(f"Baseline: A50 = {a50_b:.2f} ± {ep_b:.2f} dB, s = {s_g:.2f} dB, "
          f"A90 (10 % PER) = {a50_b - s_g * math.log(9):.2f} dB  ({int(mb.sum())} packets)")

    rssi_ref = ref.rx_rssi_dbm_aprox.median() if len(ref) else float("nan")
    atten_ref = ref.rx_atten_db.median() if len(ref) else 0.0

    # ---- sliding windows ----
    t = teste.t_epoch.to_numpy()
    w, p = 60 * a.janela_min, 60 * a.passo_min
    res = []
    tc = t[0] + w / 2
    while tc <= t[-1] - w / 2 + 1e-6:
        m = (t >= tc - w / 2) & (t < tc + w / 2)
        if m.sum() >= a.min_pacotes:
            a50, _, ep = ajustar(A[m], y[m], s_g)
            res.append({"t_epoch": tc, "n": int(m.sum()), "A50_dB": round(a50, 2), "ep_dB": round(ep, 2),
                        "A90_dB": round(a50 - s_g * math.log(9), 2), "dA50_dB": round(a50 - a50_b, 2),
                        "sucesso_%": round(100 * y[m].mean(), 1)})
        tc += p
    r = pd.DataFrame(res)
    if r.empty:
        sys.exit("no window with enough packets: increase --janela-min")
    r["t_iso"] = [datetime.fromtimestamp(x).isoformat(timespec="seconds") for x in r.t_epoch]
    r["sens90_dBm_aprox"] = (rssi_ref - (r.A90_dB - atten_ref)).round(1)
    if fases:
        r["dose_krad"] = dose_krad(r.t_epoch.to_numpy(), fases).round(2)
    # measurement noise: spread of the baseline windows (sets the smallest detectable degradation)
    rb = r[r.t_epoch < (t_feixe if t_feixe else r.t_epoch.max() + 1)]
    if len(rb) >= 3:
        sd = rb.A50_dB.std()
        print(f"Stability without beam: window spread = {sd:.2f} dB -> "
              f"detectable degradation (3σ) ≈ {3 * sd:.2f} dB")
    r.to_csv(a.csv, index=False)
    print(f"{len(r)} windows -> {a.csv}")

    # ---- figure ----
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    usar_dose = bool(fases)
    eixo = (lambda tt: dose_krad(np.asarray(tt, float), fases)) if usar_dose else \
        (lambda tt: (np.asarray(tt, float) - d.t_epoch.iloc[0]) / 60)
    rot = "Accumulated dose (krad(Si))" if usar_dose else "Time since start (min)"
    cor, cor2, cinza = "#2a6f97", "#c0504d", "#8a8a8a"

    fig, ax = plt.subplots(4, 1, figsize=(10, 12), sharex=False,
                           gridspec_kw={"height_ratios": [2.2, 1.6, 1.2, 1.6]})
    # 1) threshold
    x = eixo(r.t_epoch)
    ax[0].fill_between(x, r.dA50_dB - 2 * r.ep_dB, r.dA50_dB + 2 * r.ep_dB, color=cor, alpha=0.2, lw=0)
    ax[0].plot(x, r.dA50_dB, color=cor, lw=2, label="ΔA50 (window)")
    ax[0].axhline(0, color=cinza, lw=1)
    ax[0].set_ylabel("Threshold change (dB)\n(negative = sensitivity loss)")
    ax[0].set_title(f"RX sensitivity - baseline A50 = {a50_b:.2f} dB attenuation, s = {s_g:.2f} dB")
    ax[0].set_xlabel(rot)
    ax[0].grid(alpha=0.3)
    # 2) staircase
    tt = eixo(teste.t_epoch)
    ok = teste.rx_sucesso == 1
    ax[1].plot(tt, teste.rx_atten_db, color=cinza, lw=0.8)
    ax[1].scatter(tt[ok.to_numpy()], teste.rx_atten_db[ok], s=10, color=cor, label="received", zorder=3)
    ax[1].scatter(tt[~ok.to_numpy()], teste.rx_atten_db[~ok], s=10, color=cor2, label="lost/error", zorder=3)
    ax[1].set_ylabel("Pluto TX attenuation (dB)")
    ax[1].set_xlabel(rot)
    ax[1].legend(loc="lower left", fontsize=8)
    ax[1].grid(alpha=0.3)
    # 3) Si4468 TX measured by the Pluto, and temperature
    xt = eixo(d.t_epoch)
    ax[2].plot(xt, d.rf_rssi_dbfs - d.rf_rssi_dbfs.iloc[:20].median(), color=cor, lw=1, label="Δ TX power (dB)")
    ax[2].set_ylabel("Δ TX power (dB)")
    ax2 = ax[2].twinx()
    ax2.plot(xt, d.tx_temp_C, color=cor2, lw=1)
    ax2.set_ylabel("Si4468 temp. (°C)", color=cor2)
    ax[2].set_xlabel(rot)
    ax[2].grid(alpha=0.3)
    # 4) PER curves of the sweeps
    v = teste[teste.rx_modo == "varr"].copy()
    if len(v):
        v["grupo"] = (v.t_epoch.diff() > 120).cumsum()
        cm = plt.get_cmap("viridis")
        ng = v.grupo.nunique()
        for k, (gid, gg) in enumerate(v.groupby("grupo")):
            per = 100 * (1 - gg.groupby("rx_atten_db").rx_sucesso.mean())
            etq = datetime.fromtimestamp(gg.t_epoch.iloc[0]).strftime("%H:%M")
            if usar_dose:
                etq += f" ({dose_krad(np.array([gg.t_epoch.iloc[0]]), fases)[0]:.1f} krad)"
            ax[3].plot(per.index, per.values, "o-", color=cm(k / max(1, ng - 1)), label=etq, ms=4)
        ax[3].legend(fontsize=8)
    Ag = np.linspace(A.min() - 2, A.max() + 2, 200)
    ax[3].plot(Ag, 100 * (1 - p_sucesso(Ag, a50_b, s_g)), "--", color=cinza, label="baseline fit")
    ax[3].set_xlabel("Pluto TX attenuation (dB)")
    ax[3].set_ylabel("PER (%)")
    ax[3].set_title("PER curves (sweeps)")
    ax[3].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(a.png, dpi=130)
    print(f"figure -> {a.png}")


if __name__ == "__main__":
    main()
