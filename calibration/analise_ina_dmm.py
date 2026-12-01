#!/usr/bin/env python3
"""
analise_ina_dmm.py - agreement between the INA3221 and the 34401A

Usage:
    python analise_ina_dmm.py --data data
    python analise_ina_dmm.py --data data --step R47 R47p     # step of ~1-2 %

Outputs: table per level (mean, standard deviation, INA-DMM difference, DMM uncertainty),
regression INA = gain*DMM + offset, result of the load step and a summary sentence.
Writes resumo.csv and concordancia.png to the data folder.
"""
import argparse, glob, os, re
import numpy as np
import pandas as pd

# 34401A, DC current, 100 mA range, 1 year, 23 +- 5 degC: 0.050 % of reading + 0.005 % of range
# (check the data sheet of your instrument)
DMM_RDG, DMM_RNG, RANGE_A = 0.050e-2, 0.005e-2, 0.1
INA_LSB_mA = 0.4   # 40 uV / 0.1 ohm

def u_dmm_mA(i_mA):
    return (DMM_RDG * abs(i_mA) + DMM_RNG * RANGE_A * 1e3)

def load(data, trim_s):
    rows = []
    for fi in sorted(glob.glob(os.path.join(data, "*_ina.csv"))):
        m = re.match(r"(.+)_run(\d+)_ina\.csv", os.path.basename(fi))
        label, run = m.group(1), int(m.group(2))
        fd = fi.replace("_ina.csv", "_dmm.csv")
        ina, dmm = pd.read_csv(fi), pd.read_csv(fd)
        # common time window, discarding trim_s at the start and at the end
        t0 = max(ina.t_pc.min(), dmm.t_pc.min()) + trim_s
        t1 = min(ina.t_pc.max(), dmm.t_pc.max()) - trim_s
        ina = ina[(ina.t_pc >= t0) & (ina.t_pc <= t1)]
        dmm = dmm[(dmm.t_pc >= t0) & (dmm.t_pc <= t1)]
        i_ina, i_dmm = ina.i_mA.to_numpy(), dmm.i_A.to_numpy() * 1e3
        rows.append(dict(label=label, run=run, n_ina=len(i_ina), n_dmm=len(i_dmm),
                         ina_mean=i_ina.mean(), ina_std=i_ina.std(ddof=1),
                         dmm_mean=i_dmm.mean(), dmm_std=i_dmm.std(ddof=1),
                         vbus_mean_mV=ina.vbus_mV.mean()))
    df = pd.DataFrame(rows)
    df["diff_mA"] = df.ina_mean - df.dmm_mean
    df["diff_pct"] = 100 * df.diff_mA / df.dmm_mean
    df["u_dmm_mA"] = df.dmm_mean.apply(u_dmm_mA)
    return df

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default="data")
    ap.add_argument("--trim", type=float, default=5, help="seconds discarded at start/end")
    ap.add_argument("--step", nargs=2, metavar=("BASE", "PARALLEL"))
    a = ap.parse_args()

    df = load(a.data, a.trim)
    pd.set_option("display.width", 160)
    print("\n=== Per resistor and repetition (mA) ===")
    print(df.round(4).to_string(index=False))

    # summary per level: mean over repetitions, standard deviation between repetitions
    lv = df.groupby("label").agg(dmm=("dmm_mean", "mean"), ina=("ina_mean", "mean"),
                                 diff=("diff_mA", "mean"), diff_sd_runs=("diff_mA", "std"),
                                 ina_noise=("ina_std", "mean"), n_runs=("run", "count"),
                                 u_dmm=("u_dmm_mA", "mean")).sort_values("dmm")
    lv["diff_pct"] = 100 * lv["diff"] / lv["dmm"]
    print("\n=== Per level (mean of repetitions) ===")
    print(lv.round(4).to_string())
    lv.to_csv(os.path.join(a.data, "resumo.csv"))

    # regression (excludes the parallel-load step level, if any, to avoid counting it twice)
    reg = lv.drop(index=[a.step[1]] if a.step else [], errors="ignore")
    g, off = np.polyfit(reg.dmm, reg.ina, 1)
    res = reg.ina - (g * reg.dmm + off)
    print(f"\nRegression INA = {g:.5f}*DMM {off:+.4f} mA   (gain error {100*(g-1):+.3f} %, "
          f"max residual {np.abs(res).max():.3f} mA)")
    print(f"Max difference |INA-DMM| = {np.abs(lv['diff']).max():.3f} mA; "
          f"INA noise (standard deviation per sample) up to {lv.ina_noise.max():.3f} mA; LSB = {INA_LSB_mA} mA")

    if a.step:
        b, p = a.step
        db = 100 * (lv.loc[p, "dmm"] / lv.loc[b, "dmm"] - 1)
        ib = 100 * (lv.loc[p, "ina"] / lv.loc[b, "ina"] - 1)
        print(f"\nStep {b}->{p}: DMM {db:+.3f} %, INA {ib:+.3f} %, difference {ib-db:+.3f} p.p.")

    imin, imax = lv.dmm.min(), lv.dmm.max()
    print("\n=== Summary ===")
    print(f"Against the 34401A, the INA3221 readings agreed within "
          f"{np.abs(lv['diff']).max():.2f} mA from {imin:.1f} to {imax:.0f} mA "
          f"(gain error {100*(g-1):+.2f}%, offset {off:+.2f} mA).")

    try:
        import matplotlib; matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(9, 3.5))
        ax[0].plot(df.dmm_mean, df.ina_mean, "o", ms=4)
        x = np.linspace(0, imax * 1.05, 10)
        ax[0].plot(x, x, "k--", lw=0.8, label="y = x")
        ax[0].set(xlabel="34401A (mA)", ylabel="INA3221 (mA)"); ax[0].legend()
        ax[1].errorbar(lv.dmm, lv["diff"], yerr=lv.u_dmm, fmt="o", capsize=3, label="mean +- U(34401A)")
        ax[1].scatter(df.dmm_mean, df.diff_mA, s=8, alpha=0.5, label="repetitions")
        ax[1].axhline(0, color="k", lw=0.8)
        ax[1].axhspan(-INA_LSB_mA / 2, INA_LSB_mA / 2, alpha=0.15, label="+-1/2 LSB")
        ax[1].set(xscale="log", xlabel="34401A (mA)", ylabel="INA - 34401A (mA)"); ax[1].legend(fontsize=7)
        fig.tight_layout(); fig.savefig(os.path.join(a.data, "concordancia.png"), dpi=200)
        print(f"\nFigure: {os.path.join(a.data, 'concordancia.png')}")
    except ImportError:
        pass

if __name__ == "__main__":
    main()
