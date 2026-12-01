"""Calibration of the ADALM-Pluto TX attenuation steps with an R&S FSC3 spectrum analyzer (SCPI over LAN).

Prerequisites
  - Flowgraph pluto_tom_438.grc running (XML-RPC on port 8081).
  - FSC3 reachable over LAN (e.g. TCPIP0::192.168.0.10::inst0::INSTR); pip install pyvisa numpy
  - Pluto TX -> (optional 10 dB attenuator, improves the match) -> FSC3 RF input.

Usage
  python medir_att_fsc3.py --idn --recurso <VISA resource>   only reads *IDN? of the FSC3
  python medir_att_fsc3.py --recurso <res>                   sweep 8 to 20 dB, 0.5 dB step, up and down
  python medir_att_fsc3.py 4 24 0.5 --n 8 --rbw 300Hz --rlev -10 --recurso <res>

For each attenuation: sets the Pluto, waits, runs N single sweeps on the FSC3, reads the
peak marker and stores mean and standard deviation. Every 6 points the reference (14 dB)
is repeated to track drift. At the end, P = P0 - g*A is fitted and the scale error and
residuals are printed.
"""
import sys, time, csv, argparse, datetime
from xmlrpc.client import ServerProxy
import numpy as np
import pyvisa

ap = argparse.ArgumentParser()
ap.add_argument("ini", nargs="?", type=float, default=8.0)
ap.add_argument("fim", nargs="?", type=float, default=20.0)
ap.add_argument("passo", nargs="?", type=float, default=0.5)
ap.add_argument("--n", type=int, default=5, help="sweeps per point")
ap.add_argument("--ref", type=float, default=14.0, help="reference attenuation (dB)")
ap.add_argument("--espera", type=float, default=1.5, help="settling time after each change (s)")
ap.add_argument("--recurso", default="", help="VISA resource of the FSC3")
ap.add_argument("--rlev", type=float, default=0.0, help="FSC3 reference level (dBm)")
ap.add_argument("--rbw", default="1kHz", help="FSC3 resolution bandwidth, e.g. 300Hz")
ap.add_argument("--idn", action="store_true")
a = ap.parse_args()

# ---------- FSC3 ----------
rm = pyvisa.ResourceManager()
res = rm.list_resources()
print("VISA resources:", res)
rec = a.recurso or next((r for r in res if "0x0AAD" in r.upper()), None)  # 0x0AAD = Rohde & Schwarz
if rec is None:
    sys.exit("FSC3 not found. Pass --recurso TCPIP0::<ip>::inst0::INSTR.")
fsc = rm.open_resource(rec); fsc.timeout = 20000; fsc.read_termination = "\n"; fsc.write_termination = "\n"
print("Instrument:", fsc.query("*IDN?").strip())
if a.idn:
    sys.exit(0)

def cmd(s):
    fsc.write(s)
    err = fsc.query("SYST:ERR?").strip()
    if not err.startswith(("0", "+0")):
        print(f"  SCPI warning on '{s}': {err}")

cmd("*RST"); time.sleep(2)
cmd("INIT:CONT OFF")                 # single sweep, triggered by the script
cmd("FREQ:CENT 438MHz")
cmd("FREQ:SPAN 50kHz")
cmd(f"BAND:RES {a.rbw}")             # narrow RBW: noise floor well below the tone
cmd(f"DISP:WIND:TRAC:Y:RLEV {a.rlev}dBm")
cmd("CALC:MARK1 ON")

def ler(n):
    v = []
    for _ in range(n):
        fsc.write("INIT"); fsc.query("*OPC?")   # wait for the end of the sweep
        fsc.write("CALC:MARK1:MAX")
        v.append(float(fsc.query("CALC:MARK1:Y?")))
    return np.mean(v), np.std(v, ddof=1) if n > 1 else 0.0

# ---------- Pluto via XML-RPC ----------
fg = ServerProxy("http://localhost:8081")
fg.set_tx_on(1)

n = int(round((a.fim - a.ini) / a.passo)) + 1
pts = [round(a.ini + i * a.passo, 2) for i in range(n)]
seq = pts + pts[::-1]
nome = "cal_att_fsc3_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + ".csv"
linhas = []
with open(nome, "w", newline="") as f:
    w = csv.writer(f); w.writerow(["t_iso", "tipo", "att_dB", "p_dBm", "sd_dB", "n"])
    def medir(att, tipo):
        fg.set_att(att); time.sleep(a.espera)
        p, sd = ler(a.n)
        w.writerow([datetime.datetime.now().isoformat(timespec="seconds"), tipo, att, f"{p:.3f}", f"{sd:.3f}", a.n]); f.flush()
        print(f"{tipo:4s} att {att:6.2f} dB  ->  {p:8.3f} dBm  (sd {sd:.3f})")
        return p
    medir(a.ref, "ref")
    for i, att in enumerate(seq):
        linhas.append((att, medir(att, "pto")))
        if (i + 1) % 6 == 0:
            medir(a.ref, "ref")
    medir(a.ref, "ref")
    fg.set_tx_on(0); time.sleep(a.espera)
    p0, _ = ler(a.n)
    w.writerow([datetime.datetime.now().isoformat(timespec="seconds"), "piso", "", f"{p0:.3f}", "", a.n])
    print(f"noise floor (tone off): {p0:.2f} dBm")
fg.set_tx_on(1)

A = np.array([l[0] for l in linhas]); P = np.array([l[1] for l in linhas])
g, b = np.polyfit(A, P, 1)
r = P - (g * A + b)
print(f"\nFit P = {b:.3f} {g:+.4f}*A  ->  scale error {(-g - 1) * 100:+.2f} %")
print(f"residuals: rms {r.std():.3f} dB, max {np.abs(r).max():.3f} dB")
print("saved to", nome)
