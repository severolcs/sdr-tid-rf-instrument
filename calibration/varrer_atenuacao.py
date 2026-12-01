"""Manual sweep of the ADALM-Pluto TX attenuation over XML-RPC (flowgraph pluto_tom_438.grc running).

At each step the script sets the attenuation, waits and asks for the reading of the
spectrum analyzer or power meter (type it in dBm). Everything is saved to a CSV file.
Usage:  python3 varrer_atenuacao.py            (default sweep 8 to 20 dB, 0.5 dB step)
        python3 varrer_atenuacao.py 4 24 0.25  (start, stop, step in dB)
"""
import sys, time, csv, datetime
from xmlrpc.client import ServerProxy

ini, fim, passo = (float(x) for x in sys.argv[1:4]) if len(sys.argv) >= 4 else (8.0, 20.0, 0.5)
ESPERA_S = 2.0
fg = ServerProxy("http://localhost:8081")

nome = "varredura_att_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + ".csv"
n = int(round((fim - ini) / passo)) + 1
seq = [round(ini + i * passo, 2) for i in range(n)]
seq = seq + seq[::-1]  # up and down: reveals hysteresis or drift

with open(nome, "w", newline="") as f:
    w = csv.writer(f); w.writerow(["t_iso", "att_programada_dB", "p_medida_dBm"])
    fg.set_tx_on(1)
    for a in seq:
        fg.set_att(a); time.sleep(ESPERA_S)
        s = input(f"att = {a:6.2f} dB  ->  measured power (dBm, Enter to skip): ").strip().replace(",", ".")
        w.writerow([datetime.datetime.now().isoformat(timespec="seconds"), a, s]); f.flush()
    fg.set_tx_on(0)
    s = input("Tone off -> noise floor (dBm): ").strip().replace(",", ".")
    w.writerow([datetime.datetime.now().isoformat(timespec="seconds"), "off", s])
print("saved to", nome)
