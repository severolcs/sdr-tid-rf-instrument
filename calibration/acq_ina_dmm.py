#!/usr/bin/env python3
"""
acq_ina_dmm.py - simultaneous acquisition of the INA3221 (Nucleo serial port) and the Agilent 34401A (GPIB)

Usage (one file per load resistor and repetition):
    python acq_ina_dmm.py --label R330 --run 1 --dur 120 --port COM5
    python acq_ina_dmm.py --label R47  --run 1 --dur 120 --port /dev/ttyACM0 --gpib GPIB0::22::INSTR

Writes to ./data:
    <label>_run<n>_ina.csv  -> t_pc,t_ms,vsh_uV,vbus_mV,i_mA
    <label>_run<n>_dmm.csv  -> t_pc,i_A
    <label>_run<n>_meta.txt -> INA configuration (lines starting with '#'), 34401A settings and temperature

Both instruments use the same PC clock (time.time()) as time base.
Requires: pyserial, pyvisa (+ NI-VISA/NI-488.2 driver for the GPIB-USB-HS).
"""
import argparse, os, threading, time
import serial
import pyvisa

def ina_thread(port, baud, path, meta, stop):
    with serial.Serial(port, baud, timeout=0.5) as s, open(path, "w") as f:
        s.reset_input_buffer()
        f.write("t_pc,t_ms,vsh_uV,vbus_mV,i_mA\n")
        while not stop.is_set():
            line = s.readline().decode(errors="ignore").strip()
            t = time.time()
            if not line:
                continue
            if line.startswith("#"):
                meta.append(line)
                continue
            if line.count(",") == 3:
                f.write(f"{t:.4f},{line}\n")

def dmm_thread(res, nplc, path, meta, stop):
    rm = pyvisa.ResourceManager()
    d = rm.open_resource(res)
    d.timeout = 5000
    d.write("*RST")
    d.write("*CLS")                      # clear the error queue (and the ERROR annunciator)
    d.write("CONF:CURR:DC 0.1")          # fixed 100 mA range (no autorange)
    d.write(f"CURR:DC:NPLC {nplc}")
    d.write("ZERO:AUTO ON")
    d.write("TRIG:SOUR IMM")
    d.write("TRIG:DEL 0")
    # check that the multimeter accepted all settings
    errs = []
    while True:
        e = d.query("SYST:ERR?").strip()
        if e.startswith("+0") or e.startswith("0"):
            break
        errs.append(e)
    if errs:
        print("\n34401A reported error(s):", errs)
        meta.extend(f"# 34401A ERR {e}" for e in errs)
    meta.append(f"# 34401A IDN={d.query('*IDN?').strip()} range=0.1A NPLC={nplc} autozero=ON")
    with open(path, "w") as f:
        f.write("t_pc,i_A\n")
        while not stop.is_set():
            v = float(d.query("READ?"))
            t = time.time()              # time stamp at the end of the reading
            f.write(f"{t:.4f},{v:.9e}\n")
    d.close()

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--label", required=True, help="e.g. R3k3, R1k, R330, R100, R47, R47p")
    ap.add_argument("--run", type=int, default=1)
    ap.add_argument("--dur", type=float, default=120, help="duration in s")
    ap.add_argument("--port", required=True, help="Nucleo serial port")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--gpib", default="GPIB0::22::INSTR", help="22 is the factory address of the 34401A")
    ap.add_argument("--nplc", type=float, default=10, help="10 = lowest noise (~5 readings/s at 60 Hz)")
    ap.add_argument("--temp", default="", help="room temperature, e.g. 23.5")
    ap.add_argument("--out", default="data")
    a = ap.parse_args()

    os.makedirs(a.out, exist_ok=True)
    base = os.path.join(a.out, f"{a.label}_run{a.run}")
    meta, stop = [], threading.Event()
    th = [threading.Thread(target=ina_thread, args=(a.port, a.baud, base + "_ina.csv", meta, stop)),
          threading.Thread(target=dmm_thread, args=(a.gpib, a.nplc, base + "_dmm.csv", meta, stop))]
    t0 = time.time()
    for t in th: t.start()
    try:
        while time.time() - t0 < a.dur:
            time.sleep(1)
            print(f"\r{a.label} run{a.run}: {time.time()-t0:5.0f}/{a.dur:.0f} s", end="")
    except KeyboardInterrupt:
        pass
    stop.set()
    for t in th: t.join()
    with open(base + "_meta.txt", "w") as f:
        f.write(f"# label={a.label} run={a.run} start={time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(t0))} "
                f"dur_s={a.dur} temp_C={a.temp}\n")
        f.write("\n".join(meta) + "\n")
    print(f"\nOK: {base}_*.csv")

if __name__ == "__main__":
    main()
