#!/usr/bin/env python3
"""
DC current reading from the Agilent/HP 34401A over GPIB (NI GPIB-USB-HS) with PyVISA.

Requirements (Windows):
  1. NI-488.2 driver (includes NI-VISA) installed -> the GPIB-USB-HS must show up in NI MAX.
  2. pip install pyvisa
  3. On the 34401A: I/O menu -> GPIB interface, address (default 22).
  4. Leads: COM (LO) and I (3 A). Check the Front/Rear switch on the panel.

Modes:
  continuo : readings triggered by the PC in a loop (READ?), each one time-stamped.
  externo  : the DMM waits for pulses on the Ext Trig input (rear BNC, TTL, falling edge)
             and takes N readings per pulse; the PC fetches the batch with FETC?.

Examples:
  python ler_34401a.py --listar
  python ler_34401a.py --modo continuo --duracao 30
  python ler_34401a.py --modo externo --amostras 10 --gatilhos 2
  python ler_34401a.py --faixa 0.01 --nplc 10 --duracao 60      (shutdown leakage)
  python ler_34401a.py --recurso GPIB0::22::INSTR --placa 02 --rotulo d1_campanha   (campaign)

With the board powered through the 34401A, do NOT use --reset (*RST switches the shunts).

WARNING - 34401A burden voltage at full scale:
  10 mA: <0.1 V | 100 mA: <0.6 V | 1 A: <1 V | 3 A: <2 V
  In normal operation (TX ~tens of mA) use the 1 A range: the drop stays at a few mV.
  Do not use autorange with the radio on: a shunt change can cause a brownout.
"""
import argparse
import csv
import sys
import time
from datetime import datetime

try:
    import pyvisa
except ImportError:
    sys.exit("Install PyVISA:  pip install pyvisa   (and the NI-488.2 / NI-VISA driver)")

FAIXAS_VALIDAS = (0.01, 0.1, 1.0, 3.0)   # 34401A DC current ranges (A)


class Agilent34401A:
    def __init__(self, recurso: str, timeout_ms: int = 10000):
        self.rm = pyvisa.ResourceManager()
        self.inst = self.rm.open_resource(recurso)
        self.inst.timeout = timeout_ms
        self.inst.read_termination = "\n"
        self.inst.write_termination = "\n"

    # --- helpers ----------------------------------------------------------
    def w(self, cmd: str):
        self.inst.write(cmd)

    def q(self, cmd: str) -> str:
        return self.inst.query(cmd).strip()

    def erros(self):
        """Drains the instrument error queue."""
        lista = []
        for _ in range(20):
            e = self.q("SYST:ERR?")
            if e.startswith("+0") or e.startswith("0"):
                break
            lista.append(e)
        return lista

    def identificar(self) -> str:
        return self.q("*IDN?")

    def terminais(self) -> str:
        return self.q("ROUT:TERM?")          # FRON or REAR

    # --- configuration ----------------------------------------------------
    def configurar_corrente(self, faixa: float, nplc: float, autozero: bool = True, reset: bool = False):
        # *RST returns the DMM to DCV with autorange: with the board powered THROUGH the 34401A this
        # switches the shunts and may reset the radio. Use --reset only with the board off.
        if reset:
            self.w("*RST")
        self.w("*CLS")
        self.w(f"CONF:CURR:DC {faixa}")      # FIXED range (autorange off)
        self.w("CURR:DC:RANG:AUTO OFF")
        self.w(f"CURR:DC:NPLC {nplc}")
        self.w(f"ZERO:AUTO {'ON' if autozero else 'OFF'}")

    def modo_continuo(self):
        self.w("TRIG:SOUR IMM")
        self.w("TRIG:DEL 0")
        self.w("TRIG:COUN 1")
        self.w("SAMP:COUN 1")

    def modo_externo(self, amostras: int, gatilhos: int, atraso_s: float = 0.0):
        if amostras * gatilhos > 512:
            raise ValueError("The 34401A memory holds at most 512 readings per INIT.")
        self.w("TRIG:SOUR EXT")
        self.w(f"TRIG:DEL {atraso_s}")
        self.w(f"TRIG:COUN {gatilhos}")
        self.w(f"SAMP:COUN {amostras}")

    # --- reading ----------------------------------------------------------
    def ler(self) -> float:
        return float(self.q("READ?"))

    def armar(self):
        self.w("INIT")                        # waits for the Ext Trig pulses

    def buscar(self):
        """Blocks until the batch is complete (or the VISA timeout expires)."""
        return [float(x) for x in self.q("FETC?").split(",")]

    def local(self):
        try:
            self.w("DISP:TEXT:CLE")
            self.inst.control_ren(pyvisa.constants.RENLineOperation.address_gtl)
        except Exception:
            pass

    def fechar(self):
        self.local()
        self.inst.close()
        self.rm.close()


def listar():
    rm = pyvisa.ResourceManager()
    recursos = rm.list_resources()
    if not recursos:
        print("No VISA resources found. Check the NI-488.2 driver and NI MAX.")
    for r in recursos:
        try:
            i = rm.open_resource(r)
            i.timeout = 2000
            idn = i.query("*IDN?").strip()
            i.close()
        except Exception as e:
            idn = f"(no response: {e.__class__.__name__})"
        print(f"{r:30s} {idn}")
    rm.close()


def fmt(a: float) -> str:
    return f"{a * 1e3:10.4f} mA"


def main():
    ap = argparse.ArgumentParser(description="DC current reading from the 34401A over GPIB")
    ap.add_argument("--listar", action="store_true", help="list VISA instruments and exit")
    ap.add_argument("--recurso", default="GPIB0::22::INSTR")
    ap.add_argument("--faixa", type=float, default=1.0, help="range in A: 0.01, 0.1, 1 or 3")
    ap.add_argument("--nplc", type=float, default=1.0,
                    help="integration time in power-line cycles (0.02, 0.2, 1, 10, 100)")
    ap.add_argument("--sem-autozero", action="store_true", help="disable autozero (faster)")
    ap.add_argument("--reset", action="store_true",
                    help="send *RST before configuring (ONLY with the board off)")
    ap.add_argument("--placa", default="", help="board identifier (written to the CSV)")
    ap.add_argument("--rotulo", default="", help="run label (written to the CSV)")
    ap.add_argument("--modo", choices=["continuo", "externo"], default="continuo")
    ap.add_argument("--duracao", type=float, default=0, help="acquisition time in s (0 = until Ctrl+C)")
    ap.add_argument("--intervalo", type=float, default=0.0, help="pause between readings (continuous mode)")
    ap.add_argument("--amostras", type=int, default=10, help="readings per pulse (external mode)")
    ap.add_argument("--gatilhos", type=int, default=1, help="pulses per batch (external mode)")
    ap.add_argument("--atraso", type=float, default=0.0, help="delay after the pulse, in s (external mode)")
    ap.add_argument("--saida", default="", help="default: corrente_34401a_<date_time>.csv")
    args = ap.parse_args()

    if args.listar:
        listar()
        return

    if args.faixa not in FAIXAS_VALIDAS:
        sys.exit(f"Invalid range. Use one of {FAIXAS_VALIDAS}")

    dmm = Agilent34401A(args.recurso, timeout_ms=10000 if args.modo == "continuo" else 60000)
    print("Connected:", dmm.identificar())
    dmm.configurar_corrente(args.faixa, args.nplc, autozero=not args.sem_autozero, reset=args.reset)
    term = dmm.terminais()
    print(f"Range {args.faixa} A | NPLC {args.nplc} | terminals: {term}")
    if term.startswith("FRON"):
        print("  (using the FRONT terminals; if the leads are on the rear, flip the Front/Rear switch)")

    if not args.saida:
        args.saida = f"corrente_34401a_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
    import os
    if os.path.dirname(args.saida):
        os.makedirs(os.path.dirname(args.saida), exist_ok=True)
    f = open(args.saida, "a", newline="", encoding="utf-8")
    w = csv.writer(f)
    if f.tell() == 0:
        w.writerow(["t_epoch", "t_iso", "placa", "rotulo", "modo", "lote", "indice", "corrente_A"])
    pr = [args.placa, args.rotulo]

    t_ini = time.time()
    n = 0
    try:
        if args.modo == "continuo":
            dmm.modo_continuo()
            print("Reading... (Ctrl+C to stop)\n")
            while args.duracao == 0 or time.time() - t_ini < args.duracao:
                i = dmm.ler()
                t = time.time()
                w.writerow([f"{t:.3f}", datetime.fromtimestamp(t).isoformat(timespec="milliseconds"),
                            *pr, "continuo", "", n, f"{i:.9e}"])
                n += 1
                print(f"\r[{n:6d}] {fmt(i)}", end="", flush=True)
                if n % 20 == 0:
                    f.flush()
                if args.intervalo:
                    time.sleep(args.intervalo)
        else:
            dmm.modo_externo(args.amostras, args.gatilhos, args.atraso)
            lote = 0
            print(f"Ext Trig mode: {args.amostras} readings x {args.gatilhos} pulse(s) per batch.")
            print("Waiting for pulses on the Ext Trig input... (Ctrl+C to stop)\n")
            while args.duracao == 0 or time.time() - t_ini < args.duracao:
                dmm.armar()
                try:
                    leituras = dmm.buscar()
                except pyvisa.errors.VisaIOError:
                    print("  timeout: no pulse received, re-arming...")
                    dmm.inst.clear()                  # Device Clear (GPIB) aborts the pending measurement
                    dmm.w("*CLS")
                    continue
                t = time.time()
                for k, i in enumerate(leituras):
                    w.writerow([f"{t:.3f}", datetime.fromtimestamp(t).isoformat(timespec="milliseconds"),
                                *pr, "externo", lote, k, f"{i:.9e}"])
                f.flush()
                media = sum(leituras) / len(leituras)
                print(f"Batch {lote:5d}: n={len(leituras)}  mean {fmt(media)}  "
                      f"min {fmt(min(leituras))}  max {fmt(max(leituras))}")
                lote += 1
                n += len(leituras)
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        f.close()
        e = dmm.erros()
        if e:
            print("Errors reported by the instrument:", *e, sep="\n  ")
        dmm.fechar()
        print(f"\n{n} readings saved to {args.saida}")


if __name__ == "__main__":
    main()