"""
Embedded Python Block - Burst metrics (PoC6 / TID)

Paste this code into a GRC "Python Block" (Embedded Python Block).
Input: complex IQ AFTER the Frequency Xlating FIR (channel already centered and decimated).

For each TX burst detected by energy, computes:
  - rssi_dbfs : mean burst power (dBFS, relative; Pluto gain must be FIXED)
  - ruido_dbfs: noise floor estimated between bursts
  - snr_db    : rssi - noise
  - cfo_hz    : frequency offset (two-level estimator over the whole burst)
  - cfo_pre_hz: frequency offset measured on the 1010... preamble only (balanced; less
                sensitive to packet content -> use this one to track drift under TID)
  - dev_hz    : frequency deviation (half the distance between the high and low levels)
  - dev_p95_hz: 95th percentile of |f - CFO| (approx. peak deviation)
  - rajada_ms : burst duration

Outputs:
  - message port 'metricas' (PMT dictionary -> connect to a Message Debug)
  - JSON UDP datagram (127.0.0.1:udp_porta) read by the host script (0 disables)
  - CSV line (arquivo_csv; empty disables), flushed after every burst.
    Each run creates new files <base>_<YYYYMMDD_HHMMSS>_<NNN>.csv, with at most
    rajadas_por_arquivo lines each (0 = no splitting). Nothing is overwritten.
"""
import csv
import json
import os
import socket
import time
from datetime import datetime

import numpy as np
import pmt
from gnuradio import gr


class blk(gr.sync_block):
    """Burst metrics: RSSI, SNR, CFO, deviation and duration"""

    def __init__(self, samp_rate=20000.0, limiar_db=10.0, hold_ms=20.0, min_ms=100.0,
                 corte_bordas_ms=5.0, udp_porta=52002, arquivo_csv="", preambulo_ms=90.0,
                 rajadas_por_arquivo=1000):
        gr.sync_block.__init__(self, name="Burst metrics",
                               in_sig=[np.complex64], out_sig=None)
        self.message_port_register_out(pmt.intern("metricas"))

        self.fs = float(samp_rate)
        self.limiar = 10 ** (limiar_db / 10.0)
        self.bloco = max(1, int(round(self.fs / 1000.0)))       # decisions every ~1 ms
        self.hold_blocos = max(1, int(round(hold_ms)))
        self.min_amostras = int(self.fs * min_ms / 1000.0)
        self.corte = int(self.fs * corte_bordas_ms / 1000.0)
        self.n_pre = int(self.fs * preambulo_ms / 1000.0)

        self.udp_porta = int(udp_porta)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if self.udp_porta else None

        self.arquivo_csv = arquivo_csv
        self.campos = ["t_epoch", "t_iso", "n_rajada", "rajada_ms", "rssi_dbfs",
                       "ruido_dbfs", "snr_db", "cfo_hz", "cfo_pre_hz", "dev_hz", "dev_p95_hz"]
        self._f = None
        self._w = None
        self.por_arquivo = int(rajadas_por_arquivo)     # 0 = a single file per run
        self.n_no_arquivo = 0
        self.n_arquivo = 0
        self.inicio = datetime.now().strftime("%Y%m%d_%H%M%S")
        if arquivo_csv:
            self._novo_arquivo()

        self.prev = np.complex64(0)
        self.resto_p = np.zeros(0, np.float32)
        self.resto_f = np.zeros(0, np.float32)
        self.ruido = None
        self.em_rajada = False
        self.abaixo = 0
        self.buf_p = []
        self.buf_f = []
        self.n_rajada = 0

    # ------------------------------------------------------------------
    def _novo_arquivo(self):
        """Opens a new CSV: <base>_<run start>_<NNN>.csv (never overwrites)."""
        if self._f:
            self._f.close()
        base, ext = os.path.splitext(self.arquivo_csv)
        ext = ext or ".csv"
        while True:
            self.n_arquivo += 1
            nome = f"{base}_{self.inicio}_{self.n_arquivo:03d}{ext}"
            if not os.path.exists(nome):
                break
        self._f = open(nome, "w", newline="", encoding="utf-8")
        self._w = csv.DictWriter(self._f, fieldnames=self.campos)
        self._w.writeheader()
        self._f.flush()
        self.n_no_arquivo = 0
        print("[Metrics] writing to", nome)

    # ------------------------------------------------------------------
    def _finalizar(self):
        # drop the trailing "hold" blocks (no signal left)
        p = np.concatenate(self.buf_p[:-self.hold_blocos] or [np.zeros(0, np.float32)])
        f = np.concatenate(self.buf_f[:-self.hold_blocos] or [np.zeros(0, np.float32)])
        self.buf_p, self.buf_f = [], []
        n = len(p)
        if n < self.min_amostras:
            return
        c = self.corte if n > 4 * self.corte else 0      # strip PA ramps at the edges
        pp, ff = (p[c:n - c], f[c:n - c]) if c else (p, f)

        # CFO and deviation from two levels (high/low): independent of the 1/0 balance
        cfo = float(np.median(ff))
        alto = baixo = cfo
        for _ in range(5):
            a, b = ff[ff > cfo], ff[ff <= cfo]
            if len(a) == 0 or len(b) == 0:
                break
            alto, baixo = float(np.mean(a)), float(np.mean(b))
            cfo = 0.5 * (alto + baixo)
        dev = 0.5 * (alto - baixo)

        # CFO on the preamble only (simple mean: the 1010... pattern is balanced)
        fp = f[c:c + self.n_pre] if n > c + self.n_pre else ff
        cfo_pre = float(np.mean(fp))
        dev_p95 = float(np.percentile(np.abs(ff - cfo), 95))
        rssi = 10 * np.log10(float(np.mean(pp)) + 1e-20)
        ruido = 10 * np.log10(self.ruido + 1e-20) if self.ruido else float("nan")
        t = time.time()
        self.n_rajada += 1

        m = {
            "t_epoch": round(t, 3),
            "t_iso": datetime.fromtimestamp(t).isoformat(timespec="milliseconds"),
            "n_rajada": self.n_rajada,
            "rajada_ms": round(1000.0 * n / self.fs, 1),
            "rssi_dbfs": round(rssi, 2),
            "ruido_dbfs": round(ruido, 2),
            "snr_db": round(rssi - ruido, 2),
            "cfo_hz": round(cfo, 1),
            "cfo_pre_hz": round(cfo_pre, 1),
            "dev_hz": round(dev, 1),
            "dev_p95_hz": round(dev_p95, 1),
        }

        d = pmt.make_dict()
        for k, v in m.items():
            d = pmt.dict_add(d, pmt.intern(k),
                             pmt.intern(v) if isinstance(v, str) else pmt.from_double(float(v)))
        self.message_port_pub(pmt.intern("metricas"), d)

        if self.sock:
            try:
                self.sock.sendto(json.dumps(m).encode(), ("127.0.0.1", self.udp_porta))
            except OSError:
                pass
        if self._w:
            if self.por_arquivo and self.n_no_arquivo >= self.por_arquivo:
                self._novo_arquivo()
            self._w.writerow(m)
            self._f.flush()
            self.n_no_arquivo += 1

    # ------------------------------------------------------------------
    def work(self, input_items, output_items):
        x = input_items[0]
        n = len(x)
        if n == 0:
            return 0

        # instantaneous power and frequency
        p = (x.real * x.real + x.imag * x.imag).astype(np.float32)
        xx = np.empty(n + 1, np.complex64)
        xx[0] = self.prev
        xx[1:] = x
        f = (np.angle(xx[1:] * np.conj(xx[:-1])) * (self.fs / (2 * np.pi))).astype(np.float32)
        self.prev = x[-1]

        p = np.concatenate((self.resto_p, p))
        f = np.concatenate((self.resto_f, f))
        nb = len(p) // self.bloco
        usados = nb * self.bloco
        self.resto_p, self.resto_f = p[usados:], f[usados:]

        for i in range(nb):
            bp = p[i * self.bloco:(i + 1) * self.bloco]
            bf = f[i * self.bloco:(i + 1) * self.bloco]
            pm = float(np.mean(bp))

            if self.ruido is None:
                self.ruido = max(pm, 1e-20)
                continue

            acima = pm > self.ruido * self.limiar
            if not self.em_rajada:
                if acima:
                    self.em_rajada = True
                    self.abaixo = 0
                    self.buf_p, self.buf_f = [bp], [bf]
                else:
                    self.ruido = 0.98 * self.ruido + 0.02 * max(pm, 1e-20)   # slow average of the floor
            else:
                self.buf_p.append(bp)
                self.buf_f.append(bf)
                self.abaixo = 0 if acima else self.abaixo + 1
                if self.abaixo >= self.hold_blocos:
                    self.em_rajada = False
                    self._finalizar()
        return n

    def stop(self):
        if self._f:
            self._f.close()
        return True