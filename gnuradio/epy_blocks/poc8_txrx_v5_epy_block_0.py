"""
Embedded Python Block - TX Pluto (PoC6)

Generates, inside the flowgraph, 2GFSK bursts identical to those of the Si4468 and delivers a
continuous stream of complex samples to the PlutoSDR Sink (zeros between bursts).

Frame (same as the Si4468 firmware):
    preamble (n_preambulo bytes 0xAA) | sync 0x1ACFFC1D | 64 B with PN9 | 1 tail byte
    2GFSK, NRZ: bit 1 -> +deviation, MSB first, Gaussian filter BT

Two modes of operation (may coexist):
  1) Automatic: reads `arquivo` (one 64-character line per packet) and transmits one
     packet every `periodo` s, starting at line `inicio`. The period is exact, counted in
     samples (Pluto clock). modo_auto=False disables it.
  2) By message (port 'cmd'), e.g. from a UDP Socket PDU: PDU with 64 ASCII bytes,
     optionally prefixed by "T:". The packet is queued and sent as soon as the
     current burst ends.

Parameters that can change while the flowgraph runs (GRC updates the attribute):
    amplitude (0..1), offset_hz, periodo, modo_auto, atten_db and df_hz (logged only)

Real-time synthesis: each burst is generated in chunks inside work(), only for the
requested samples (continuous phase). No long one-shot modulation: the flowgraph does not stall
and the Pluto does not underrun ("U"). Use a large Buffer size in the PlutoSDR Sink
(e.g. 262144) for margin.

Log: <arquivo_csv>_<YYYYMMDD_HHMMSS>.csv, one line per burst:
    t_epoch, t_iso, n_tx, id, origem (auto/cmd), amostra_ini, dur_ms, amplitude,
    offset_hz, payload_ascii
t_epoch is the estimated on-air start time = time at which the samples were
handed to the Sink + latencia_s (GNU Radio and Pluto buffers).
"""
import collections
import csv
import os
import time
from datetime import datetime

import numpy as np
import pmt
from gnuradio import gr

SYNC = bytes.fromhex("1ACFFC1D")


def pn9(n, seed=0x1FF):
    """PN9 whitening (x^9 + x^5 + 1), the same used by the Si4468."""
    k, out = seed, []
    for _ in range(n):
        out.append(k & 0xFF)
        for _ in range(8):
            k = (k >> 1) | (((k ^ (k >> 5)) & 1) << 8)
    return bytes(out)


def quadro(payload, n_preambulo=16, whitening=True):
    """On-air bytes: preamble + sync + payload (with PN9) + 1 tail byte."""
    if whitening:
        payload = bytes(a ^ b for a, b in zip(payload, pn9(len(payload))))
    return bytes([0xAA] * n_preambulo) + SYNC + payload + b"\xAA"


def modular_gfsk(dados, fs, baud, desvio, bt, offset_hz=0.0, rampa_bits=2.0, sps_int=32):
    """Complex samples (unit amplitude) of one 2GFSK burst.

    The instantaneous frequency is computed at sps_int samples/bit (cheap Gaussian
    filter), interpolated to fs and integrated into phase. Works with non-integer fs/baud.
    """
    bits = np.unpackbits(np.frombuffer(dados, np.uint8))           # MSB first
    nrz = np.repeat(2.0 * bits - 1.0, sps_int)
    # Gaussian filter: sigma (in bits) = sqrt(ln 2) / (2 pi BT)
    sig = np.sqrt(np.log(2.0)) / (2.0 * np.pi * bt) * sps_int
    k = np.arange(-int(4 * sig) - 1, int(4 * sig) + 2)
    g = np.exp(-0.5 * (k / sig) ** 2)
    g /= g.sum()
    freq_lento = np.convolve(nrz, g, mode="same") * desvio          # Hz
    n_bits = len(bits)
    n = int(round(n_bits / baud * fs))
    t_bits = np.arange(n) * baud / fs                                # time in bits
    t_lento = (np.arange(len(freq_lento)) + 0.5) / sps_int
    f_inst = np.interp(t_bits, t_lento, freq_lento) + offset_hz
    fase = 2.0 * np.pi * np.cumsum(f_inst) / fs
    s = np.exp(1j * fase).astype(np.complex64)
    # amplitude ramp (raised cosine) at the start and at the end
    nr = int(rampa_bits / baud * fs)
    if nr > 0 and 2 * nr < n:
        r = 0.5 - 0.5 * np.cos(np.pi * np.arange(nr) / nr)
        s[:nr] *= r
        s[-nr:] *= r[::-1]
    return s


class Rajada:
    """Generates a 2GFSK burst in chunks (continuous phase across chunks)."""

    def __init__(self, dados, fs, baud, desvio, bt, offset_hz, amplitude,
                 rampa_bits=2.0, sps_int=32):
        bits = np.unpackbits(np.frombuffer(dados, np.uint8))
        nrz = np.repeat(2.0 * bits - 1.0, sps_int)
        sig = np.sqrt(np.log(2.0)) / (2.0 * np.pi * bt) * sps_int
        k = np.arange(-int(4 * sig) - 1, int(4 * sig) + 2)
        g = np.exp(-0.5 * (k / sig) ** 2)
        g /= g.sum()
        self.f_lento = np.convolve(nrz, g, mode="same") * desvio
        self.t_lento = (np.arange(len(self.f_lento)) + 0.5) / sps_int
        self.fs, self.baud, self.off = float(fs), float(baud), float(offset_hz)
        self.amp = np.float32(amplitude)
        self.n = int(round(len(bits) / baud * fs))
        self.nr = int(rampa_bits / baud * fs)
        self.pos = 0
        self.fase = 0.0

    def fim(self):
        return self.pos >= self.n

    def gerar(self, m):
        m = min(m, self.n - self.pos)
        idx = self.pos + np.arange(m)
        f = np.interp(idx * (self.baud / self.fs), self.t_lento, self.f_lento) + self.off
        fase = self.fase + (2.0 * np.pi / self.fs) * np.cumsum(f)
        self.fase = float(fase[-1]) % (2.0 * np.pi)
        s = np.exp(1j * fase).astype(np.complex64)
        if self.nr > 0:
            a = np.ones(m, np.float32)
            ini = idx < self.nr
            a[ini] = 0.5 - 0.5 * np.cos(np.pi * idx[ini] / self.nr)
            fim = idx >= self.n - self.nr
            a[fim] = 0.5 - 0.5 * np.cos(np.pi * (self.n - idx[fim]) / self.nr)
            s *= a
        self.pos += m
        return s * self.amp


class blk(gr.sync_block):
    """TX Pluto: 2GFSK bursts identical to those of the Si4468 (automatic or by message)"""

    def __init__(self, samp_rate=2e6, baud=1200.0, fsk_dev=1200.0, bt=0.5,
                 offset_hz=-49.14e3, amplitude=0.5, n_preambulo=16, whitening=True,
                 arquivo="mensagem_1000x64.txt", modo_auto=True, periodo=1.0, inicio=1,
                 n_pacotes=0, repetir=False, arquivo_csv="tx_pluto", latencia_s=0.15,
                 imprimir=True, atten_db=0.0, df_hz=0.0):
        gr.sync_block.__init__(self, name="TX Pluto", in_sig=None, out_sig=[np.complex64])
        self.message_port_register_in(pmt.intern("cmd"))
        self.set_msg_handler(pmt.intern("cmd"), self._cmd)

        self.fs = float(samp_rate)
        self.baud = float(baud)
        self.fsk_dev = float(fsk_dev)
        self.bt = float(bt)
        self.offset_hz = float(offset_hz)
        self.amplitude = float(amplitude)
        self.n_preambulo = int(n_preambulo)
        self.whitening = bool(whitening)
        self.modo_auto = bool(modo_auto)
        self.periodo = float(periodo)
        self.repetir = bool(repetir)
        self.latencia_s = float(latencia_s)
        self.imprimir = bool(imprimir)
        self.atten_db = float(atten_db)          # log only (connect to the same variable as the Pluto Sink)
        self.df_hz = float(df_hz)                # log only: frequency offset applied outside the block

        self.linhas = []
        if arquivo and os.path.exists(arquivo):
            with open(arquivo, encoding="ascii") as f:
                self.linhas = [l.rstrip("\r\n") for l in f if l.strip()]
            self.linhas = self.linhas[max(0, int(inicio) - 1):]
            if n_pacotes:
                self.linhas = self.linhas[:int(n_pacotes)]
        elif arquivo and modo_auto:
            print(f"[TX Pluto] file not found: {arquivo} (automatic mode without packets)")
        self.i_linha = 0

        self.fila = collections.deque()        # payloads from the 'cmd' port
        self.atual = None                      # burst in progress
        self.n_tx = 0
        self.amostra = 0                       # number of samples already delivered
        self.prox_auto = int(0.5 * self.fs)    # first automatic burst after 0.5 s

        self._f = self._w = None
        if arquivo_csv:
            base, ext = os.path.splitext(arquivo_csv)
            nome = f"{base}_{datetime.now().strftime('%Y%m%d_%H%M%S')}{ext or '.csv'}"
            self._f = open(nome, "w", newline="", encoding="utf-8")
            self._w = csv.writer(self._f)
            self._w.writerow(["t_epoch", "t_iso", "n_tx", "id", "origem", "amostra_ini",
                              "dur_ms", "amplitude", "atten_db", "offset_hz", "df_hz", "payload_ascii"])
            self._f.flush()
            print("[TX Pluto] writing to", nome)

    # ------------------------------------------------------------------
    def _cmd(self, msg):
        try:
            dados = bytes(pmt.u8vector_elements(pmt.cdr(msg))) if pmt.is_pair(msg) \
                else bytes(pmt.u8vector_elements(msg))
        except Exception:
            try:
                dados = pmt.symbol_to_string(msg).encode()
            except Exception:
                print("[TX Pluto] message ignored (unknown format)")
                return
        dados = dados.strip()
        if dados.startswith(b"T:"):
            dados = dados[2:]
        if len(dados) != 64:
            print(f"[TX Pluto] payload with {len(dados)} bytes (64 expected): ignored")
            return
        self.fila.append(dados)

    def _iniciar(self, payload, origem):
        self.atual = Rajada(quadro(payload, self.n_preambulo, self.whitening), self.fs,
                            self.baud, self.fsk_dev, self.bt, self.offset_hz, self.amplitude)
        self.n_tx += 1
        t = time.time() + self.latencia_s
        ascii_ = payload.decode("ascii", "replace")
        if self._w:
            self._w.writerow([f"{t:.3f}", datetime.fromtimestamp(t).isoformat(timespec="milliseconds"),
                              self.n_tx, ascii_[:4], origem, self.amostra,
                              f"{self.atual.n / self.fs * 1e3:.1f}", self.amplitude, self.atten_db,
                              self.offset_hz, self.df_hz, ascii_])
            self._f.flush()
        if self.imprimir:
            print(f"[TX Pluto] #{self.n_tx} {origem} {ascii_[:20]}")

    def _proximo(self):
        """Next packet (the 'cmd' queue has priority): (payload, origem) or None."""
        if self.fila:
            return self.fila.popleft(), "cmd"
        if self.modo_auto and self.linhas and self.amostra >= self.prox_auto:
            if self.i_linha >= len(self.linhas):
                if not self.repetir:
                    return None
                self.i_linha = 0
            linha = self.linhas[self.i_linha]
            self.i_linha += 1
            self.prox_auto += int(round(self.periodo * self.fs))
            return linha.encode("ascii"), "auto"
        return None

    # ------------------------------------------------------------------
    def work(self, input_items, output_items):
        out = output_items[0]
        n = len(out)
        i = 0
        while i < n:
            if self.atual is None:
                p = self._proximo()
                if p is not None:
                    self._iniciar(*p)
            if self.atual is None:
                m = n - i
                if self.modo_auto and self.linhas and self.prox_auto > self.amostra:
                    m = min(m, self.prox_auto - self.amostra)
                out[i:i + m] = 0
                i += m
                self.amostra += m
                continue
            s = self.atual.gerar(n - i)
            m = len(s)
            out[i:i + m] = s
            i += m
            self.amostra += m
            if self.atual.fim():
                self.atual = None
        return n

    def stop(self):
        if self._f:
            self._f.close()
        return True
