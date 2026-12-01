"""
Embedded Python Block - TID Packets (PoC6)

Input: bits (one 0/1 byte each) from "Correlate Access Code - Tag", with the sync tags.
For each tag:
  - finds the sync word with bit accuracy (searches +/-2 bits around the tag)
  - counts the bit errors in the sync word (degradation indicator before packet loss)
  - slices the next N bytes (MSB first)
  - writes one CSV line and publishes the packet as a PDU on the 'pdus' port

CSV: <base>_<YYYYMMDD_HHMMSS>_<NNN>.csv, at most pacotes_por_arquivo lines each
(0 = no splitting). Nothing is overwritten. Columns:
  t_epoch, t_iso, n_pacote, bit_offset, sync_err, id, payload_hex, payload_ascii
  - bit_offset   : absolute index of the first payload bit at the Binary Slicer output
                   (matches the raw-bit file of the File Sink)
  - payload_hex  : the bytes AS RECEIVED over the air (whitened, if applicable)
  - payload_ascii: the text after PN9 removal (if remover_pn9=True)
  - id           : first 4 characters of the text (packet number, e.g. 0001)
The published PDU carries the bytes with PN9 already removed (when remover_pn9=True).
"""
import csv
import os
import time
from datetime import datetime

import numpy as np
import pmt
from gnuradio import gr


class blk(gr.sync_block):
    """TID Packets: slices the payload after the sync, counts sync errors and writes a CSV"""

    def __init__(self, tag_name="packet_len", payload_bytes=64,
                 access_code="00011010110011111111110000011101",
                 arquivo_csv="", pacotes_por_arquivo=1000, imprimir=True, remover_pn9=True):
        gr.sync_block.__init__(self, name="TID Packets",
                               in_sig=[np.uint8], out_sig=None)
        self.message_port_register_out(pmt.intern("pdus"))

        self.tag_key = pmt.intern(tag_name)
        self.n_bytes = int(payload_bytes)
        self.n_bits = 8 * self.n_bytes
        self.asm = np.array([int(c) for c in access_code.strip()], dtype=np.uint8)
        self.l_asm = len(self.asm)
        self.margem = 2                               # sync search within +/-2 bits
        self.imprimir = bool(imprimir)
        self.pn9 = self._pn9(self.n_bytes) if remover_pn9 else None

        # bit history (absolute indices)
        self.hist = np.zeros(0, np.uint8)
        self.hist_ini = 0
        self.pendentes = []                           # absolute offsets of the tags
        self.n_pacote = 0

        # CSV with rotation
        self.arquivo_csv = arquivo_csv
        self.por_arquivo = int(pacotes_por_arquivo)
        self.campos = ["t_epoch", "t_iso", "n_pacote", "bit_offset", "sync_err",
                       "id", "payload_hex", "payload_ascii"]
        self._f = None
        self._w = None
        self.n_no_arquivo = 0
        self.n_arquivo = 0
        self.inicio = datetime.now().strftime("%Y%m%d_%H%M%S")
        if arquivo_csv:
            self._novo_arquivo()

    @staticmethod
    def _pn9(n, seed=0x1FF):
        """PN9 whitening sequence (x^9 + x^5 + 1), the same used by the Si4468."""
        k, out = seed, []
        for _ in range(n):
            out.append(k & 0xFF)
            for _ in range(8):
                k = (k >> 1) | (((k ^ (k >> 5)) & 1) << 8)
        return bytes(out)

    # ------------------------------------------------------------------
    def _novo_arquivo(self):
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
        print("[TID Packets] writing to", nome)

    def _bits(self, ini, n):
        """n bits starting at absolute index ini (or None if outside the history)."""
        a = ini - self.hist_ini
        if a < 0 or a + n > len(self.hist):
            return None
        return self.hist[a:a + n]

    # ------------------------------------------------------------------
    def _processar(self, tag_off):
        # The tag sits near the last bit of the sync word. Find the exact alignment:
        # sync ending at tag_off + d (d in -margem..+margem) with the fewest errors.
        melhor = None
        for d in range(-self.margem, self.margem + 1):
            fim = tag_off + d                          # index of the last sync bit
            s = self._bits(fim - self.l_asm + 1, self.l_asm)
            if s is None:
                continue
            e = int(np.count_nonzero(s != self.asm))
            if melhor is None or e < melhor[0]:
                melhor = (e, fim)
        if melhor is None:
            return
        sync_err, fim = melhor
        ini_payload = fim + 1
        b = self._bits(ini_payload, self.n_bits)
        if b is None:
            return

        bruto = np.packbits(b).tobytes()               # MSB first, as on air
        dados = bytes(x ^ y for x, y in zip(bruto, self.pn9)) if self.pn9 else bruto
        t = time.time()
        self.n_pacote += 1
        ascii_ = "".join(chr(c) if 32 <= c < 127 else "." for c in dados)
        ident = ascii_[:4].replace(",", "_")

        if self._w:
            if self.por_arquivo and self.n_no_arquivo >= self.por_arquivo:
                self._novo_arquivo()
            self._w.writerow({
                "t_epoch": f"{t:.3f}",
                "t_iso": datetime.fromtimestamp(t).isoformat(timespec="milliseconds"),
                "n_pacote": self.n_pacote,
                "bit_offset": ini_payload,
                "sync_err": sync_err,
                "id": ident,
                "payload_hex": bruto.hex(),
                "payload_ascii": ascii_,
            })
            self._f.flush()
            self.n_no_arquivo += 1

        meta = pmt.make_dict()
        meta = pmt.dict_add(meta, pmt.intern("n_pacote"), pmt.from_long(self.n_pacote))
        meta = pmt.dict_add(meta, pmt.intern("sync_err"), pmt.from_long(sync_err))
        meta = pmt.dict_add(meta, pmt.intern("bit_offset"), pmt.from_uint64(ini_payload))
        meta = pmt.dict_add(meta, pmt.intern("t_epoch"), pmt.from_double(t))
        self.message_port_pub(pmt.intern("pdus"),
                              pmt.cons(meta, pmt.init_u8vector(len(dados), list(dados))))

        if self.imprimir:
            print(f"[TID Packets] #{self.n_pacote} sync_err={sync_err} {ascii_[:32]}")

    # ------------------------------------------------------------------
    def work(self, input_items, output_items):
        x = input_items[0]
        n = len(x)
        if n == 0:
            return 0
        n0 = self.nitems_read(0)

        if len(self.hist) == 0:
            self.hist_ini = n0
        self.hist = np.concatenate((self.hist, (x & 1).astype(np.uint8)))

        for tag in self.get_tags_in_window(0, 0, n, self.tag_key):
            self.pendentes.append(int(tag.offset))

        # process the tags whose payload has fully arrived
        fim_hist = self.hist_ini + len(self.hist)
        restantes = []
        for off in self.pendentes:
            if off + self.margem + 1 + self.n_bits <= fim_hist:
                self._processar(off)
            else:
                restantes.append(off)
        self.pendentes = restantes

        # drop old history (keep what is needed for pending tags and the sync)
        guarda = self.l_asm + 2 * self.margem + 8
        manter_desde = min([o - guarda for o in self.pendentes] + [fim_hist - guarda])
        corte = manter_desde - self.hist_ini
        if corte > 0:
            self.hist = self.hist[corte:]
            self.hist_ini += corte
        return n

    def stop(self):
        if self._f:
            self._f.close()
        return True