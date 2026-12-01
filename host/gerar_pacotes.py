#!/usr/bin/env python3
"""
Generates and checks ASCII test packets (PoC6 / TID).

Format of each line (exactly --tam ASCII characters, default 64, no spaces):
    NNNN:XXXXXXXX...      (number 0001..N, ':' and a pseudo-random remainder, Base64 alphabet)

The content comes from SHA-256("PoC4-TID-NNNN"), SHA-256("PoC4-TID-NNNN-2"), ... (one byte per
character, byte % 64 -> Base64). The internal seed "PoC4-TID" is kept on purpose: changing it
would change the packets and break the check of earlier captures. Reproducible on any machine: the expected packet
is regenerated from its number. The first 27 random characters are the same as in the
32-byte version.

Usage:
    python gerar_pacotes.py                         # mensagem_1000x64.txt (1000 x 64 bytes)
    python gerar_pacotes.py --tam 32 --saida x.txt  # old 32-byte format
    python gerar_pacotes.py --verificar pacotes_tid_*.csv      # CSV from the TID Packets block
    python gerar_pacotes.py --verificar recebidos.txt          # one packet per line (text)
"""
import argparse
import csv
import glob
import hashlib

ALFABETO = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/"
SEMENTE = "PoC4-TID"


def pacote(seq: int, tam: int = 64) -> str:
    base = f"{SEMENTE}-{seq:04d}"
    d = hashlib.sha256(base.encode()).digest()
    k = 2
    while len(d) < tam - 5:
        d += hashlib.sha256(f"{base}-{k}".encode()).digest()
        k += 1
    p = f"{seq:04d}:" + "".join(ALFABETO[b % 64] for b in d[:tam - 5])
    assert len(p) == tam
    return p


def pn9(n: int, seed: int = 0x1FF) -> bytes:
    """PN9 whitening sequence (x^9 + x^5 + 1), the same used by the Si4468."""
    k, out = seed, []
    for _ in range(n):
        out.append(k & 0xFF)
        for _ in range(8):
            k = (k >> 1) | (((k ^ (k >> 5)) & 1) << 8)
    return bytes(out)


def erros_bit(a: bytes, b: bytes) -> int:
    return sum(bin(x ^ y).count("1") for x, y in zip(a, b)) + 8 * abs(len(a) - len(b))


def identificar(rx: bytes, tam: int, n_max: int):
    """(seq, errors). Reads the number at the start; if it is corrupted, finds the closest packet."""
    try:
        seq = int(rx[:4].decode("ascii"))
        if 1 <= seq <= 9999:
            e = erros_bit(rx, pacote(seq, tam).encode())
            if e <= tam * 2:                       # up to 25% of the bits
                return seq, e
    except (ValueError, UnicodeDecodeError):
        pass
    melhor = min(range(1, n_max + 1), key=lambda s: erros_bit(rx, pacote(s, tam).encode()))
    return melhor, erros_bit(rx, pacote(melhor, tam).encode())


def ler_recebidos(caminhos):
    """List of received byte strings: CSV from the TID Packets block (payload_hex column) or text."""
    pacotes = []
    for c in caminhos:
        if c.lower().endswith(".csv"):
            with open(c, newline="", encoding="utf-8") as f:
                for r in csv.DictReader(f):
                    pacotes.append(bytes.fromhex(r["payload_hex"]))
        else:
            with open(c, "rb") as f:
                pacotes += [l.rstrip(b"\r\n") for l in f if l.strip()]
    return pacotes


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=1000)
    ap.add_argument("--tam", type=int, default=64)
    ap.add_argument("--saida", default=None)
    ap.add_argument("--verificar", nargs="+", help="received files (CSV from the TID Packets block or text)")
    ap.add_argument("--pn9", choices=["auto", "sim", "nao"], default="auto",
                    help="remove PN9 whitening from the received packets (auto = tries both)")
    args = ap.parse_args()

    if args.verificar:
        arquivos = [a for p in args.verificar for a in (glob.glob(p) or [p])]
        rx = ler_recebidos(arquivos)
        w = pn9(args.tam)
        vistos, falsos, com_pn9 = {}, 0, 0
        for d in rx:
            d = d[:args.tam]
            cand = {"nao": [(d, 0)], "sim": [(bytes(a ^ b for a, b in zip(d, w)), 1)]}
            cand["auto"] = cand["nao"] + cand["sim"]
            res = [(identificar(x, args.tam, args.n), f) for x, f in cand[args.pn9]]
            (seq, e), f = min(res, key=lambda t: t[0][1])
            if e > args.tam * 2:                   # > 25% of the bits: false detection
                falsos += 1
                continue
            com_pn9 += f
            vistos[seq] = min(e, vistos.get(seq, e))
        n = args.n
        perdidos = [s for s in range(1, n + 1) if s not in vistos]
        bits = args.tam * 8 * len(vistos)
        erros = sum(vistos.values())
        print(f"Files: {len(arquivos)} | packets read: {len(rx)} | false detections: {falsos}"
              f" | with PN9 removed: {com_pn9}")
        print(f"Received: {len(vistos)}/{n}  lost: {len(perdidos)} (PER {len(perdidos)/n:.2%})")
        print(f"Bit errors in received packets: {erros}/{bits}  (BER {erros/bits if bits else 0:.2e})")
        if perdidos:
            print("First lost packets:", perdidos[:30])
        return

    saida = args.saida or f"mensagem_{args.n}x{args.tam}.txt"
    with open(saida, "w", encoding="ascii", newline="\n") as f:
        for s in range(1, args.n + 1):
            f.write(pacote(s, args.tam) + "\n")
    print(f"{args.n} packets of {args.tam} bytes written to {saida}")


if __name__ == "__main__":
    main()
