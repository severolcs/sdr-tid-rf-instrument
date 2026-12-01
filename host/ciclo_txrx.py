#!/usr/bin/env python3
"""
PoC8 - TX/RX cycle of the test campaign (Si4468 + Pluto, single clock).

Each cycle (~3 s):
  1. Si4468 TX: 'T:<packet>' over the serial port -> the Si4468 transmits -> the Pluto measures the burst
     (metrics by UDP from the "Burst metrics" block: RSSI, SNR, frequency offset...)
  2. Si4468 RX: the same packet is sent by UDP to the "TX Pluto" block (cmd port) -> the Pluto
     transmits -> the Si4468 receives it and returns the RX line (latched RSSI, AFC, payload)
  3. every --tlm-cada cycles: 'Q' (receive counters) and 'H' (full telemetry)

Automatic recovery: TX with status 6, radio not responding or RADIO_* event -> 'R' + 'L'.

REAL-TIME SENSITIVITY (--escada): the Pluto TX attenuator is commanded by the script
over XML-RPC (set_tx_atten), packet by packet:
  - REFERENCE cycles (1 every --ref-cada) at --atten-ref (0 dB): the link should always
    close; a failure here is a functional failure, not a loss of sensitivity;
  - the other cycles follow an adaptive 1-up/1-down STAIRCASE: correct packet -> +step dB,
    lost packet or packet with bit errors -> -step dB. The staircase converges and oscillates around
    the 50 % PER point and follows it if the sensitivity changes with dose;
  - --varredura "54:70:2": full PER versus attenuation curve (n packets per point) at the start and
    every --varredura-cada minutes ("waterfall" curve before/during/after).
  - --seguir-freq: every 10 cycles the Pluto TX is shifted (set_tx_df) to the frequency
    measured on the Si4468 (TX frequency offset), cancelling the TCXO offset at the RX, so that
    changes of sensitivity are not confused with frequency drift.
  - --ref-inicio N: N packets at nominal power (--atten-ref) at the start and 3 after each
    radio recovery, with a summary (VERIF_NOMINAL: n/N, RSSI, AFC) in the event log;
    if any fails, the radio is recovered again. A staircase stuck at its limit raises ESCADA_LIMITE.
The threshold is estimated on line (mean of the last reversals) and, more rigorously, offline by
analisar_sensibilidade.py (logistic fit per time/dose window).

Requirements:
  - firmware PoC8_TXRX_v2 (commands T, L, S, Q, H, R)
  - GNU Radio Test_PoC_8_TX_Pluto_test_v5.grc running (Socket PDU UDP 52010 -> TX Pluto;
    burst metrics on udp_porta 52002; XML-RPC on 8080, optional, to log tx_atten and tx_df)
  - gerar_pacotes.py in the same folder

Usage:
  python ciclo_txrx.py --porta COM7 --placa 02 --rotulo campanha2_feixe

Outputs (in --saida-dir, never overwritten):
  ciclo_<ts>.csv    one line per cycle (TX + RF measured by the Pluto + RX on the Si4468)
  tlm_<ts>.csv      full telemetry
  rxs_<ts>.csv      receive counters
  eventos_<ts>.csv  BOOT, R, L, EVT, errors, unexpected lines
Ctrl+C stops safely.
"""
import argparse
import collections
import csv
import json
import os
import queue
import socket
import sys
import threading
import time
from datetime import datetime

try:
    import serial
except ImportError:
    sys.exit("Instale o pyserial:  pip install pyserial")

from gerar_pacotes import identificar

PKT = 64
AFC_HZ_POR_UNID = 19.9          # calibrated in bench test B6 (board 02, 23 Nov 2026)
TX_CAMPOS = ["id", "n_tx", "status", "estado_pre", "t_tune_us", "t_tx_ms", "estado_pos",
             "ph_pend", "chip_pend", "cts_us", "part", "vbat_adc", "temp_adc",
             "cts_falhas", "tx_falhas", "resets", "uptime_ms"]
RX_CAMPOS = ["n_rx", "uptime_ms", "rssi_latch", "rssi_atual", "afc", "ph_pend", "modem_pend",
             "n_bytes", "n_preamb", "n_sync", "n_sync_inv", "payload_hex"]
RXS_CAMPOS = ["n_rx", "n_preamb", "n_sync", "n_sync_inv", "n_rearmes", "n_fifo_err",
              "escutando", "uptime_ms"]
TLM_CAMPOS = ["uptime_ms", "part", "chiprev", "estado", "chip_pend", "chip_status",
              "cmd_err_status", "cmd_err_id", "prop_bytes", "prop_erros", "vbat_adc",
              "temp_adc", "vdd_stm_mV", "temp_stm_C", "cts_falhas", "tx_falhas", "resets", "n_tx"]
CICLO_CAMPOS = [
    "t_epoch", "t_iso", "placa", "rotulo", "ciclo", "tx_atten_db", "tx_df_hz",
    # Si4468 TX
    "tx_seq", "tx_status", "tx_t_tune_us", "tx_t_tx_ms", "tx_cts_us", "tx_vbat_V", "tx_temp_C",
    "tx_estado_pre", "tx_estado_pos", "tx_resets",
    # burst measured by the Pluto
    "rf_ok", "rf_rssi_dbfs", "rf_snr_db", "rf_cfo_pre_hz", "rf_dev_hz", "rf_rajada_ms",
    # Si4468 RX
    "rx_seq_env", "rx_ok", "rx_seq", "rx_erros_bit", "rx_rssi_latch", "rx_rssi_dbm_aprox",
    "rx_afc", "rx_afc_hz", "rx_n_preamb", "rx_n_sync", "rx_n_sync_inv", "rx_atraso_s",
    # sensitivity (--escada / --varredura mode)
    "rx_modo", "rx_atten_db", "rx_sucesso", "esc_passo_db", "esc_reversoes", "esc_limiar_db",
    "recuperacoes"]


def faixa(txt):
    """'54:70:2' -> [54, 56, ..., 70]"""
    a, b, c = (float(x) for x in txt.split(":"))
    n = int(round((b - a) / c)) + 1
    return [round(a + k * c, 2) for k in range(n)]


class Escada:
    """Adaptive 1-up/1-down staircase (converges to 50 % success).
    Large step until the first reversals, then the fine step."""

    def __init__(self, ini, passo, passo_ini, n_grosso, vmin, vmax, n_media):
        self.v = ini
        self.passo, self.passo_ini, self.n_grosso = passo, passo_ini, n_grosso
        self.vmin, self.vmax, self.n_media = vmin, vmax, n_media
        self.ultimo = None
        self.reversoes = []

    @property
    def passo_atual(self):
        return self.passo_ini if len(self.reversoes) < self.n_grosso else self.passo

    def atualizar(self, sucesso):
        dirc = 1 if sucesso else -1           # success -> more attenuation (harder)
        if self.ultimo is not None and dirc != self.ultimo:
            self.reversoes.append(self.v)
        self.ultimo = dirc
        self.v = min(self.vmax, max(self.vmin, round(self.v + dirc * self.passo_atual, 2)))

    @property
    def limiar(self):
        r = self.reversoes[self.n_grosso:]    # discard the reversals of the coarse step
        if len(r) < 4:
            return ""
        r = r[-self.n_media:]
        return round(sum(r) / len(r), 2)



def agora():
    t = time.time()
    return t, datetime.fromtimestamp(t).isoformat(timespec="milliseconds")


def vbat_v(adc):
    return round(3.0 * int(adc) / 1280.0, 3)


def temp_c(adc):
    return round(899.0 * int(adc) / 4096.0 - 293.0, 1)


class Log:
    def __init__(self, pasta, prefixo, campos, inicio):
        os.makedirs(pasta, exist_ok=True)
        nome = os.path.join(pasta, f"{prefixo}_{inicio}.csv")
        k = 1
        while os.path.exists(nome):
            k += 1
            nome = os.path.join(pasta, f"{prefixo}_{inicio}_{k}.csv")
        self.nome = nome
        self.f = open(nome, "w", newline="", encoding="utf-8")
        self.w = csv.DictWriter(self.f, fieldnames=campos, extrasaction="ignore")
        self.w.writeheader()
        self.f.flush()

    def linha(self, d):
        self.w.writerow(d)
        self.f.flush()

    def fechar(self):
        self.f.close()


def main():
    ap = argparse.ArgumentParser(description="TX/RX cycle of the test campaign (PoC8)")
    ap.add_argument("--porta", default="COM7")
    ap.add_argument("--arquivo", default="mensagem_1000x64.txt")
    ap.add_argument("--placa", required=True, help="board identifier, e.g. 02")
    ap.add_argument("--rotulo", default="ciclo")
    ap.add_argument("--saida-dir", default=".")
    ap.add_argument("--inicio", type=int, default=1, help="first line of the packet file")
    ap.add_argument("--ciclos", type=int, default=0, help="number of cycles (0 = until Ctrl+C)")
    ap.add_argument("--tlm-cada", type=int, default=20, help="cycles between Q/H")
    ap.add_argument("--timeout-rx", type=float, default=None,
                    help="s waiting for the Si4468 RX (default 4; 2.5 with --escada/--varredura)")
    ap.add_argument("--udp-pluto", type=int, default=52010)
    ap.add_argument("--udp-metricas", type=int, default=52002)
    ap.add_argument("--xmlrpc", default="http://127.0.0.1:8080", help="'' disables")
    ap.add_argument("--sem-rx", action="store_true", help="only the Si4468 -> Pluto direction")
    ap.add_argument("--sem-tx", action="store_true", help="only the Pluto -> Si4468 direction")
    g = ap.add_argument_group("real-time sensitivity (requires XML-RPC)")
    g.add_argument("--escada", action="store_true", help="enables the adaptive sensitivity staircase")
    g.add_argument("--atten-ref", type=float, default=0.0, help="attenuation of the reference cycles (dB)")
    g.add_argument("--ref-cada", type=int, default=4, help="1 reference cycle every N (0 = none)")
    g.add_argument("--ref-inicio", type=int, default=5,
                   help="reference cycles (nominal power) at the start and after each recovery")
    g.add_argument("--escada-ini", type=float, default=60.0, help="initial staircase attenuation (dB)")
    g.add_argument("--escada-passo", type=float, default=0.5, help="fine step (dB; Pluto: multiples of 0.25)")
    g.add_argument("--escada-passo-ini", type=float, default=2.0, help="initial coarse step (dB)")
    g.add_argument("--escada-grosso", type=int, default=3, help="number of reversals with the coarse step")
    g.add_argument("--escada-min", type=float, default=30.0)
    g.add_argument("--escada-max", type=float, default=85.0)
    g.add_argument("--escada-media", type=int, default=12, help="reversals in the on-line threshold mean")
    g.add_argument("--varredura", default="", help='PER curve: "start:stop:step" in dB, e.g. "54:70:2"')
    g.add_argument("--varredura-n", type=int, default=10, help="packets per sweep point")
    g.add_argument("--varredura-cada", type=float, default=0, help="minutes between sweeps (0 = only at the start)")
    g.add_argument("--seguir-freq", action="store_true",
                   help="shifts the Pluto TX to the frequency measured on the Si4468 (tx_df)")
    a = ap.parse_args()
    try:                                     # Windows console: never fail on an unusual character
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    if a.timeout_rx is None:
        a.timeout_rx = 2.5 if (a.escada or a.varredura) else 4.0

    with open(a.arquivo, encoding="ascii") as f:
        linhas = [l.rstrip("\r\n") for l in f if l.strip()]
    linhas = linhas[a.inicio - 1:]
    if any(len(l) != PKT for l in linhas):
        sys.exit(f"the packet file has lines whose length differs from {PKT}")

    ini = datetime.now().strftime("%Y%m%d_%H%M%S")
    base = ["placa", "rotulo", "t_epoch", "t_iso"]
    log_c = Log(a.saida_dir, "ciclo", CICLO_CAMPOS, ini)
    log_tlm = Log(a.saida_dir, "tlm", base + TLM_CAMPOS + ["vbat_V", "temp_C"], ini)
    log_rxs = Log(a.saida_dir, "rxs", base + RXS_CAMPOS, ini)
    log_ev = Log(a.saida_dir, "eventos", base + ["tipo", "texto"], ini)
    print(f"Logs: {log_c.nome}\n      {log_tlm.nome} | {log_rxs.nome} | {log_ev.nome}")
    comum = {"placa": a.placa, "rotulo": a.rotulo}

    # ---- serial port: reader thread that sorts the lines by type ----
    ser = serial.Serial(a.porta, 115200, timeout=0.1)
    ser.reset_input_buffer()
    q_tx, q_rx, q_resp = queue.Queue(), queue.Queue(), queue.Queue()
    parar = threading.Event()
    eventos_radio = queue.Queue()

    def evento(tipo, texto):
        t, iso = agora()
        log_ev.linha({**comum, "t_epoch": f"{t:.3f}", "t_iso": iso, "tipo": tipo, "texto": texto})

    vivo = {"t": time.time(), "linhas": 0}       # heartbeat of the reader thread

    def leitor():
        # must never die: any error on a line becomes a LEITOR_ERRO event and reading continues
        while not parar.is_set():
            vivo["t"] = time.time()
            try:
                l = ser.readline().decode("ascii", "replace").strip()
            except Exception as e:
                evento("SERIAL_ERRO", repr(e))
                time.sleep(0.5)
                continue
            if not l:
                continue
            vivo["linhas"] += 1
            try:
                tratar_linha(l)
            except Exception as e:
                try:
                    evento("LEITOR_ERRO", f"{e!r} | line={l!r}")
                    print(f"  [!] serial line ignored ({e!r}): {l[:60]!r}")
                except Exception:
                    pass

    def tratar_linha(l):
            t, iso = agora()
            p = l.split(",")
            if p[0] in ("X", "") and len(p) == 1 + len(RX_CAMPOS) and len(p[-1]) == 2 * PKT:
                p[0] = "RX"                        # first character lost on the serial line
            if p[0] == "TX" and len(p) == 1 + len(TX_CAMPOS):
                q_tx.put((t, dict(zip(TX_CAMPOS, p[1:]))))
            elif p[0] == "RX" and len(p) == 1 + len(RX_CAMPOS):
                q_rx.put((t, dict(zip(RX_CAMPOS, p[1:]))))
            elif p[0] == "TLM" and len(p) == 1 + len(TLM_CAMPOS):
                d = dict(zip(TLM_CAMPOS, p[1:]))
                log_tlm.linha({**comum, "t_epoch": f"{t:.3f}", "t_iso": iso, **d,
                               "vbat_V": vbat_v(d["vbat_adc"]), "temp_C": temp_c(d["temp_adc"])})
                if d["estado"] in ("0", "15") or d["part"] != "4468" or d["prop_erros"] != "0":
                    evento("TLM_ALERTA", l)
                    eventos_radio.put("TLM_ALERTA")
            elif p[0] == "RXS" and len(p) == 1 + len(RXS_CAMPOS):
                log_rxs.linha({**comum, "t_epoch": f"{t:.3f}", "t_iso": iso,
                               **dict(zip(RXS_CAMPOS, p[1:]))})
            elif p[0] in ("R", "L", "S"):
                q_resp.put(p)
                evento(p[0], l)
            else:
                evento(p[0] if len(p) > 1 else "OUTRO", l)
                if p[0] == "EVT":
                    eventos_radio.put(l)
                    print(f"  [!] {l}")

    # ---- RF metrics from GNU Radio (UDP JSON) ----
    metricas = collections.deque(maxlen=200)

    def ouvinte_udp():
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("127.0.0.1", a.udp_metricas))
        s.settimeout(0.5)
        while not parar.is_set():
            try:
                dados, _ = s.recvfrom(4096)
                metricas.append((time.time(), json.loads(dados.decode())))
            except socket.timeout:
                continue
            except Exception:
                continue

    th_leitor = threading.Thread(target=leitor, daemon=True)
    th_leitor.start()
    if not a.sem_tx:
        threading.Thread(target=ouvinte_udp, daemon=True).start()
    # Sending to the Pluto TX: the Socket PDU block may be set as UDP_SERVER or TCP_SERVER.
    # Try TCP (connection) first; if there is no TCP server, use UDP.
    tcp_pluto = None
    try:
        tcp_pluto = socket.create_connection(("127.0.0.1", a.udp_pluto), timeout=1.0)
        tcp_pluto.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print(f"  Pluto TX: Socket PDU over TCP (port {a.udp_pluto})")
    except OSError:
        print(f"  Pluto TX: Socket PDU over UDP (port {a.udp_pluto})")
    sock_pluto = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def enviar_pluto(dados):
        nonlocal tcp_pluto
        if tcp_pluto is not None:
            try:
                tcp_pluto.sendall(dados)
                return
            except OSError:
                tcp_pluto = None
        sock_pluto.sendto(dados, ("127.0.0.1", a.udp_pluto))

    rpc = None
    if a.xmlrpc:
        try:
            import xmlrpc.client
            socket.setdefaulttimeout(0.5)        # never hold the cycle waiting for XML-RPC
            rpc = xmlrpc.client.ServerProxy(a.xmlrpc.replace("localhost", "127.0.0.1"))
            rpc.get_tx_atten()
        except Exception:
            print("  (XML-RPC unavailable: tx_atten/tx_df will not be logged)")
            rpc = None

    cache_rpc = {}
    controle = a.escada or bool(a.varredura) or a.seguir_freq
    if controle and not rpc:
        sys.exit("--escada/--varredura/--seguir-freq require the GNU Radio XML-RPC server (port 8080).")
    if controle and (a.sem_rx or (a.seguir_freq and a.sem_tx)):
        sys.exit("--escada/--varredura require RX; --seguir-freq requires TX.")
    atten_orig = df_orig = None
    if rpc:
        try:
            atten_orig, df_orig = float(rpc.get_tx_atten()), float(rpc.get_tx_df())
        except Exception:
            pass
    estado_ctl = {"atten": atten_orig, "df": df_orig if df_orig is not None else 0.0}

    def comandar(nome, valor):
        """set_<name> in GNU Radio; returns True if confirmed."""
        for _ in range(2):
            try:
                getattr(rpc, f"set_{nome}")(float(valor))
                cache_rpc[nome] = float(valor)
                return True
            except Exception:
                time.sleep(0.1)
        evento("XMLRPC_ERRO", f"set_{nome}({valor})")
        estado_ctl["erro_gr"] = time.time()
        return False

    def gr_suspeito():
        """GNU Radio recently not responding: the RX failure is on the Pluto side, not the radio."""
        if time.time() - estado_ctl.get("erro_gr", 0) < 60:
            evento("GNU_RADIO_SEM_RESPOSTA", "reference lost while XML-RPC fails: radio NOT reset")
            print("  [!!] GNU Radio not responding (XML-RPC): check/reopen the flowgraph; the Si4468 was not reset")
            return True
        return False

    esc = Escada(a.escada_ini, a.escada_passo, a.escada_passo_ini, a.escada_grosso,
                 a.escada_min, a.escada_max, a.escada_media) if a.escada else None
    pontos_varr = faixa(a.varredura) if a.varredura else []
    fila_varr = []                           # pending attenuations of the current sweep
    prox_varr = time.time()                  # first sweep right at the start
    cfo_hist = collections.deque(maxlen=10)
    falhas_ref = 0
    # check at nominal power: at the start and after each radio recovery
    ref_forcados = a.ref_inicio if (a.escada or pontos_varr) else 0
    verif = {"n": 0, "ok": 0, "rssi": [], "afc": [], "origem": "start"}
    rssi_ref_base = None                     # reference RSSI of the first check
    esc_no_limite = 0

    def ler_rpc(nome, ciclo):
        # read in the first cycle and then every 10 (the value only changes when someone moves the slider)
        if not rpc:
            return ""
        if nome in cache_rpc and ciclo % 10:
            return cache_rpc[nome]
        try:
            cache_rpc[nome] = getattr(rpc, f"get_{nome}")()
        except Exception:
            cache_rpc[nome] = ""
        return cache_rpc[nome]

    def esperar(fila, timeout):
        try:
            return fila.get(timeout=timeout)
        except queue.Empty:
            return None

    def limpar(fila):
        while not fila.empty():
            fila.get_nowait()

    def resposta(prefixo, timeout):
        fim = time.time() + timeout
        while time.time() < fim:
            r = esperar(q_resp, fim - time.time())
            if r and r[0] == prefixo:
                return r
        return None

    def preparar_radio():
        limpar(q_resp)
        ser.write(b"R\n")
        r = resposta("R", 10)
        ok = bool(r) and len(r) > 1 and r[1] == "1"
        if not a.sem_rx:
            ser.write(b"L\n")
            l = resposta("L", 3)
            ok = ok and bool(l) and l[1] == "1"
        print(f"  radio: R={r} -> {'OK' if ok else 'FAILED'}")
        return ok

    recuperacoes = 0
    sem_serial = 0

    def reabrir_serial(ciclo):
        nonlocal th_leitor
        txt = (f"cycle {ciclo}: no response; reader thread "
               f"{'alive' if th_leitor.is_alive() else 'DEAD'}, "
               f"last reading {time.time() - vivo['t']:.1f} s ago, {vivo['linhas']} lines read")
        print(f"  [!] {txt} -> reopening {a.porta}")
        try:
            ser.close()
            time.sleep(0.5)
            ser.open()
            ser.reset_input_buffer()
            txt += " | port reopened"
        except Exception as e:
            txt += f" | failed to reopen: {e!r}"
        if not th_leitor.is_alive():
            th_leitor = threading.Thread(target=leitor, daemon=True)
            th_leitor.start()
            txt += " | thread reiniciada"
        evento("SERIAL_REABERTA", txt)
    n_ok_tx = n_ok_rf = n_ok_rx = 0
    try:
        time.sleep(1.0)
        if not preparar_radio():
            print("[WARNING] the radio did not confirm R/L; continuing (automatic recovery will retry).")
        ciclo = 0
        i = 0
        while a.ciclos == 0 or ciclo < a.ciclos:
            ciclo += 1
            pkt = linhas[i % len(linhas)]
            i += 1
            # ---------- mode of this cycle (sensitivity) ----------
            modo, atten_cmd = "", None
            em_verif = False
            if pontos_varr and not fila_varr and time.time() >= prox_varr:
                fila_varr = [p for p in pontos_varr for _ in range(a.varredura_n)]
                prox_varr = (time.time() + 60 * a.varredura_cada) if a.varredura_cada > 0 else float("inf")
                evento("VARREDURA", f"start: {a.varredura} x {a.varredura_n}")
                print(f"  >> PER sweep {a.varredura} dB, {a.varredura_n} packets/point")
            if ref_forcados > 0:
                modo, atten_cmd = "ref", a.atten_ref
                ref_forcados -= 1
                em_verif = True
            elif a.ref_cada and (a.escada or fila_varr) and ciclo % a.ref_cada == 0:
                modo, atten_cmd = "ref", a.atten_ref
            elif fila_varr:
                modo, atten_cmd = "varr", fila_varr.pop(0)
            elif esc:
                modo, atten_cmd = "esc", esc.v
            if atten_cmd is not None and atten_cmd != estado_ctl["atten"]:
                if comandar("tx_atten", atten_cmd):
                    estado_ctl["atten"] = atten_cmd
                    time.sleep(0.05)
                else:
                    modo = modo + "_falhaatt"
            atten, df = ler_rpc("tx_atten", ciclo), ler_rpc("tx_df", ciclo)
            if controle:
                atten, df = estado_ctl["atten"], estado_ctl["df"]
            t0, iso0 = agora()                    # after XML-RPC: the TX goes out right away
            linha = {**comum, "t_epoch": f"{t0:.3f}", "t_iso": iso0, "ciclo": ciclo,
                     "tx_atten_db": atten, "tx_df_hz": df, "recuperacoes": recuperacoes}
            precisa_r = False

            # ---------- 1) Si4468 TX ----------
            if not a.sem_tx:
                limpar(q_tx)
                ser.write(b"T:" + pkt.encode("ascii") + b"\n")
                r = esperar(q_tx, 4.0)
                linha["tx_seq"] = pkt[:4]
                if r is None:
                    linha["tx_status"] = "SEM_RESPOSTA_SERIAL"
                    precisa_r = True
                    sem_serial += 1
                    if sem_serial >= 2:          # 2 in a row: reopen the port and make sure the reader thread runs
                        sem_serial = 0
                        reabrir_serial(ciclo)
                else:
                    sem_serial = 0
                if r is not None:
                    _, d = r
                    try:
                        st = int(d["status"])
                        vbat_v(d["vbat_adc"]), temp_c(d["temp_adc"])
                    except ValueError:            # corrupted TX line on the serial port
                        evento("LINHA_CORROMPIDA", "TX," + ",".join(d.values()))
                        linha["tx_status"] = "LINHA_CORROMPIDA"
                        r = None
                if r is not None:
                    linha.update(tx_status=st, tx_t_tune_us=d["t_tune_us"], tx_t_tx_ms=d["t_tx_ms"],
                                 tx_cts_us=d["cts_us"], tx_vbat_V=vbat_v(d["vbat_adc"]),
                                 tx_temp_C=temp_c(d["temp_adc"]), tx_estado_pre=d["estado_pre"],
                                 tx_estado_pos=d["estado_pos"], tx_resets=d["resets"])
                    if st == 0:
                        n_ok_tx += 1
                    if st in (1, 6) or d["estado_pre"] in ("0", "15", "255"):
                        precisa_r = True
                # burst at the Pluto: metric issued 0.3 to 1.6 s after the command
                fim = t0 + 1.6
                while time.time() < fim:
                    time.sleep(0.05)
                cand = [m for (tm, m) in list(metricas) if t0 + 0.3 <= tm <= t0 + 1.6]
                if cand:
                    m = cand[-1]
                    n_ok_rf += 1
                    if m.get("cfo_pre_hz") is not None:
                        cfo_hist.append(float(m.get("cfo_pre_hz")))
                    linha.update(rf_ok=1, rf_rssi_dbfs=m.get("rssi_dbfs"), rf_snr_db=m.get("snr_db"),
                                 rf_cfo_pre_hz=m.get("cfo_pre_hz"), rf_dev_hz=m.get("dev_hz"),
                                 rf_rajada_ms=m.get("rajada_ms"))
                else:
                    linha["rf_ok"] = 0

            # ---------- 2) Si4468 RX ----------
            if not a.sem_rx and not precisa_r:
                limpar(q_rx)
                t1 = time.time()
                enviar_pluto(b"T:" + pkt.encode("ascii"))
                linha["rx_seq_env"] = pkt[:4]
                r = esperar(q_rx, a.timeout_rx)
                if r is None:
                    linha["rx_ok"] = 0
                else:
                    trx, d = r
                    try:
                        seq, e = identificar(bytes.fromhex(d["payload_hex"])[:PKT], PKT, len(linhas) + a.inicio)
                    except ValueError:
                        seq, e = "", ""
                    ok = (f"{seq:04d}" == pkt[:4]) if isinstance(seq, int) else False
                    if d["ph_pend"] == "FF" and d["modem_pend"] == "FF":
                        ok = False
                        precisa_r = True
                    try:
                        afc = int(d["afc"])
                        rs = int(d["rssi_latch"])
                    except ValueError:            # corrupted RX line: counted as lost
                        evento("LINHA_CORROMPIDA", "RX," + ",".join(d.values()))
                        afc, rs, ok = 0, 0, False
                    linha.update(rx_ok=1 if ok else 0, rx_seq=seq, rx_erros_bit=e, rx_rssi_latch=rs,
                                 rx_rssi_dbm_aprox=round(rs / 2 - 134, 1), rx_afc=afc,
                                 rx_afc_hz=round(afc * AFC_HZ_POR_UNID, 0), rx_n_preamb=d["n_preamb"],
                                 rx_n_sync=d["n_sync"], rx_n_sync_inv=d["n_sync_inv"],
                                 rx_atraso_s=round(trx - t1, 3))
                    if ok and e == 0:
                        n_ok_rx += 1
                # success = correct packet with no bit error (what a CRC would accept)
                sucesso = 1 if (linha.get("rx_ok") == 1 and linha.get("rx_erros_bit") == 0) else 0
                linha.update(rx_modo=modo, rx_atten_db=atten, rx_sucesso=sucesso)
                if modo == "esc":
                    esc.atualizar(sucesso)
                    # staircase stuck at a limit = something wrong (dead RX or signal always too strong)
                    esc_no_limite = esc_no_limite + 1 if esc.v in (esc.vmin, esc.vmax) else 0
                    if esc_no_limite == 6:
                        evento("ESCADA_LIMITE", f"cycle {ciclo}: staircase stuck at {esc.v} dB")
                        print(f"  [!] staircase stuck at its limit ({esc.v} dB): check the link")
                if modo == "ref" and em_verif:
                    verif["n"] += 1
                    verif["ok"] += sucesso
                    if sucesso:
                        verif["rssi"].append(float(linha["rx_rssi_dbm_aprox"]))
                        verif["afc"].append(float(linha["rx_afc_hz"]))
                    if ref_forcados == 0:        # end of the check block: summary
                        med = lambda v: sorted(v)[len(v) // 2] if v else float("nan")
                        rs, af = med(verif["rssi"]), med(verif["afc"])
                        if rssi_ref_base is None and verif["rssi"]:
                            rssi_ref_base = rs
                        drs = rs - rssi_ref_base if rssi_ref_base is not None else float("nan")
                        bom = verif["ok"] == verif["n"]
                        txt = (f"{verif['origem']}: {verif['ok']}/{verif['n']} packets at {a.atten_ref} dB, "
                               f"RSSI {rs:.1f} dBm approx (delta {drs:+.1f} dB from the first), AFC {af:.0f} Hz")
                        evento("VERIF_NOMINAL" if bom else "VERIF_NOMINAL_FALHOU", txt)
                        print(f"  {'[ok]' if bom else '[!!]'} check at nominal power - {txt}")
                        if not bom and not gr_suspeito():
                            precisa_r = True
                        verif = {"n": 0, "ok": 0, "rssi": [], "afc": [], "origem": ""}
                if esc:
                    linha.update(esc_passo_db=esc.passo_atual, esc_reversoes=len(esc.reversoes),
                                 esc_limiar_db=esc.limiar)
                if modo == "ref" and not em_verif:   # the check block has its own rule
                    falhas_ref = 0 if sucesso else falhas_ref + 1
                    if falhas_ref >= 2:          # 2 reference packets lost in a row = functional failure
                        falhas_ref = 0
                        if not gr_suspeito():
                            evento("REF_FALHOU", f"cycle {ciclo}: 2 reference packets lost")
                            precisa_r = True

            # ---------- follow the Si4468 frequency ----------
            if a.seguir_freq and ciclo % 10 == 0 and len(cfo_hist) >= 5:
                med = sorted(cfo_hist)[len(cfo_hist) // 2]
                if abs(med - estado_ctl["df"]) > 25 and comandar("tx_df", round(med)):
                    evento("TX_DF", f"cycle {ciclo}: tx_df {estado_ctl['df']:.0f} -> {med:.0f} Hz")
                    estado_ctl["df"] = round(med)

            # ---------- radio events and recovery ----------
            while not eventos_radio.empty():
                eventos_radio.get_nowait()
                precisa_r = True
            if precisa_r:
                recuperacoes += 1
                evento("RECUPERACAO", f"cycle {ciclo}: R + L")
                print(f"  [!] cycle {ciclo}: recovering the radio (R + L)")
                preparar_radio()
                falhas_ref = 0
                if a.escada or pontos_varr:      # confirm the link at nominal power
                    ref_forcados = max(ref_forcados, min(3, max(1, a.ref_inicio)))
                    verif = {"n": 0, "ok": 0, "rssi": [], "afc": [], "origem": f"after recovery (cycle {ciclo})"}

            log_c.linha(linha)
            print(f"[{ciclo:5d}] {pkt[:4]} TX={linha.get('tx_status', '-')} "
                  f"RF: {linha.get('rf_rssi_dbfs', '-')} dBFS cfo={linha.get('rf_cfo_pre_hz', '-')} | "
                  f"RX: ok={linha.get('rx_ok', '-')} err={linha.get('rx_erros_bit', '-')} "
                  f"rssi={linha.get('rx_rssi_dbm_aprox', '-')} afc={linha.get('rx_afc_hz', '-')} Hz | "
                  f"TX ok {n_ok_tx}  RF ok {n_ok_rf}  RX ok {n_ok_rx}"
                  + (f" | {modo} {atten} dB -> {'OK' if linha.get('rx_sucesso') else 'lost'}"
                     f" lim~{linha.get('esc_limiar_db', '')}" if modo else ""))

            if a.tlm_cada and ciclo % a.tlm_cada == 0:
                ser.write(b"Q\n")
                ser.write(b"H\n")
                time.sleep(1.0)               # full telemetry takes ~0.5 s
    except KeyboardInterrupt:
        print("\nInterrupted by the user.")
    finally:
        try:
            ser.write(b"Q\n")
            ser.write(b"H\n")
            time.sleep(1.5)
            ser.write(b"S\n")
            time.sleep(0.3)
        except Exception:
            pass
        if controle and rpc:                  # restore GNU Radio as it was
            if atten_orig is not None:
                comandar("tx_atten", atten_orig)
            if df_orig is not None and a.seguir_freq:
                comandar("tx_df", df_orig)
        parar.set()
        time.sleep(0.3)
        ser.close()
        for g in (log_c, log_tlm, log_rxs, log_ev):
            g.fechar()
        print(f"\nSummary: TX ok={n_ok_tx}  bursts at the Pluto={n_ok_rf}  RX without error={n_ok_rx}  "
              f"recoveries={recuperacoes}")


if __name__ == "__main__":
    main()
