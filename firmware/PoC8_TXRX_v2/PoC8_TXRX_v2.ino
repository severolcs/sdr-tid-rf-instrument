// =====================================================================
// PoC8 - Si4468 TX + RX firmware with telemetry - v2 (= v1b: detection of an unresponsive radio)
// Board: STM32 Nucleo L476RG (STM32duino core) + Si4468 board
//   RF_CS = D10, RF_SDN = D9, RF_NIRQ = D3
//   Uses radio_config_Si4468_TXRX_v1.h (WDS "Bidirectional packet": 2GFSK 1.2 kbps,
//   1.2 kHz deviation, fixed 64-B packet, PN9, no CRC, 11.9 kHz RX filter).
//
// Serial 115200 8N1. Commands from the PC, one per line (terminated by '\n'):
//   T:<64 ASCII characters>   transmits the 64 bytes (resumes listening afterwards, if it was in RX)
//   X:<128 hex digits>        transmits 64 binary bytes
//   L                         starts continuous reception (listen)
//   S                         stops reception (radio in READY)
//   Q                         reception counters (RXS line)
//   H                         full telemetry (TLM line, same as PoC6)
//   R                         radio reset (SDN) + configuration reload (listening off)
//   P                         lists the properties that differ from the config (PROP,...)
//
// Responses (one CSV line each):
//   BOOT,<fw>,<causa_reset>,<ok>,<part>,<cfg_err>,<tentativas>
//   TX,...   same as PoC6 (same fields, so older host scripts keep working)
//   RX,<n_rx>,<uptime_ms>,<rssi_latch>,<rssi_atual>,<afc>,<ph_pend>,<modem_pend>,
//      <n_bytes>,<n_preamb>,<n_sync>,<n_sync_inv>,<payload_hex>
//        rssi_*: raw Si4468 value (0.5 dB/unit; dBm ~ raw/2 - 134, to be calibrated)
//        afc   : AFC_FREQ_OFFSET (two's complement, raw; scale calibrated in test B6)
//        payload_hex: 64 bytes with PN9 already removed (the Si4468 removes the whitening)
//   RXS,<n_rx>,<n_preamb>,<n_sync>,<n_sync_inv>,<n_rearmes>,<n_fifo_err>,<escutando>,<uptime_ms>
//   L,<ok>  /  S,<ok>
//   TLM, R, PROP, EVT, ERR, ALIVE   as in PoC6
//
// Reception: START_RX with RXVALID -> READY (the firmware reads the FIFO and re-arms) and
// RXINVALID/RXTIMEOUT -> RX (the radio itself resumes listening).
// Interrupts on nIRQ: PH (PACKET_SENT, PACKET_RX, CRC_ERROR), MODEM (PREAMBLE_DETECT,
// SYNC_DETECT, INVALID_SYNC) e CHIP (CMD_ERROR, FIFO underflow/overflow).
//
// Serial buffers: copy build_opt.h (same folder) with
//   -DSERIAL_RX_BUFFER_SIZE=256 -DSERIAL_TX_BUFFER_SIZE=512
// =====================================================================
#define FW_VERSAO "PoC8_TXRX_v2"

#define LER_CAUSA_RESET 0
#define DEBUG_BOOT     1
#define USAR_WATCHDOG  0
#define USAR_ADC_STM   0

// MODEM_RSSI_CONTROL (group 0x20, property 0x4C): LATCH = 2 (latches the RSSI at sync).
// WDS generated 0x09; the averaging bits are kept and only the LATCH field (bits 2:0) is changed.
#define RSSI_LATCH_SYNC 0x02

#include <SPI.h>
#if USAR_WATCHDOG
  #include <IWatchdog.h>
#endif
#if USAR_ADC_STM
  #include "stm32yyxx_ll_adc.h"
#endif
#include "radio_config_Si4468_TXRX_v1.h"

#if USAR_WATCHDOG
  #define WDT_RELOAD() IWatchdog.reload()
#else
  #define WDT_RELOAD() do {} while (0)
#endif

#if DEBUG_BOOT
  #define DBG(msg) do { Serial.println("DBG," msg); Serial.flush(); } while (0)
#else
  #define DBG(msg) do {} while (0)
#endif
#define RF_CS    D10
#define RF_SDN   D9
#define RF_NIRQ  D3
#define PKT_LEN  64

SPISettings spiCfg(1000000, MSBFIRST, SPI_MODE0);
const uint8_t config_array[] = RADIO_CONFIGURATION_DATA_ARRAY;

// INT_CTL_ENABLE=0x07 (PH+MODEM+CHIP), PH=0x38 (PACKET_SENT|PACKET_RX|CRC_ERROR),
// MODEM=0x23 (SYNC_DETECT|PREAMBLE_DETECT|INVALID_SYNC), CHIP=0x28 (CMD_ERROR|FIFO_UNDER_OVER)
const uint8_t INT_CFG[] = {0x11, 0x01, 0x04, 0x00, 0x07, 0x38, 0x23, 0x28};

// START_RX: channel 0, immediate, length from config, TIMEOUT->RX, VALID->READY, INVALID->RX
const uint8_t START_RX_CMD[] = {0x32, 0x00, 0x00, 0x00, 0x00, 0x08, 0x03, 0x08};

enum {
  TX_OK = 0, TX_SEM_RESPOSTA = 1, TX_NAO_INICIOU = 2,
  TX_TIMEOUT_FIM = 3, TX_SEM_PACKET_SENT = 4, TX_ERRO_SPI = 5,
  TX_RADIO_SEM_CONFIG = 6
};

struct TxRes {
  uint8_t status, pre, pos, phPend, chipPend;
  uint32_t tuneUs, txMs;
};

uint8_t  pkt[PKT_LEN];
uint8_t  rxBuf[PKT_LEN];
char     rxLinha[200];
uint16_t rxLen = 0;
bool     rxEstouro = false;

uint32_t nTx = 0, ctsFalhas = 0, txFalhas = 0, resets = 0;
uint32_t nRx = 0, nPreamb = 0, nSync = 0, nSyncInv = 0, nRearmes = 0, nFifoErr = 0;
uint32_t causaReset = 0;
uint32_t ctsTimeoutUs = 50000;

bool     escutando = false;
bool     recebeuComando = false;
uint32_t ultimoAviso = 0;
bool     bootOk = false;
uint16_t bootPart = 0;
uint32_t ultimaChecagem = 0;
uint8_t  estadoAnterior = 3;

// ---------------------------------------------------------------------
// Low-level SPI
// ---------------------------------------------------------------------
static inline void csLow()  { SPI.beginTransaction(spiCfg); digitalWrite(RF_CS, LOW); }
static inline void csHigh() { digitalWrite(RF_CS, HIGH); SPI.endTransaction(); }

bool waitCTS() {
  const uint32_t timeout_us = ctsTimeoutUs;
  uint32_t t0 = micros();
  do {
    csLow();
    SPI.transfer(0x44);
    uint8_t c = SPI.transfer(0x00);
    csHigh();
    if (c == 0xFF) return true;
    delayMicroseconds(10);
  } while (micros() - t0 < timeout_us);
  ctsFalhas++;
  return false;
}

bool sendCmd(const uint8_t* cmd, uint8_t len) {
  if (!waitCTS()) return false;
  csLow();
  for (uint8_t i = 0; i < len; i++) SPI.transfer(cmd[i]);
  csHigh();
  return true;
}

bool readResp(uint8_t* buf, uint8_t n) {
  const uint32_t timeout_us = ctsTimeoutUs;
  uint32_t t0 = micros();
  do {
    csLow();
    SPI.transfer(0x44);
    uint8_t c = SPI.transfer(0x00);
    if (c == 0xFF) {
      for (uint8_t i = 0; i < n; i++) buf[i] = SPI.transfer(0x00);
      csHigh();
      return true;
    }
    csHigh();
    delayMicroseconds(10);
  } while (micros() - t0 < timeout_us);
  ctsFalhas++;
  return false;
}

bool cmdResp(const uint8_t* cmd, uint8_t len, uint8_t* resp, uint8_t n) {
  return sendCmd(cmd, len) && readResp(resp, n);
}

// ---------------------------------------------------------------------
// Radio functions
// ---------------------------------------------------------------------
bool partInfo(uint16_t &part, uint8_t &chiprev, uint32_t &cts_us) {
  const uint8_t cmd[] = {0x01};
  if (!sendCmd(cmd, 1)) return false;
  uint32_t t0 = micros();
  uint8_t r[8];
  if (!readResp(r, 8)) return false;
  cts_us = micros() - t0;
  chiprev = r[0];
  part = ((uint16_t)r[1] << 8) | r[2];
  return true;
}

uint8_t getState() {
  const uint8_t cmd[] = {0x33};
  uint8_t r[2];
  if (!cmdResp(cmd, 1, r, 2)) return 0xFF;
  // MISO stuck at 1 (radio unpowered / disconnected): CTS looks "ready" and the
  // response is all 0xFF. Treat it as no response (it used to become state 15).
  if (r[0] == 0xFF && r[1] == 0xFF) return 0xFF;
  return r[0] & 0x0F;
}

// GET_INT_STATUS clearing everything; r[2]=PH_PEND, r[4]=MODEM_PEND, r[6]=CHIP_PEND
bool getIntStatusClear(uint8_t* r8) {
  const uint8_t cmd[] = {0x20, 0x00, 0x00, 0x00};
  return cmdResp(cmd, 4, r8, 8);
}

bool getChipStatus(uint8_t* r4) {
  const uint8_t cmd[] = {0x23, 0xFF};
  return cmdResp(cmd, 2, r4, 4);
}

// GET_MODEM_STATUS without clearing pending flags:
// r[0]=MODEM_PEND r[1]=MODEM_STATUS r[2]=CURR_RSSI r[3]=LATCH_RSSI r[4..5]=ANT1/2 r[6..7]=AFC
bool getModemStatus(uint8_t* r8) {
  const uint8_t cmd[] = {0x22, 0xFF};
  return cmdResp(cmd, 2, r8, 8);
}

bool readAdc(uint16_t &vbat, uint16_t &temp) {
  const uint8_t cmd[] = {0x14, 0x18, 0x00};
  uint8_t r[6];
  if (!cmdResp(cmd, 3, r, 6)) return false;
  vbat = ((uint16_t)r[2] << 8) | r[3];
  temp = ((uint16_t)r[4] << 8) | r[5];
  return true;
}

// Properties changed by the firmware after the config (not counted as differences)
bool alteradaPeloFirmware(uint8_t grp, uint8_t prop) {
  if (grp == 0x01) return true;                    // interrupts (INT_CFG)
  if (grp == 0x20 && prop == 0x4C) return true;    // MODEM_RSSI_CONTROL (latch)
  return false;
}

bool reescritaDepois(uint16_t idxEntrada, uint8_t grp, uint8_t prop) {
  uint16_t idx = idxEntrada + config_array[idxEntrada] + 1;
  while (idx < sizeof(config_array)) {
    uint8_t len = config_array[idx];
    if (len == 0) break;
    const uint8_t* c = &config_array[idx + 1];
    if (c[0] == 0x11 && c[1] == grp && prop >= c[3] && prop < c[3] + c[2]) return true;
    idx += len + 1;
  }
  return false;
}

void conferirPropriedades(uint16_t &nBytes, uint16_t &nErros) {
  nBytes = 0; nErros = 0;
  uint16_t idx = 0;
  while (idx < sizeof(config_array)) {
    uint8_t len = config_array[idx];
    if (len == 0) break;
    const uint8_t* c = &config_array[idx + 1];
    if (c[0] == 0x11 && c[2] <= 16) {
      uint8_t q[] = {0x12, c[1], c[2], c[3]};
      uint8_t r[16];
      bool ok = cmdResp(q, 4, r, c[2]);
      for (uint8_t i = 0; i < c[2]; i++) {
        if (alteradaPeloFirmware(c[1], c[3] + i)) continue;
        if (reescritaDepois(idx, c[1], c[3] + i)) continue;
        nBytes++;
        if (!ok || r[i] != c[4 + i]) nErros++;
      }
    }
    idx += len + 1;
    WDT_RELOAD();
  }
}

void listarDivergencias() {
  uint16_t idx = 0, n = 0;
  while (idx < sizeof(config_array)) {
    uint8_t len = config_array[idx];
    if (len == 0) break;
    const uint8_t* c = &config_array[idx + 1];
    if (c[0] == 0x11 && c[2] <= 16) {
      uint8_t q[] = {0x12, c[1], c[2], c[3]};
      uint8_t r[16];
      bool ok = cmdResp(q, 4, r, c[2]);
      for (uint8_t i = 0; i < c[2]; i++) {
        if (alteradaPeloFirmware(c[1], c[3] + i)) continue;
        if (reescritaDepois(idx, c[1], c[3] + i)) continue;
        if (!ok || r[i] != c[4 + i]) {
          char s[48];
          snprintf(s, sizeof(s), "PROP,%02X,%02X,%02X,%02X", c[1], c[3] + i, c[4 + i], ok ? r[i] : 0xFF);
          Serial.println(s);
          n++;
        }
      }
    }
    idx += len + 1;
    WDT_RELOAD();
  }
  char s[24];
  snprintf(s, sizeof(s), "PROP_FIM,%u", n);
  Serial.println(s);
}

// Sets the RSSI latch at sync (reads the current value and changes only bits 2:0)
bool ajustarRssiLatch() {
  const uint8_t q[] = {0x12, 0x20, 0x01, 0x4C};
  uint8_t v;
  if (!cmdResp(q, 4, &v, 1)) return false;
  uint8_t novo = (v & 0xF8) | RSSI_LATCH_SYNC;
  const uint8_t setp[] = {0x11, 0x20, 0x01, 0x4C, novo};
  return sendCmd(setp, sizeof(setp));
}

bool radioInit(uint16_t &part, uint8_t &cfgErr) {
  digitalWrite(RF_SDN, HIGH);
  delay(20);
  digitalWrite(RF_SDN, LOW);
  delay(20);

  cfgErr = 0;
  part = 0;
  uint16_t idx = 0;
  bool primeiro = true;
  ctsTimeoutUs = 200000;
  while (idx < sizeof(config_array)) {
    uint8_t len = config_array[idx];
    if (len == 0) break;
    if (!sendCmd(&config_array[idx + 1], len)) {
      cfgErr++;
#if DEBUG_BOOT
      char d[64];
      snprintf(d, sizeof(d), "DBG,cfg failed: cmd=0x%02X pos=%u", config_array[idx + 1], idx);
      Serial.println(d);
#endif
      if (primeiro) { cfgErr = 255; ctsTimeoutUs = 50000; return false; }
    }
    primeiro = false;
    ctsTimeoutUs = 1000000;
    idx += len + 1;
    WDT_RELOAD();
  }
  if (!sendCmd(INT_CFG, sizeof(INT_CFG))) cfgErr++;
  if (!ajustarRssiLatch()) cfgErr++;
  const uint8_t ready[] = {0x34, 0x03};            // the config ends in RX: back to READY
  if (!sendCmd(ready, sizeof(ready))) cfgErr++;
  const uint8_t clrFifos[] = {0x15, 0x03};         // clear RX and TX FIFOs
  if (!sendCmd(clrFifos, sizeof(clrFifos))) cfgErr++;
  uint8_t r[8];
  if (!getIntStatusClear(r)) cfgErr++;
  ctsTimeoutUs = 50000;

  uint8_t chiprev;
  uint32_t cts;
  if (!partInfo(part, chiprev, cts)) part = 0;
  return (part == 0x4468) && (cfgErr == 0);
}

// ---------------------------------------------------------------------
// Reception
// ---------------------------------------------------------------------
bool armarRx() {
  const uint8_t clrRx[] = {0x15, 0x02};            // FIFO_INFO: reset the RX FIFO
  if (!sendCmd(clrRx, sizeof(clrRx))) return false;
  uint8_t r[8];
  if (!getIntStatusClear(r)) return false;
  return sendCmd(START_RX_CMD, sizeof(START_RX_CMD));
}

void hexDe(const uint8_t* b, uint8_t n, char* out) {
  static const char H[] = "0123456789ABCDEF";
  for (uint8_t i = 0; i < n; i++) { out[2 * i] = H[b[i] >> 4]; out[2 * i + 1] = H[b[i] & 0x0F]; }
  out[2 * n] = 0;
}

// Services nIRQ while listening
void atenderRx() {
  uint8_t r[8];
  if (!getIntStatusClear(r)) return;
  bool tudoFF = true;
  for (uint8_t i = 0; i < 8; i++) if (r[i] != 0xFF) { tudoFF = false; break; }
  if (tudoFF) {                                     // radio not responding: stop listening
    escutando = false;
    char s[64];
    snprintf(s, sizeof(s), "EVT,RADIO_SEM_RESPOSTA_RX,%lu", (unsigned long)millis());
    Serial.println(s);
    estadoAnterior = 0xFF;
    return;
  }
  uint8_t ph = r[2], md = r[4], ch = r[6];
  if (md & 0x02) nPreamb++;
  if (md & 0x01) nSync++;
  if (md & 0x20) nSyncInv++;
  if (ch & 0x20) nFifoErr++;

  if (ph & 0x10) {                                  // PACKET_RX
    uint32_t t = millis();
    uint8_t m[8] = {0};
    getModemStatus(m);                              // latched RSSI and AFC of this packet
    const uint8_t fifoInfo[] = {0x15, 0x00};
    uint8_t fi[2] = {0, 0};
    cmdResp(fifoInfo, 2, fi, 2);
    uint8_t n = fi[0] > PKT_LEN ? PKT_LEN : fi[0];
    memset(rxBuf, 0, sizeof(rxBuf));
    if (n > 0) {
      csLow();
      SPI.transfer(0x77);                           // READ_RX_FIFO
      for (uint8_t i = 0; i < n; i++) rxBuf[i] = SPI.transfer(0x00);
      csHigh();
    }
    nRx++;
    int16_t afc = (int16_t)(((uint16_t)m[6] << 8) | m[7]);
    char hx[2 * PKT_LEN + 1];
    hexDe(rxBuf, PKT_LEN, hx);
    char s[240];
    snprintf(s, sizeof(s), "RX,%lu,%lu,%u,%u,%d,%02X,%02X,%u,%lu,%lu,%lu,%s",
             (unsigned long)nRx, (unsigned long)t, m[3], m[2], afc, ph, md, n,
             (unsigned long)nPreamb, (unsigned long)nSync, (unsigned long)nSyncInv, hx);
    Serial.println(s);
    armarRx();                                      // the radio went to READY: re-arm
  }
}

// ---------------------------------------------------------------------
// Transmission (same as PoC6)
// ---------------------------------------------------------------------
TxRes transmitir(const uint8_t* buf) {
  TxRes t = {TX_OK, 0xFF, 0xFF, 0, 0, 0, 0};
  uint8_t r[8];

  t.pre = getState();
  if (t.pre == 0xFF) { t.status = TX_SEM_RESPOSTA; return t; }
  if (t.pre == 0) { t.status = TX_RADIO_SEM_CONFIG; return t; }

  // If listening, leave RX before transmitting
  if (t.pre == 8 || t.pre == 6) {
    const uint8_t ready[] = {0x34, 0x03};
    if (!sendCmd(ready, sizeof(ready))) { t.status = TX_ERRO_SPI; return t; }
  }
  if (!getIntStatusClear(r)) { t.status = TX_ERRO_SPI; return t; }

  const uint8_t clrFifo[] = {0x15, 0x01};
  if (!sendCmd(clrFifo, 2)) { t.status = TX_ERRO_SPI; return t; }

  if (!waitCTS()) { t.status = TX_ERRO_SPI; return t; }
  csLow();
  SPI.transfer(0x66);
  for (uint8_t i = 0; i < PKT_LEN; i++) SPI.transfer(buf[i]);
  csHigh();

  const uint8_t startTx[] = {0x31, 0x00, 0x30, 0x00, PKT_LEN};
  if (!sendCmd(startTx, sizeof(startTx))) { t.status = TX_ERRO_SPI; return t; }
  uint32_t t0 = micros();

  bool emTx = false;
  while (micros() - t0 < 50000) {
    uint8_t s = getState();
    if (s == 0xFF) { t.status = TX_ERRO_SPI; return t; }
    if (s == 7) { emTx = true; break; }
  }
  uint32_t tTx0 = micros();
  t.tuneUs = tTx0 - t0;
  if (!emTx) {
    t.status = TX_NAO_INICIOU;
    t.pos = getState();
    return t;
  }

  bool irq = false;
  uint32_t m0 = millis();
  while (millis() - m0 < 2000) {
    if (digitalRead(RF_NIRQ) == LOW) { irq = true; break; }
  }
  t.txMs = (micros() - tTx0) / 1000;

  if (!irq) {
    t.status = TX_TIMEOUT_FIM;
  } else if (getIntStatusClear(r)) {
    t.phPend = r[2];
    t.chipPend = r[6];
    if (!(t.phPend & 0x20)) t.status = TX_SEM_PACKET_SENT;
  } else {
    t.status = TX_ERRO_SPI;
  }
  t.pos = getState();
  return t;
}

// ---------------------------------------------------------------------
// STM32 telemetry
// ---------------------------------------------------------------------
int32_t vddStm_mV() {
#if USAR_ADC_STM && defined(AVREF) && defined(__LL_ADC_CALC_VREFANALOG_VOLTAGE)
  return __LL_ADC_CALC_VREFANALOG_VOLTAGE(analogRead(AVREF), LL_ADC_RESOLUTION_12B);
#else
  return -1;
#endif
}

int32_t tempStm_C(int32_t vref_mV) {
#if USAR_ADC_STM && defined(ATEMP) && defined(__LL_ADC_CALC_TEMPERATURE)
  if (vref_mV <= 0) return -999;
  return __LL_ADC_CALC_TEMPERATURE(vref_mV, analogRead(ATEMP), LL_ADC_RESOLUTION_12B);
#else
  (void)vref_mV;
  return -999;
#endif
}

void textoCausaReset(uint32_t csr, char* out, size_t n) {
  out[0] = 0;
#if !LER_CAUSA_RESET
  (void)csr;
  strncpy(out, "NAO_LIDA", n);
  return;
#else
  struct { uint32_t bit; const char* nome; } f[] = {
    {RCC_CSR_LPWRRSTF, "LPWR"}, {RCC_CSR_WWDGRSTF, "WWDG"}, {RCC_CSR_IWDGRSTF, "IWDG"},
    {RCC_CSR_SFTRSTF, "SFT"},   {RCC_CSR_BORRSTF, "BOR"},   {RCC_CSR_PINRSTF, "PIN"},
    {RCC_CSR_OBLRSTF, "OBL"},   {RCC_CSR_FWRSTF, "FW"}
  };
  for (auto &x : f) {
    if (csr & x.bit) {
      if (out[0]) strncat(out, "+", n - strlen(out) - 1);
      strncat(out, x.nome, n - strlen(out) - 1);
    }
  }
  if (!out[0]) strncpy(out, "NENHUM", n);
#endif
}

// ---------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------
int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

void cmdTx(const char* id) {
  TxRes t = transmitir(pkt);
  nTx++;
  if (t.status != TX_OK) txFalhas++;

  uint16_t part = 0, vbat = 0, temp = 0;
  uint8_t chiprev = 0;
  uint32_t cts = 0;
  partInfo(part, chiprev, cts);
  readAdc(vbat, temp);

  char s[200];
  snprintf(s, sizeof(s), "TX,%s,%lu,%u,%u,%lu,%lu,%u,%02X,%02X,%lu,%04X,%u,%u,%lu,%lu,%lu,%lu",
           id, (unsigned long)nTx, t.status, t.pre, (unsigned long)t.tuneUs,
           (unsigned long)t.txMs, t.pos, t.phPend, t.chipPend, (unsigned long)cts, part,
           vbat, temp, (unsigned long)ctsFalhas, (unsigned long)txFalhas,
           (unsigned long)resets, (unsigned long)millis());
  Serial.println(s);
  if (escutando) armarRx();
}

void cmdTelemetria() {
  uint16_t part = 0, vbat = 0, temp = 0, pBytes = 0, pErros = 0;
  uint8_t chiprev = 0, cs[4] = {0, 0, 0, 0};
  uint32_t cts = 0;
  partInfo(part, chiprev, cts);
  uint8_t estado = getState();
  getChipStatus(cs);
  conferirPropriedades(pBytes, pErros);
  readAdc(vbat, temp);
  int32_t vdd = vddStm_mV();
  int32_t tst = tempStm_C(vdd);

  char s[220];
  snprintf(s, sizeof(s), "TLM,%lu,%04X,%02X,%u,%02X,%02X,%02X,%02X,%u,%u,%u,%u,%ld,%ld,%lu,%lu,%lu,%lu",
           (unsigned long)millis(), part, chiprev, estado, cs[0], cs[1], cs[2], cs[3],
           pBytes, pErros, vbat, temp, (long)vdd, (long)tst,
           (unsigned long)ctsFalhas, (unsigned long)txFalhas, (unsigned long)resets,
           (unsigned long)nTx);
  Serial.println(s);
  // note: reading the properties does not take the radio out of RX; a packet that arrives
  // during telemetry stays in the FIFO and is serviced next by loop()
}

void cmdContadores() {
  char s[120];
  snprintf(s, sizeof(s), "RXS,%lu,%lu,%lu,%lu,%lu,%lu,%u,%lu",
           (unsigned long)nRx, (unsigned long)nPreamb, (unsigned long)nSync,
           (unsigned long)nSyncInv, (unsigned long)nRearmes, (unsigned long)nFifoErr,
           escutando ? 1 : 0, (unsigned long)millis());
  Serial.println(s);
}

void cmdReset() {
  uint16_t part;
  uint8_t cfgErr;
  escutando = false;
  bool ok = radioInit(part, cfgErr);
  resets++;
  estadoAnterior = getState();
  char s[64];
  snprintf(s, sizeof(s), "R,%u,%04X,%u,%lu", ok ? 1 : 0, part, cfgErr, (unsigned long)resets);
  Serial.println(s);
}

void processarLinha(char* L, uint16_t n) {
  if (n == 1 && L[0] == 'H') { cmdTelemetria(); return; }
  if (n == 1 && L[0] == 'R') { cmdReset(); return; }
  if (n == 1 && L[0] == 'P') { listarDivergencias(); return; }
  if (n == 1 && L[0] == 'Q') { cmdContadores(); return; }
  if (n == 1 && L[0] == 'L') {
    bool ok = armarRx();
    escutando = ok;
    Serial.println(ok ? "L,1" : "L,0");
    return;
  }
  if (n == 1 && L[0] == 'S') {
    escutando = false;
    const uint8_t ready[] = {0x34, 0x03};
    Serial.println(sendCmd(ready, sizeof(ready)) ? "S,1" : "S,0");
    return;
  }

  if (n == 2 + PKT_LEN && L[0] == 'T' && L[1] == ':') {
    memcpy(pkt, L + 2, PKT_LEN);
    char id[5];
    for (int i = 0; i < 4; i++) id[i] = (L[2 + i] == ',') ? '_' : L[2 + i];
    id[4] = 0;
    cmdTx(id);
    return;
  }
  if (n == 2 + 2 * PKT_LEN && L[0] == 'X' && L[1] == ':') {
    for (int i = 0; i < PKT_LEN; i++) {
      int a = hexVal(L[2 + 2 * i]), b = hexVal(L[3 + 2 * i]);
      if (a < 0 || b < 0) { Serial.println("ERR,hex_invalido"); return; }
      pkt[i] = (uint8_t)((a << 4) | b);
    }
    char id[5];
    snprintf(id, sizeof(id), "%02X%02X", pkt[0], pkt[1]);
    cmdTx(id);
    return;
  }
  char s[64];
  snprintf(s, sizeof(s), "ERR,comando_invalido,len=%u,inicio=%.8s", n, L);
  Serial.println(s);
}

// ---------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("DBG,start");
  Serial.flush();

#if LER_CAUSA_RESET
  causaReset = RCC->CSR;
  RCC->CSR |= RCC_CSR_RMVF;
  DBG("reset cause read");
#endif
  DBG("serial ok");
  pinMode(RF_CS, OUTPUT);
  digitalWrite(RF_CS, HIGH);
  pinMode(RF_SDN, OUTPUT);
  pinMode(RF_NIRQ, INPUT_PULLUP);
#if USAR_ADC_STM
  analogReadResolution(12);
#endif
  DBG("pins ok");
  SPI.begin();
  DBG("spi ok");

#if USAR_WATCHDOG
  IWatchdog.begin(4000000);
  DBG("watchdog ok");
#endif

  uint16_t part = 0;
  uint8_t cfgErr = 0;
  bool ok = false;
  int tent = 0;
  while (tent < 5 && !ok) {
    tent++;
    ok = radioInit(part, cfgErr);
    WDT_RELOAD();
#if DEBUG_BOOT
    {
      char d[64];
      snprintf(d, sizeof(d), "DBG,init attempt %d: ok=%u part=%04X cfg_err=%u", tent, ok ? 1 : 0, part, cfgErr);
      Serial.println(d);
      Serial.flush();
    }
#endif
    if (!ok) delay(200);
  }

  char causa[48];
  textoCausaReset(causaReset, causa, sizeof(causa));
  char s[120];
  snprintf(s, sizeof(s), "BOOT,%s,%s,%u,%04X,%u,%d", FW_VERSAO, causa, ok ? 1 : 0, part, cfgErr, tent);
  Serial.println(s);
  bootOk = ok;
  bootPart = part;
}

void loop() {
  WDT_RELOAD();

  if (!recebeuComando && millis() - ultimoAviso >= 2000) {
    ultimoAviso = millis();
    char s[64];
    snprintf(s, sizeof(s), "ALIVE,%s,%lu,%u,%04X", FW_VERSAO, (unsigned long)millis(),
             bootOk ? 1 : 0, bootPart);
    Serial.println(s);
  }

  // Reception: service nIRQ as soon as it goes low
  if (escutando && digitalRead(RF_NIRQ) == LOW) atenderRx();

  // Watchdog (1 s): radio reset/no response and, while listening, re-arm if it left RX
  if (millis() - ultimaChecagem >= 1000 && Serial.available() == 0) {
    ultimaChecagem = millis();
    uint8_t e = getState();
    bool ruim = (e == 0 || e == 0xFF);
    bool eraRuim = (estadoAnterior == 0 || estadoAnterior == 0xFF);
    if (ruim && !eraRuim) {
      char s[64];
      snprintf(s, sizeof(s), "EVT,RADIO_%s,%lu", e == 0 ? "RESETADO" : "SEM_RESPOSTA",
               (unsigned long)millis());
      Serial.println(s);
      escutando = false;
    }
    if (escutando && !ruim && e != 8 && e != 6 && digitalRead(RF_NIRQ) == HIGH) {
      armarRx();
      nRearmes++;
    }
    estadoAnterior = e;
  }

  while (Serial.available() > 0) {
    recebeuComando = true;
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (rxEstouro) {
        Serial.println("ERR,linha_longa");
      } else if (rxLen > 0) {
        rxLinha[rxLen] = 0;
        processarLinha(rxLinha, rxLen);
      }
      rxLen = 0;
      rxEstouro = false;
      WDT_RELOAD();
    } else if (rxLen < sizeof(rxLinha) - 1) {
      rxLinha[rxLen++] = c;
    } else {
      rxEstouro = true;
    }
  }
}
