// ina3221_log.ino - Nucleo-L476RG (STM32duino) reading the INA3221, channel 1
// Validation of the INA3221 against an Agilent 34401A
//
// Wiring: Nucleo I2C1 (D15 = SCL/PB8, D14 = SDA/PB9), INA3221 at 0x40 (A0 to GND)
// Serial output (ST-Link VCP, 115200): t_ms,vsh_uV,vbus_mV,i_mA
// Lines starting with '#' are metadata (configuration) and are stored by the PC script.

#include <Wire.h>

#define INA_ADDR      0x40
#define REG_CFG       0x00
#define REG_SH1       0x01
#define REG_BUS1      0x02
#define REG_MASK      0x0F   // Mask/Enable; bit 0 = CVRF (conversion ready)
#define REG_MFR_ID    0xFE   // should read 0x5449 ("TI")
#define REG_DIE_ID    0xFF   // should read 0x3220

#define R_SHUNT_OHM   0.100f

// ---- Configuration: use the same as in the radiation test ----
// AVG: 0=1, 1=4, 2=16, 3=64, 4=128, 5=256, 6=512, 7=1024
// CT : 0=140us, 1=204us, 2=332us, 3=588us, 4=1.1ms, 5=2.116ms, 6=4.156ms, 7=8.244ms
#define AVG_CODE      2      // 16 averages
#define VBUS_CT_CODE  4      // 1.1 ms
#define VSH_CT_CODE   4      // 1.1 ms
#define MODE_CODE     7      // shunt and bus, continuous
// Only channel 1 enabled (bit 14)
static const uint16_t CFG = (1u << 14) | (AVG_CODE << 9) | (VBUS_CT_CODE << 6)
                          | (VSH_CT_CODE << 3) | MODE_CODE;

static const uint16_t AVG_N[8]  = {1, 4, 16, 64, 128, 256, 512, 1024};
static const float    CT_US[8]  = {140, 204, 332, 588, 1100, 2116, 4156, 8244};

void printHeader(uint16_t rb);

bool writeReg(uint8_t reg, uint16_t val) {
  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg);
  Wire.write(val >> 8);
  Wire.write(val & 0xFF);
  return Wire.endTransmission() == 0;
}

bool readReg(uint8_t reg, uint16_t &val) {
  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(INA_ADDR, 2) != 2) return false;
  val = ((uint16_t)Wire.read() << 8) | Wire.read();
  return true;
}

// 13-bit signed, left-aligned: shift right by 3 keeping the sign
static inline int16_t to13(uint16_t raw) { return ((int16_t)raw) >> 3; }

void setup() {
  Serial.begin(115200);
  while (!Serial) {}
  Wire.begin();
  Wire.setClock(400000);

  uint16_t mfr = 0, die = 0;
  readReg(REG_MFR_ID, mfr);
  readReg(REG_DIE_ID, die);
  Serial.print("# MFR_ID=0x"); Serial.print(mfr, HEX);
  Serial.print(" DIE_ID=0x");  Serial.println(die, HEX);

  writeReg(REG_CFG, 0x8000);           // reset
  delay(10);
  writeReg(REG_CFG, CFG);
  uint16_t rb = 0;
  readReg(REG_CFG, rb);

  printHeader(rb);
}

void printHeader(uint16_t rb) {
  float t_conv_ms = AVG_N[AVG_CODE] * (CT_US[VSH_CT_CODE] + CT_US[VBUS_CT_CODE]) / 1000.0f;
  Serial.print("# CFG=0x"); Serial.print(rb, HEX);
  Serial.print(" AVG=");     Serial.print(AVG_N[AVG_CODE]);
  Serial.print(" VSH_CT_us="); Serial.print(CT_US[VSH_CT_CODE], 0);
  Serial.print(" VBUS_CT_us="); Serial.print(CT_US[VBUS_CT_CODE], 0);
  Serial.print(" T_update_ms="); Serial.print(t_conv_ms, 2);
  Serial.print(" R_SHUNT="); Serial.println(R_SHUNT_OHM, 3);
  Serial.println("# t_ms,vsh_uV,vbus_mV,i_mA");
}

void loop() {
  // any received character (the PC script sends 'c') prints the configuration again
  if (Serial.available()) {
    while (Serial.available()) Serial.read();
    uint16_t rb = 0; readReg(REG_CFG, rb);
    printHeader(rb);
  }
  uint16_t mask;
  if (!readReg(REG_MASK, mask)) { Serial.println("# ERR I2C"); delay(100); return; }
  if (!(mask & 0x0001)) return;        // wait for a new conversion (CVRF; reading clears the flag)

  uint16_t rsh, rbus;
  if (!readReg(REG_SH1, rsh) || !readReg(REG_BUS1, rbus)) { Serial.println("# ERR I2C"); return; }

  int32_t vsh_uV  = (int32_t)to13(rsh) * 40;   // 40 uV/LSB
  int32_t vbus_mV = (int32_t)to13(rbus) * 8;   // 8 mV/LSB
  float   i_mA    = vsh_uV / 1000.0f / R_SHUNT_OHM;

  Serial.print(millis());   Serial.print(',');
  Serial.print(vsh_uV);     Serial.print(',');
  Serial.print(vbus_mV);    Serial.print(',');
  Serial.println(i_mA, 2);
}
