#include <math.h>
#include "cht8310.h"

// Регистри на CHT8310
// CHT8310 registers
#define CHT8310_REG_TEMP 0x00        // 13-bit температура (EM=0) / 13-bit temperature (EM=0)
#define CHT8310_REG_HUM 0x01         // 16-bit влажност (bit15 = OL) / 16-bit humidity (bit15 = OL)
#define CHT8310_REG_STATUS 0x02      // alert статус; четенето му чисти interrupt ALERT / alert status; reading it clears the interrupt ALERT
#define CHT8310_REG_CFG 0x03         // config: Mask/SD/ALTH/EM/TME/POL/ALT_SRC/ATM / config: Mask/SD/ALTH/EM/TME/POL/ALT_SRC/ATM
#define CHT8310_REG_CONV 0x04        // conversion rate (CR[2:0] в горния байт) / conversion rate (CR[2:0] in the high byte)
#define CHT8310_REG_TEMP_HIGH 0x05   // temperature high limit / горен температурен лимит
#define CHT8310_REG_TEMP_LOW 0x06    // temperature low limit / долен температурен лимит
#define CHT8310_REG_HUM_HIGH 0x07    // humidity high limit / горен лимит на влажността
#define CHT8310_REG_HUM_LOW 0x08     // humidity low limit / долен лимит на влажността
#define CHT8310_REG_ONESHOT 0x0F     // запис на произволна стойност стартира измерване / writing any value starts a measurement
#define CHT8310_REG_ID 0xFE          // manufacture ID = 0x5959 / manufacturer ID = 0x5959

// Mask=1, SD=1 (standby), TME=1, ALT_SRC=00 (температура ИЛИ влажност).
// Mask=1, SD=1 (standby), TME=1, ALT_SRC=00 (temperature OR humidity).
#define CHT8310_CFG_STANDBY_MASKED 0xC880
// Mask=0, SD=0 (continuous), TME=1, ALT_SRC=00 (температура ИЛИ влажност),
// ATM=0 (interrupt режим; ALERT се чисти при четене на status).
// Mask=0, SD=0 (continuous), TME=1, ALT_SRC=00 (temperature OR humidity),
// ATM=0 (interrupt mode; ALERT is cleared when reading status).
#define CHT8310_CFG_CONT_ALERT 0x0880
// CONSEC_FQ[1:0] = 01 -> 2 последователни нарушения (debounce).
// CONSEC_FQ[1:0] = 01 -> 2 consecutive violations (debounce).
#define CHT8310_FQ_2 0x0002

static uint8_t scl_pin = 20;
static uint8_t sda_pin = 22;
static uint8_t i2c_addr = 0x40;

static inline void sclHigh() {
  pinMode(scl_pin, OUTPUT);
  digitalWrite(scl_pin, HIGH);
}

static inline void sclLow() {
  pinMode(scl_pin, OUTPUT);
  digitalWrite(scl_pin, LOW);
}

static inline void sdaRelease() {
  pinMode(sda_pin, INPUT_PULLUP);
}

static inline void sdaLow() {
  pinMode(sda_pin, OUTPUT);
  digitalWrite(sda_pin, LOW);
}

static inline int sdaRead() {
  return digitalRead(sda_pin);
}

// Busy-wait: не отдаваме на RTOS по време на I2C транзакция/измерване.
// Busy-wait: do not yield to RTOS during I2C transaction/measurement.
static void busyWaitMs(uint32_t ms) {
  while (ms--) delayMicroseconds(1000);
}

static void i2cStart() {
  sdaRelease();
  sclHigh();
  delayMicroseconds(5);
  sdaLow();
  delayMicroseconds(5);
  sclLow();
  delayMicroseconds(2);
}

static void i2cStop() {
  sclLow();
  sdaLow();
  delayMicroseconds(2);
  sclHigh();
  delayMicroseconds(5);
  sdaRelease();
  delayMicroseconds(5);
}

// Връща true при ACK от сензора.
// Returns true on ACK from the sensor.
static bool i2cWriteByte(uint8_t value) {
  sclLow();
  for (uint8_t i = 0; i < 8; i++) {
    if (value & 0x80) {
      sdaRelease();
    } else {
      sdaLow();
    }
    value <<= 1;
    delayMicroseconds(1);
    sclHigh();
    delayMicroseconds(3);
    sclLow();
    delayMicroseconds(1);
  }

  sdaRelease();
  delayMicroseconds(1);
  sclHigh();
  delayMicroseconds(1);
  bool ack = (sdaRead() == LOW);
  sclLow();
  delayMicroseconds(1);
  return ack;
}

static uint8_t i2cReadByte(bool ack) {
  uint8_t value = 0;
  sdaRelease();

  for (uint8_t i = 0; i < 8; i++) {
    sclLow();
    delayMicroseconds(1);
    sclHigh();
    value <<= 1;
    if (sdaRead()) value++;
    delayMicroseconds(2);
  }

  sclLow();
  if (ack) {
    sdaLow();
  } else {
    sdaRelease();
  }
  delayMicroseconds(1);
  sclHigh();
  delayMicroseconds(2);
  sclLow();
  sdaRelease();
  return value;
}

// Чете 16-bit регистър (MSB, LSB) с repeated start.
// След LSB се дава NACK, затова сензорът не изпраща PEC байт.
// Reads a 16-bit register (MSB, LSB) with repeated start.
// NACK is sent after LSB, so the sensor does not send a PEC byte.
static bool readReg16(uint8_t reg, uint16_t *out) {
  i2cStart();
  if (!i2cWriteByte(i2c_addr << 1 | 0)) {
    i2cStop();
    return false;
  }
  if (!i2cWriteByte(reg)) {
    i2cStop();
    return false;
  }

  i2cStart();
  if (!i2cWriteByte(i2c_addr << 1 | 1)) {
    i2cStop();
    return false;
  }

  uint8_t msb = i2cReadByte(true);
  uint8_t lsb = i2cReadByte(false);
  i2cStop();

  *out = ((uint16_t)msb << 8) | lsb;
  return true;
}

static bool writeReg16(uint8_t reg, uint16_t value) {
  i2cStart();
  bool ok = i2cWriteByte(i2c_addr << 1 | 0);
  ok = ok && i2cWriteByte(reg);
  ok = ok && i2cWriteByte((uint8_t)(value >> 8));
  ok = ok && i2cWriteByte((uint8_t)(value & 0xFF));
  i2cStop();
  return ok;
}

void cht8310Init(uint8_t sclPin, uint8_t sdaPin) {
  scl_pin = sclPin;
  sda_pin = sdaPin;

  sdaRelease();
  sclHigh();
  busyWaitMs(5);

  // AD0 може да е вързан към GND/VCC/SDA/SCL -> 4 възможни адреса.
  // Избираме този, който връща manufacture ID 0x5959.
  // AD0 may be tied to GND/VCC/SDA/SCL -> 4 possible addresses.
  // Choose the one that returns manufacturer ID 0x5959.
  static const uint8_t addresses[] = {0x40, 0x44, 0x48, 0x4C};
  bool found = false;
  for (uint8_t i = 0; i < sizeof(addresses); i++) {
    uint16_t id = 0;
    i2c_addr = addresses[i];
    if (readReg16(CHT8310_REG_ID, &id) && id == 0x5959) {
      found = true;
      break;
    }
  }
  if (!found) i2c_addr = 0x40;  // default (AD0 = GND) / по подразбиране (AD0 = GND)

  // По подразбиране сензорът е в standby с изключен ALERT. Фоновият режим
  // и ALERT се включват от cht8310Arm() след всяко отчитане.
  // By default the sensor is in standby with ALERT disabled. Continuous mode
  // and ALERT are enabled by cht8310Arm() after each reading.
  writeReg16(CHT8310_REG_CFG, CHT8310_CFG_STANDBY_MASKED);
  busyWaitMs(2);
}

bool cht8310Read(float *temperature, float *humidity) {
  // В interrupt режим ALERT се задържа до четене на status регистъра.
  // Четем го първо, за да сме сигурни, че няма да се събудим веднага
  // след като заспим.
  // In interrupt mode ALERT is held until the status register is read.
  // Read it first to make sure we do not wake up immediately
  // after going to sleep.
  uint16_t status = 0;
  if (!readReg16(CHT8310_REG_STATUS, &status)) return false;

  // Спираме фоновия режим и маскираме ALERT, докато правим one-shot.
  // Stop continuous mode and mask ALERT while doing a one-shot.
  if (!writeReg16(CHT8310_REG_CFG, CHT8310_CFG_STANDBY_MASKED)) return false;

  // One-shot измерване: запис в 0x0F стартира единична конверсия T+H.
  // One-shot measurement: writing to 0x0F starts a single T+H conversion.
  if (!writeReg16(CHT8310_REG_ONESHOT, 0x0000)) {
    return false;
  }

  // Конверсията отнема ~20 ms (по datasheet/OpenBeken); изчакваме с margin.
  // Conversion takes ~20 ms (per datasheet/OpenBeken); wait with margin.
  busyWaitMs(25);

  uint16_t raw_temp = 0;
  uint16_t raw_hum = 0;
  if (!readReg16(CHT8310_REG_TEMP, &raw_temp)) return false;
  if (!readReg16(CHT8310_REG_HUM, &raw_hum)) return false;

  // 13-bit signed: стойността е в горните 13 бита, долните 3 са 0.
  // 13-bit signed: the value is in the upper 13 bits, the lower 3 are 0.
  int16_t t_signed = (int16_t)raw_temp;
  float t = (float)(t_signed >> 3) * 0.03125f;

  // bit15 е overflow (OL), изключваме го; 32768 = 100 %RH.
  // bit15 is overflow (OL), mask it out; 32768 = 100 %RH.
  float h = (float)(raw_hum & 0x7FFF) * 100.0f / 32768.0f;
  if (h > 100.0f) h = 100.0f;

  if (t < -45.0f || t > 125.0f || h < 0.0f) {
    return false;
  }

  *temperature = t;
  *humidity = h;
  return true;
}

// 13-bit signed формат (EM=0): temp = (raw >> 3) * 0.03125.
// 13-bit signed format (EM=0): temp = (raw >> 3) * 0.03125.
static uint16_t tempToRaw(float t) {
  long code = lroundf(t / 0.03125f);
  if (code < -4096) code = -4096;  // -128 °C
  if (code > 4095) code = 4095;    // +127.97 °C
  return (uint16_t)((int16_t)code << 3);
}

// 16-bit humidity формат: bits14..0 = RH * 2^15 / 100 (bit15 = OL).
// 16-bit humidity format: bits14..0 = RH * 2^15 / 100 (bit15 = OL).
static uint16_t humidToRaw(float rh) {
  if (rh < 0.0f) rh = 0.0f;
  if (rh > 100.0f) rh = 100.0f;
  long code = lroundf(rh * 32768.0f / 100.0f);
  if (code < 0) code = 0;
  if (code > 0x7FFF) code = 0x7FFF;
  return (uint16_t)code;
}

bool cht8310Arm(float centerTemp, float deltaTemp, float centerHum, float deltaHum,
                uint16_t convRate, bool alertDebounce) {
  if (!(deltaTemp >= 0.0625f)) deltaTemp = 0.0625f;
  if (!(deltaHum >= 0.5f)) deltaHum = 0.5f;

  uint16_t cfgStandby = CHT8310_CFG_STANDBY_MASKED;
  uint16_t cfgCont = CHT8310_CFG_CONT_ALERT;
  if (alertDebounce) {
    cfgStandby |= CHT8310_FQ_2;
    cfgCont |= CHT8310_FQ_2;
  }

  uint16_t tHigh = tempToRaw(centerTemp + deltaTemp);
  uint16_t tLow = tempToRaw(centerTemp - deltaTemp);
  uint16_t hHigh = humidToRaw(centerHum + deltaHum);
  uint16_t hLow = humidToRaw(centerHum - deltaHum);

  // Спираме измерването и маскираме ALERT, докато сменяме лимитите,
  // за да не се задейства междинен ALERT по време на настройката.
  // Stop measurement and mask ALERT while changing the limits,
  // so that no intermediate ALERT is triggered during setup.
  if (!writeReg16(CHT8310_REG_CFG, cfgStandby)) return false;
  if (!writeReg16(CHT8310_REG_TEMP_HIGH, tHigh)) return false;
  if (!writeReg16(CHT8310_REG_TEMP_LOW, tLow)) return false;
  if (!writeReg16(CHT8310_REG_HUM_HIGH, hHigh)) return false;
  if (!writeReg16(CHT8310_REG_HUM_LOW, hLow)) return false;
  if (!writeReg16(CHT8310_REG_CONV, convRate & 0x0700)) return false;

  // Изчистваме евентуален закъснял ALERT, преди да го отмаскираме.
  // Clear any pending ALERT before unmasking it.
  uint16_t status = 0;
  if (!readReg16(CHT8310_REG_STATUS, &status)) return false;

  // Continuous + ALERT по температура И влажност, interrupt режим.
  // Continuous + ALERT on temperature AND humidity, interrupt mode.
  if (!writeReg16(CHT8310_REG_CFG, cfgCont)) return false;

  // Изчистваме евентуален ALERT, задействан по време на превключването,
  // за да не се събудим веднага след заспиване. Следващото измерване
  // (според избрания интервал) пак ще вдигне ALERT, ако температурата или
  // влажността е извън прозореца.
  // Clear any ALERT triggered during the switch,
  // so we do not wake up immediately after sleeping. The next measurement
  // (according to the selected interval) will raise ALERT again if the temperature or
  // humidity is outside the window.
  readReg16(CHT8310_REG_STATUS, &status);
  return true;
}
