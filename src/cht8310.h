#pragma once

#include <Arduino.h>

// CHT8310 (Sensylink) - температура/влажност по I2C/SMBus.
// Сензорът работи във фонов режим (continuous) и вдига ALERT при излизане
// от зададен температурен или влажностен прозорец, за да събуди MCU от deep sleep.
// CHT8310 (Sensylink) - temperature/humidity over I2C/SMBus.
// The sensor runs in continuous mode and raises ALERT when leaving
// a configured temperature or humidity window to wake the MCU from deep sleep.

// Conversion rate (reg 0x04). CR[2:0] са в горния байт (битове 10..8):
//   000 = 1/120 Hz (120 s), 001 = 1/60 Hz (60 s), 010 = 1/10 Hz (10 s)
// Conversion rate (reg 0x04). CR[2:0] are in the high byte (bits 10..8):
#define CHT8310_CR_120S 0x0000
#define CHT8310_CR_60S 0x0100
#define CHT8310_CR_10S 0x0200

void cht8310Init(uint8_t sclPin, uint8_t sdaPin);
bool cht8310Read(float *temperature, float *humidity);

// Задава прозорци [centerTemp ± deltaTemp] и [centerHum ± deltaHum] и пуска
// continuous измерване с ALERT по температура И влажност (interrupt режим).
// Sets windows [centerTemp ± deltaTemp] and [centerHum ± deltaHum] and starts
// continuous measurement with ALERT on temperature AND humidity (interrupt mode).
bool cht8310Arm(float centerTemp, float deltaTemp, float centerHum, float deltaHum,
                uint16_t convRate, bool alertDebounce);
