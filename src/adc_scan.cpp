#include <Arduino.h>
#include "adc_scan.h"

// На BK7231N analogReadVoltage() връща mV на ADC пина (Vref 1.2 V, 0..2.4 V).
// Делителят е включен само по време на измерването чрез MOSFET на P8 (active HIGH),
// за да не хаби батерията постоянно.
// On BK7231N analogReadVoltage() returns mV at the ADC pin (Vref 1.2 V, 0..2.4 V).
// The divider is enabled only during measurement via the MOSFET on P8 (active HIGH),
// so it does not drain the battery continuously.
float adcScanBatteryVoltage() {
  digitalWrite(BAT_RELAY_PIN, HIGH);
  delay(10);  // изчакваме делителя/MOSFET да се установи / wait for the divider/MOSFET to settle

  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) {
    sum += analogReadVoltage(BAT_ADC_PIN);
    delayMicroseconds(500);
  }

  digitalWrite(BAT_RELAY_PIN, LOW);

  float mv = (float)sum / 8.0f;
  return mv * BAT_DIVIDER / 1000.0f * BAT_CAL;
}
