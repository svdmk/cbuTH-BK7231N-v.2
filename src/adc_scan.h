#pragma once

#include <Arduino.h>

// BAT_ADC е P23 (ADC3 на BK7231N), BAT_Relay е P8.
// BAT_ADC is P23 (ADC3 on BK7231N), BAT_Relay is P8.
#define BAT_ADC_PIN 23
#define BAT_RELAY_PIN 8

// Два резистора по 10 kΩ -> делител 2.0 (Vadc = Vbat / 2).
// BAT_CAL компенсира реалната ADC грешка.
// При 3.3 V захранване и старо BAT_DIVIDER=2.29 оригиналът показа 3.5 V,
// което при делител 2.0 значи некалибрирани 3.056 V -> BAT_CAL = 3.3 / 3.056.
// BAT_CAL се коригира по мултицет: BAT_CAL = реално / измерено.
// Two 10 kΩ resistors -> divider 2.0 (Vadc = Vbat / 2).
// BAT_CAL compensates for the actual ADC error.
// At 3.3 V supply and old BAT_DIVIDER=2.29 the original showed 3.5 V,
// which with a 2.0 divider means uncalibrated 3.056 V -> BAT_CAL = 3.3 / 3.056.
// BAT_CAL is adjusted with a multimeter: BAT_CAL = actual / measured.
#define BAT_DIVIDER 2.0f
#define BAT_CAL (3.1f / 3.17f)

// Включва BAT_Relay, прави 8 ADC проби и изключва делителя.
// Turns on BAT_Relay, takes 8 ADC samples and turns off the divider.
float adcScanBatteryVoltage();
