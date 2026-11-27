#pragma once

#include <stdint.h>

// Deep sleep с RTC timer и GPIO wake.
// wakeMask: битова маска на GPIO-тата, които да събуждат (напр. (1<<7)|(1<<14)).
// wakeHigh=false -> всички пинове в маската се дърпат нагоре и събуждат при LOW.
// keepLowMask: GPIO-та, които да останат в текущото си (ниско) състояние по време
// на съня, вместо да бъдат превключени във високоомно (напр. BAT_Relay).
// Deep sleep with RTC timer and GPIO wake.
// wakeMask: bit mask of GPIOs that can wake the device (e.g. (1<<7)|(1<<14)).
// wakeHigh=false -> all pins in the mask are pulled up and wake on LOW.
// keepLowMask: GPIOs that should stay in their current (low) state during
// sleep instead of being switched to high-impedance (e.g. BAT_Relay).
void deepSleepWake(uint32_t sleepMs, uint32_t wakeMask, bool wakeHigh,
                   uint32_t keepLowMask);
