#include <Arduino.h>
#include <string.h>
#include "deep_sleep.h"

extern "C" {
#include <sdk_private.h>
}

void deepSleepWake(uint32_t sleepMs, uint32_t wakeMask, bool wakeHigh,
                   uint32_t keepLowMask) {
  PS_DEEP_CTRL_PARAM param;
  memset(&param, 0, sizeof(param));

  param.wake_up_way =
      (PS_DEEP_WAKEUP_WAY)(PS_DEEP_WAKEUP_RTC | PS_DEEP_WAKEUP_GPIO);

  uint64_t ticks = (uint64_t)32768 * sleepMs / 1000;
  param.sleep_time = (ticks >= 0xFFFFFFFEULL) ? 0xFFFFFFFEUL : (uint32_t)ticks;
  param.lpo_32k_src = LPO_SRC_ROSC;

  // Само пиновете от wakeMask се конфигурират като wake source; останалите
  // GPIO се правят високоомни от fixup-а (с изключение на keepLowMask).
  // Only the pins in wakeMask are configured as wake sources; the others
  // GPIOs are made high-impedance by the fixup (except keepLowMask).
  param.gpio_index_map = wakeMask;
  // wakeHigh=false -> INPUT_PULLUP + събуждане при LOW (ALERT/бутон са active low).
  // wakeHigh=false -> INPUT_PULLUP + wake on LOW (ALERT/button are active low).
  param.gpio_edge_map = wakeHigh ? wakeMask : 0;

  // P8 (BAT_Relay) трябва да остане LOW, иначе MOSFET-ът на делителя може
  // да се отвори и да хаби батерия по време на deep sleep.
  // P8 (BAT_Relay) must stay LOW, otherwise the divider MOSFET may
  // turn on and drain the battery during deep sleep.
  param.gpio_stay_lo_map = keepLowMask;

  GLOBAL_INT_DECLARATION();
  GLOBAL_INT_DISABLE();
  sctrl_enter_rtos_deep_sleep_fix(&param);
  ps_delay(500);
  GLOBAL_INT_RESTORE();
}
