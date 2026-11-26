#include <Arduino.h>
#include <esp_rom_sys.h>
#include "WifiTelemetry.h"

extern "C" void __real_initArduino(void);
extern "C" void __real_app_main(void);

// initArduino runs before Bluepad32 in this profile. Without this strong
// definition the core's weak false hook releases BTDM memory permanently.
extern "C" bool btInUse(void) {
  return true;
}

// Bluepad32's bootstrap normally initializes Arduino after Bluetooth. The
// linker wrappers preserve that bootstrap while moving Arduino/Wi-Fi startup
// ahead of the Bluetooth controller. The later Arduino call is a no-op.
extern "C" void __wrap_initArduino(void) {
  static uint32_t initialization_state = 0;
  uint32_t expected = 0;
  if (__atomic_compare_exchange_n(&initialization_state, &expected, 1, false,
                                  __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
    __real_initArduino();
    __atomic_store_n(&initialization_state, 2, __ATOMIC_RELEASE);
    return;
  }
  while (__atomic_load_n(&initialization_state, __ATOMIC_ACQUIRE) != 2) {
    vTaskDelay(1);
  }
}

extern "C" void __wrap_app_main(void) {
  initArduino();
  bool ready = WifiTelemetry::EarlyInitialize();
#if ACAR_ESPNOW_TELEMETRY
  esp_rom_printf("event=espnow_early_init transport=espnow ready=%u\n", (unsigned)ready);
#else
  esp_rom_printf("event=wifi_early_init ready=%u\n", (unsigned)ready);
#endif
  __real_app_main();
}
