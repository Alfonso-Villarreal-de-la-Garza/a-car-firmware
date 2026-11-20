#include <Arduino.h>

#if !defined(CONFIG_IDF_TARGET_ESP32)
#error This sketch requires the classic ESP32 target.
#endif

constexpr uint8_t led2Pin = 27;

void setup()
{
  pinMode(led2Pin, OUTPUT);
  digitalWrite(led2Pin, HIGH);
  Serial.begin(115200);
  Serial.println("identity profile=pcb-led-bringup target=ESP32 led2_gpio=27 led2=ON");
}

void loop()
{
  static uint32_t lastReport;
  const uint32_t now = millis();
  if (now - lastReport >= 1000U)
  {
    lastReport = now;
    Serial.println("identity profile=pcb-led-bringup target=ESP32 led2_gpio=27 led2=ON");
  }
  delay(1);
}
