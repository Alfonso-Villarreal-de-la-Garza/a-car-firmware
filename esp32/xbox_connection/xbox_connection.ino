#include <Arduino.h>
#include <Bluepad32.h>

#if !defined(CONFIG_IDF_TARGET_ESP32)
#error This sketch requires the classic ESP32 target.
#endif

#if defined(CONFIG_BLUEPAD32_USB_CONSOLE_ENABLE)
#error Disable the Bluepad32 USB console before using Arduino Serial.
#endif

constexpr uint8_t led2Pin = 27;
constexpr uint32_t inputReportPeriodMs = 100;
constexpr uint32_t inputFreshPeriodMs = 500;

ControllerPtr gamepad = nullptr;
ControllerPtr rejectedControllers[BP32_MAX_CONTROLLERS] = {};
bool haveInput = false;
uint32_t lastInputMs = 0;

void onConnectedController(ControllerPtr controller)
{
  if (!controller->isGamepad() ||
      controller->getModel() != Controller::CONTROLLER_TYPE_XBoxOneController ||
      (gamepad != nullptr && gamepad != controller))
  {
    Serial.printf("event=rejected index=%d reason=unsupported_or_busy\n", controller->index());
    const int index = controller->index();
    if (index >= 0 && index < BP32_MAX_CONTROLLERS)
    {
      rejectedControllers[index] = controller;
    }
    return;
  }

  gamepad = controller;
  haveInput = false;
  const ControllerProperties properties = controller->getProperties();
  Serial.printf("event=connected index=%d model=\"%s\" vid=0x%04x pid=0x%04x bt=%02X:%02X:%02X:%02X:%02X:%02X\n",
                controller->index(), controller->getModelName().c_str(),
                properties.vendor_id, properties.product_id,
                properties.btaddr[0], properties.btaddr[1], properties.btaddr[2],
                properties.btaddr[3], properties.btaddr[4], properties.btaddr[5]);
}

void onDisconnectedController(ControllerPtr controller)
{
  const int index = controller->index();
  if (index >= 0 && index < BP32_MAX_CONTROLLERS)
  {
    rejectedControllers[index] = nullptr;
  }
  if (controller != gamepad) { return; }
  gamepad = nullptr;
  haveInput = false;
  Serial.println("event=disconnected state=waiting");
}

void setup()
{
  pinMode(led2Pin, OUTPUT);
  digitalWrite(led2Pin, LOW);
  Serial.begin(115200);
  Serial.printf("identity profile=xbox-connection version=1 target=ESP32 bluepad32=%s led2_gpio=27\n",
                BP32.firmwareVersion());
  const uint8_t *address = BP32.localBdAddress();
  Serial.printf("bluetooth local=%02X:%02X:%02X:%02X:%02X:%02X\n",
                address[0], address[1], address[2], address[3], address[4], address[5]);
  BP32.setup(&onConnectedController, &onDisconnectedController);
  Serial.println("event=ready state=waiting");
}

void loop()
{
  const bool dataUpdated = BP32.update();
  // Bluepad32 4.1.0 processes one deferred command per update.
  for (ControllerPtr &rejected : rejectedControllers)
  {
    if (rejected == nullptr) { continue; }
    ControllerPtr controller = rejected;
    rejected = nullptr;
    controller->disconnect();
    break;
  }
  const uint32_t now = millis();
  const bool connected = gamepad != nullptr && gamepad->isConnected() && gamepad->isGamepad();

  if (connected && dataUpdated && gamepad->hasData())
  {
    lastInputMs = now;
    haveInput = true;
  }

  const bool ledOn = connected || ((now / 250U) & 1U) != 0U;
  digitalWrite(led2Pin, ledOn ? HIGH : LOW);

  static uint32_t lastInputReportMs;
  if (now - lastInputReportMs >= inputReportPeriodMs)
  {
    lastInputReportMs = now;
    const uint32_t age = haveInput ? now - lastInputMs : 0U;
    const bool fresh = connected && haveInput && age <= inputFreshPeriodMs;
    struct {
      long leftX, leftY, rightX, rightY, brake, throttle;
      unsigned buttons, dpad, misc;
    } inputs = {};
    if (fresh)
    {
      inputs.leftX = gamepad->axisX();
      inputs.leftY = gamepad->axisY();
      inputs.rightX = gamepad->axisRX();
      inputs.rightY = gamepad->axisRY();
      inputs.brake = gamepad->brake();
      inputs.throttle = gamepad->throttle();
      inputs.buttons = gamepad->buttons();
      inputs.dpad = gamepad->dpad();
      inputs.misc = gamepad->miscButtons();
    }
    Serial.printf("gamepad t=%lu index=%d connected=%u have_data=%u valid=%u fresh=%u age_ms=%lu lx=%ld ly=%ld rx=%ld ry=%ld brake=%ld throttle=%ld buttons=0x%04x dpad=0x%02x misc=0x%02x\n",
                  static_cast<unsigned long>(now), connected ? gamepad->index() : -1,
                  connected ? 1U : 0U,
                  haveInput ? 1U : 0U, fresh ? 1U : 0U, fresh ? 1U : 0U,
                  static_cast<unsigned long>(age), inputs.leftX, inputs.leftY,
                  inputs.rightX, inputs.rightY, inputs.brake, inputs.throttle,
                  inputs.buttons, inputs.dpad, inputs.misc);
  }

  static uint32_t lastIdentityMs;
  if (now - lastIdentityMs >= 1000U)
  {
    lastIdentityMs = now;
    Serial.printf("identity profile=xbox-connection version=1 t=%lu connected=%u led2=%s\n",
                  static_cast<unsigned long>(now), connected ? 1U : 0U,
                  connected ? "ON" : "BLINK_2HZ");
  }
  delay(1);
}
