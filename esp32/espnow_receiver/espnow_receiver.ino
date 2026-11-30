#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <esp_idf_version.h>
#if ESP_IDF_VERSION_MAJOR >= 5
#include <esp_mac.h>
#endif
#include <AcEspNowProtocol.h>
#include <AcControlProtocol.h>

// USB accepts only CRC-valid bounded C1 intents, sent to one known car.
// Motor authorization remains on the car and STM32, never on this bridge.
constexpr uint8_t radioChannel = 6;
constexpr uint32_t serialBaud = 230400;
constexpr uint8_t carAddress[6] = {0x8c, 0x8c, 0x29, 0xb2, 0xa0, 0xe8};
constexpr size_t queueDepth = 32;
struct RadioPacket {
  uint32_t received_ms;
  uint16_t length;
  uint8_t data[AcEspNow::kMaxPacketBytes];
};
QueueHandle_t radioQueue;
AcEspNow::Assembler assembler;
uint32_t receiverSession;
uint32_t packetsReceived, wrongSender, queueDrops, rejectedPackets;
uint32_t snapshots, usbDrops, queuedExpired;
char usbLine[4352];
size_t usbLength, usbOffset;
uint32_t usbStarted;
bool ready;
char commandLine[AC_CONTROL_FRAME_BYTES];
size_t commandLength = 0;
bool commandOverflow = false;
uint32_t commandLastByteMs = 0, commandsSent = 0, commandsRejected = 0;
uint32_t commandTxBusy = 0, commandTxFailed = 0;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
static void CommandSent(const esp_now_send_info_t *, esp_now_send_status_t status) {
#else
static void CommandSent(const uint8_t *, esp_now_send_status_t status) {
#endif
  if (status != ESP_NOW_SEND_SUCCESS) __atomic_add_fetch(&commandTxFailed, 1U, __ATOMIC_RELAXED);
  __atomic_store_n(&commandTxBusy, 0U, __ATOMIC_RELEASE);
}

static void ReadCommands(uint32_t now) {
  if ((commandLength || commandOverflow) && now - commandLastByteMs >= 100U) {
    commandLength = 0; commandOverflow = false; ++commandsRejected;
  }
  for (unsigned budget = 0; budget < 256U && Serial.available(); ++budget) {
    int byte = Serial.read();
    if (byte < 0) break;
    commandLastByteMs = now;
    if (byte == '\n') {
      AcControlCommand command;
      if (commandOverflow || !ready || !AcControl_ParseCommand(commandLine, commandLength, &command) ||
          __atomic_load_n(&commandTxBusy, __ATOMIC_ACQUIRE) != 0U) ++commandsRejected;
      else {
        char wire[AC_CONTROL_FRAME_BYTES];
        size_t length = AcControl_FormatCommand(wire, sizeof(wire), &command);
        __atomic_store_n(&commandTxBusy, 1U, __ATOMIC_RELEASE);
        if (!length || esp_now_send(carAddress, (const uint8_t *)wire, length) != ESP_OK) {
          __atomic_store_n(&commandTxBusy, 0U, __ATOMIC_RELEASE); ++commandsRejected;
        } else ++commandsSent;
      }
      commandLength = 0; commandOverflow = false;
    } else if (!commandOverflow) {
      if (commandLength < sizeof(commandLine) - 1U) commandLine[commandLength++] = (char)byte;
      else commandOverflow = true;
    }
  }
}

static void Count(uint32_t &value) { __atomic_add_fetch(&value, 1U, __ATOMIC_RELAXED); }
static void ReceivePacket(const uint8_t *source, const uint8_t *data, int length) {
  if (!source || memcmp(source, carAddress, sizeof(carAddress)) != 0) { Count(wrongSender); return; }
  if (!data || length < 28 || length > (int)AcEspNow::kMaxPacketBytes || !radioQueue) return;
  RadioPacket packet;
  packet.received_ms = millis();
  packet.length = (uint16_t)length;
  memcpy(packet.data, data, (size_t)length);
  Count(packetsReceived);
  // Wi-Fi callback never prints, waits, allocates, or parses JSON.
  if (xQueueSend(radioQueue, &packet, 0) != pdTRUE) Count(queueDrops);
}
#if ESP_IDF_VERSION_MAJOR >= 5
static void Receive(const esp_now_recv_info_t *info, const uint8_t *data, int length) {
  ReceivePacket(info ? info->src_addr : nullptr, data, length);
}
#else
static void Receive(const uint8_t *source, const uint8_t *data, int length) {
  ReceivePacket(source, data, length);
}
#endif

static void PrepareUsb(uint32_t now) {
  if (usbLength != 0U) { ++usbDrops; return; }
  const size_t length = assembler.Size();
  if (length == 0U || assembler.Age(now) >= 150U) { ++usbDrops; return; }
  // Explicit conservative allowance plus observed assembly residence and
  // nominal UART serialization; this is not absolute clock synchronization.
  const uint32_t serialization = (uint32_t)(((length + 180U) * 10000U + serialBaud - 1U) / serialBaud);
  const uint32_t transportAge = 150U + assembler.Age(now) + serialization + 20U;
  int prefix = snprintf(usbLine, sizeof(usbLine),
      "{\"bridge\":\"espnow\",\"receiver_session\":%lu,\"publication_sequence\":%lu,\"transport_age_ms\":%lu,\"snapshot\":",
      (unsigned long)receiverSession, (unsigned long)assembler.Sequence(), (unsigned long)transportAge);
  if (prefix <= 0 || (size_t)prefix + length + 3U > sizeof(usbLine)) { ++usbDrops; return; }
  memcpy(usbLine + prefix, assembler.Data(), length);
  usbLine[prefix + length] = '}';
  usbLine[prefix + length + 1U] = '\n';
  usbLength = (size_t)prefix + length + 2U;
  usbOffset = 0;
  usbStarted = now;
  ++snapshots;
}

static void PumpUsb(uint32_t now) {
  if (!usbLength) return;
  // UART output is incremental. Never block the Wi-Fi callback or accumulate
  // a historical payload queue when the USB consumer is slow.
  if (now - usbStarted >= 250U) {
    if (Serial.availableForWrite() > 0) Serial.write('\n');
    usbLength = usbOffset = 0;
    ++usbDrops;
    return;
  }
  int space = Serial.availableForWrite();
  if (space <= 0) return;
  size_t remaining = usbLength - usbOffset;
  size_t count = remaining < (size_t)space ? remaining : (size_t)space;
  usbOffset += Serial.write((const uint8_t *)usbLine + usbOffset, count);
  if (usbOffset == usbLength) usbLength = usbOffset = 0;
}

void setup() {
  // Use the APB divider explicitly: the installed core otherwise selects the
  // low-frequency REF_TICK clock for rates up to 250 kbaud on classic ESP32.
  const bool uartClockSelected = Serial.setClockSource(UART_CLK_SRC_APB);
  Serial.setTxBufferSize(512);
  Serial.begin(serialBaud);
  receiverSession = esp_random();
  if (!receiverSession) receiverSession = 1;
  radioQueue = xQueueCreate(queueDepth, sizeof(RadioPacket));
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
  bool started = radioQueue && WiFi.mode(WIFI_STA);
  if (started) started = esp_wifi_set_channel(radioChannel, WIFI_SECOND_CHAN_NONE) == ESP_OK;
  if (started) started = esp_wifi_set_ps(WIFI_PS_NONE) == ESP_OK;
  if (started) started = esp_now_init() == ESP_OK;
  if (started) started = esp_now_register_recv_cb(Receive) == ESP_OK;
  if (started) started = esp_now_register_send_cb(CommandSent) == ESP_OK;
  if (started) {
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, carAddress, sizeof(carAddress));
    peer.channel = radioChannel; peer.ifidx = WIFI_IF_STA; peer.encrypt = false;
    started = esp_now_add_peer(&peer) == ESP_OK;
  }
  ready = started;
  uint8_t receiverMac[6] = {};
  const esp_err_t macError = esp_read_mac(receiverMac, ESP_MAC_WIFI_STA);
  char macText[18];
  snprintf(macText, sizeof(macText), "%02X:%02X:%02X:%02X:%02X:%02X", receiverMac[0],
      receiverMac[1], receiverMac[2], receiverMac[3], receiverMac[4], receiverMac[5]);
  Serial.printf("gateway profile=espnow-usb version=5 ready=%u channel=%u baud=%lu session=%lu expected_car=8C:8C:29:B2:A0:E8 mac=%s mac_read_error=%d uart_clock_apb=%u actual_baud=%lu control=C1\n",
      (unsigned)ready, radioChannel, (unsigned long)serialBaud,
      (unsigned long)receiverSession, macText, (int)macError,
      (unsigned)uartClockSelected, (unsigned long)Serial.baudRate());
}

void loop() {
  const uint32_t now = millis();
  ReadCommands(now);
  PumpUsb(now);
  assembler.Expire(now);
  RadioPacket packet;
  for (unsigned drained = 0; ready && drained < queueDepth && xQueueReceive(radioQueue, &packet, 0) == pdTRUE; ++drained) {
    if (millis() - packet.received_ms >= 150U) { ++queuedExpired; ++rejectedPackets; continue; }
    AcEspNow::Result result = assembler.Accept(packet.data, packet.length, packet.received_ms);
    if (result == AcEspNow::Result::Complete) PrepareUsb(millis());
    else if (result == AcEspNow::Result::Rejected) ++rejectedPackets;
  }
  PumpUsb(millis());
  static uint32_t lastStats;
  if (now - lastStats >= 2000U && usbLength == 0U && Serial.availableForWrite() >= 180) {
    lastStats = now;
    Serial.printf("gateway_stats t=%lu ready=%u packets=%lu wrong_sender=%lu queue_drops=%lu rejected=%lu snapshots=%lu usb_drops=%lu commands_sent=%lu commands_rejected=%lu command_tx_failed=%lu partial_superseded=%lu assembly_expired=%lu queue_expired=%lu packet_span_last_ms=%lu packet_span_max_ms=%lu\n",
        (unsigned long)now, (unsigned)ready,
        (unsigned long)__atomic_load_n(&packetsReceived, __ATOMIC_RELAXED),
        (unsigned long)__atomic_load_n(&wrongSender, __ATOMIC_RELAXED),
        (unsigned long)__atomic_load_n(&queueDrops, __ATOMIC_RELAXED),
        (unsigned long)rejectedPackets, (unsigned long)snapshots, (unsigned long)usbDrops,
        (unsigned long)commandsSent, (unsigned long)commandsRejected,
        (unsigned long)__atomic_load_n(&commandTxFailed, __ATOMIC_RELAXED),
        (unsigned long)assembler.Superseded(), (unsigned long)assembler.Expired(),
        (unsigned long)queuedExpired, (unsigned long)assembler.LastPacketSpanMs(),
        (unsigned long)assembler.MaxPacketSpanMs());
  }
  delay(1);
}
