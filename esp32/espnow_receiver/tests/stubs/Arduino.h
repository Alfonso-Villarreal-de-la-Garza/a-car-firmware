#pragma once
#include <algorithm>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

inline uint32_t fakeNow;
inline uint32_t millis() { return fakeNow; }
inline void delay(uint32_t elapsed) { fakeNow += elapsed; }
constexpr int UART_CLK_SRC_APB = 1;
constexpr int WIFI_STA = 1;
constexpr int WIFI_IF_STA = 1;
constexpr int WIFI_SECOND_CHAN_NONE = 0;
constexpr int WIFI_PS_NONE = 0;
constexpr int ESP_MAC_WIFI_STA = 0;
using esp_err_t = int;
constexpr int ESP_OK = 0;
struct FakeSerial {
  int capacity = 0;
  std::string output;
  bool setClockSource(int) { return true; }
  void setTxBufferSize(size_t) {}
  void begin(uint32_t) {}
  uint32_t baudRate() const { return 230400U; }
  int available() const { return 0; }
  int read() { return -1; }
  int availableForWrite() const { return capacity; }
  size_t write(const uint8_t *data, size_t count) {
    size_t accepted = std::min(count, static_cast<size_t>(std::max(0, capacity)));
    output.append(reinterpret_cast<const char *>(data), accepted);
    return accepted;
  }
  size_t write(char byte) { return write(reinterpret_cast<const uint8_t *>(&byte), 1U); }
  void printf(const char *format, ...) {
    char buffer[2048]; va_list args; va_start(args, format);
    int count = vsnprintf(buffer, sizeof(buffer), format, args); va_end(args);
    if (count > 0) output.append(buffer, static_cast<size_t>(count));
  }
};
inline FakeSerial Serial;
struct FakeQueue {
  size_t depth, itemSize;
  std::deque<std::vector<uint8_t>> items;
};
using QueueHandle_t = FakeQueue *;
constexpr int pdTRUE = 1;
inline QueueHandle_t xQueueCreate(size_t depth, size_t itemSize) { return new FakeQueue{depth,itemSize,{}}; }
inline int xQueueSend(QueueHandle_t queue, const void *item, int) {
  if (!queue || queue->items.size() >= queue->depth) return 0;
  const auto *bytes = static_cast<const uint8_t *>(item);
  queue->items.emplace_back(bytes, bytes + queue->itemSize); return pdTRUE;
}
inline int xQueueReceive(QueueHandle_t queue, void *out, int) {
  if (!queue || queue->items.empty()) return 0;
  memcpy(out, queue->items.front().data(), queue->itemSize); queue->items.pop_front(); return pdTRUE;
}
struct FakeWiFi {
  void persistent(bool) {}
  void setAutoReconnect(bool) {}
  bool mode(int) { return true; }
};
inline FakeWiFi WiFi;
struct esp_now_send_info_t {};
struct esp_now_recv_info_t { const uint8_t *src_addr; };
using esp_now_send_status_t = int;
constexpr int ESP_NOW_SEND_SUCCESS = 0;
struct esp_now_peer_info_t { uint8_t peer_addr[6]; int channel,ifidx; bool encrypt; };
inline int esp_wifi_set_channel(int,int) { return ESP_OK; }
inline int esp_wifi_set_ps(int) { return ESP_OK; }
inline int esp_now_init() { return ESP_OK; }
template <typename T> inline int esp_now_register_recv_cb(T) { return ESP_OK; }
template <typename T> inline int esp_now_register_send_cb(T) { return ESP_OK; }
inline int esp_now_add_peer(esp_now_peer_info_t *) { return ESP_OK; }
inline int esp_now_send(const uint8_t *, const uint8_t *, size_t) { return ESP_OK; }
inline int esp_read_mac(uint8_t *out, int) { memset(out,0,6); return ESP_OK; }
inline uint32_t esp_random() { return 123U; }
