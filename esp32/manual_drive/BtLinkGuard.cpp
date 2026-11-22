#include "BtLinkGuard.h"

#include <Arduino.h>
#include <string.h>
extern "C" {
#include <btstack.h>
#include <bt/uni_bt.h>
#include <bt/uni_bt_bredr.h>
#include <bt/uni_bt_le.h>
#include <bt/uni_bt_setup.h>
#include <uni_hid_device.h>
}

namespace BtLinkGuard {
namespace {
constexpr uint16_t kInvalidHandle = 0xffff;
constexpr uint16_t kRequestedTimeoutUnits = 50;  // BLE supervision: 10 ms per unit.
constexpr uint16_t kMinIntervalUnits = 12;      // Connection interval: 1.25 ms per unit.
constexpr uint16_t kMaxIntervalUnits = 24;
constexpr uint16_t kDiscoveryIntervalUnits = 160;  // BLE scan: 0.625 ms per unit.
constexpr uint16_t kDiscoveryWindowUnits = 16;
portMUX_TYPE mutex = portMUX_INITIALIZER_UNLOCKED;
bool desired_attached = false;
uint8_t desired_address[6] = {};
uint32_t desired_generation = 0;
State shared_state = {};
bool started = false;

// The following state is touched exclusively by the BTstack task.
uint32_t active_generation = 0;
uint8_t active_address[6] = {};
bool active_attached = false;
State bt_state = {};
uint32_t last_request_ms = 0;
btstack_packet_callback_registration_t event_registration = {};
btstack_context_callback_registration_t init_registration = {};
btstack_timer_source_t timer = {};
bool discovery_configured = false;
bool discovery_scanning = false;

void UpdateDiscovery(bool attached) {
  if (!uni_bt_setup_is_ready() || hci_get_state() != HCI_STATE_WORKING) { return; }
  if (!discovery_configured || uni_bt_enable_new_connections_is_enabled()) {
    // Bluepad32 4.1.0's general discovery starts both Classic inquiry and
    // continuous BLE scanning. This vehicle accepts one BLE Xbox controller.
    // Use only the BLE scanner and leave time for the Wi-Fi access point.
    uni_bt_enable_new_connections_unsafe(false);
    uni_bt_bredr_scan_stop();
    gap_connectable_control(0);
    gap_discoverable_control(0);
    uni_bt_le_scan_stop();
    gap_set_scan_parameters(0, kDiscoveryIntervalUnits, kDiscoveryWindowUnits);
    discovery_configured = true;
    discovery_scanning = false;
    ++bt_state.event_counter;
  }
  bool should_scan = !attached;
  if (should_scan == discovery_scanning) { return; }
  // These calls also maintain Bluepad32's resume-scanning hint. Disabling
  // discovery leaves the established controller link and bonding keys intact.
  if (should_scan) { uni_bt_le_scan_start(); }
  else { uni_bt_le_scan_stop(); }
  discovery_scanning = should_scan;
  ++bt_state.event_counter;
}

void Publish() {
  bt_state.generation = active_generation;
  portENTER_CRITICAL(&mutex);
  shared_state = bt_state;
  portEXIT_CRITICAL(&mutex);
}

void InvalidateHandle() {
  if (bt_state.parameters_verified) { ++bt_state.invalidation_counter; }
  bt_state.safe = false;
  bt_state.parameters_verified = false;
  bt_state.ble_connected = false;
  bt_state.handle = kInvalidHandle;
  bt_state.interval_units = 0;
  bt_state.latency = 0;
  bt_state.timeout_units = 0;
}

void HciEvent(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size) {
  (void)channel;
  if (packet_type != HCI_EVENT_PACKET || size < 2) { return; }
  uint8_t type = hci_event_packet_get_type(packet);
  if (type == HCI_EVENT_DISCONNECTION_COMPLETE && size >= 6 &&
      hci_event_disconnection_complete_get_connection_handle(packet) == bt_state.handle) {
    InvalidateHandle();
    ++bt_state.event_counter;
    Publish();
    return;
  }
  if (type != HCI_EVENT_LE_META || size < 12 ||
      hci_event_le_meta_get_subevent_code(packet) != HCI_SUBEVENT_LE_CONNECTION_UPDATE_COMPLETE ||
      hci_subevent_le_connection_update_complete_get_connection_handle(packet) != bt_state.handle) {
    return;
  }
  bt_state.update_status = hci_subevent_le_connection_update_complete_get_status(packet);
  bt_state.interval_units = hci_subevent_le_connection_update_complete_get_conn_interval(packet);
  bt_state.latency = hci_subevent_le_connection_update_complete_get_conn_latency(packet);
  bt_state.timeout_units = hci_subevent_le_connection_update_complete_get_supervision_timeout(packet);
  bool previously_verified = bt_state.parameters_verified;
  bt_state.parameters_verified = ParametersAcceptable(
      bt_state.update_status, bt_state.interval_units, bt_state.latency, bt_state.timeout_units);
  if (previously_verified && !bt_state.parameters_verified) {
    ++bt_state.invalidation_counter;
  }
  bt_state.safe = bt_state.ble_connected && bt_state.parameters_verified;
  ++bt_state.event_counter;
  Publish();
}

void Poll() {
  uint32_t now = millis();
  bool attached;
  uint8_t address[6];
  uint32_t generation;
  portENTER_CRITICAL(&mutex);
  attached = desired_attached;
  memcpy(address, desired_address, sizeof(address));
  generation = desired_generation;
  portEXIT_CRITICAL(&mutex);
  UpdateDiscovery(attached);
  if (bt_state.bt_loop_ms != 0 && !LoopFresh(now, bt_state.bt_loop_ms) &&
      bt_state.parameters_verified) {
    ++bt_state.invalidation_counter;
  }
  bt_state.bt_loop_ms = now;
  if (generation != active_generation || attached != active_attached) {
    active_generation = generation;
    active_attached = attached;
    memcpy(active_address, address, sizeof(active_address));
    InvalidateHandle();
    bt_state.attempts = 0;
    bt_state.request_result = 0;
    bt_state.update_status = 0xff;
    ++bt_state.event_counter;
  }
  if (!active_attached) {
    InvalidateHandle();
    Publish();
    return;
  }
  uni_hid_device_t *device = uni_hid_device_get_instance_for_address(active_address);
  if (device == nullptr || !device->conn.connected ||
      device->conn.protocol != UNI_BT_CONN_PROTOCOL_BLE ||
      device->conn.state != UNI_BT_CONN_STATE_DEVICE_READY ||
      device->conn.handle == kInvalidHandle ||
      gap_get_connection_type(device->conn.handle) != GAP_CONNECTION_LE ||
      gap_get_role(device->conn.handle) != HCI_ROLE_MASTER) {
    InvalidateHandle();
    Publish();
    return;
  }
  if (bt_state.handle != device->conn.handle) {
    InvalidateHandle();
    bt_state.handle = device->conn.handle;
    bt_state.attempts = 0;
    bt_state.update_status = 0xff;
    ++bt_state.event_counter;
  }
  bt_state.ble_connected = true;
  if (!bt_state.parameters_verified && bt_state.attempts < 3 &&
      (bt_state.attempts == 0 || now - last_request_ms >= 1000)) {
    // A successful return only means queued. HciEvent must confirm the actual values.
    last_request_ms = now;
    ++bt_state.attempts;
    bt_state.request_result = gap_update_connection_parameters(
        bt_state.handle, kMinIntervalUnits, kMaxIntervalUnits, 0, kRequestedTimeoutUnits);
    ++bt_state.event_counter;
  }
  bt_state.safe = bt_state.ble_connected && bt_state.parameters_verified;
  Publish();
}

void Timer(btstack_timer_source_t *source) {
  Poll();
  btstack_run_loop_set_timer(source, 50);
  btstack_run_loop_add_timer(source);
}

void InitOnBtThread(void *context) {
  (void)context;
  event_registration.callback = HciEvent;
  hci_add_event_handler(&event_registration);
  bt_state.handle = kInvalidHandle;
  bt_state.update_status = 0xff;
  btstack_run_loop_set_timer_handler(&timer, Timer);
  Poll();
  btstack_run_loop_set_timer(&timer, 50);
  btstack_run_loop_add_timer(&timer);
}
}

void Begin() {
  if (started) { return; }
  started = true;
  init_registration.callback = InitOnBtThread;
  init_registration.context = nullptr;
  btstack_run_loop_execute_on_main_thread(&init_registration);
}

void SetOwner(const uint8_t address[6]) {
  portENTER_CRITICAL(&mutex);
  memcpy(desired_address, address, sizeof(desired_address));
  desired_attached = true;
  ++desired_generation;
  shared_state.safe = false;
  portEXIT_CRITICAL(&mutex);
}

void ClearOwner() {
  portENTER_CRITICAL(&mutex);
  desired_attached = false;
  ++desired_generation;
  shared_state.safe = false;
  portEXIT_CRITICAL(&mutex);
}

State Read(uint32_t now) {
  State result;
  uint32_t generation;
  bool attached;
  portENTER_CRITICAL(&mutex);
  result = shared_state;
  generation = desired_generation;
  attached = desired_attached;
  portEXIT_CRITICAL(&mutex);
  result.safe = result.safe && attached && result.generation == generation &&
                LoopFresh(now, result.bt_loop_ms);
  return result;
}
}
