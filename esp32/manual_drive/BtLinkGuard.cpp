#include "BtLinkGuard.h"
#include "BtAllocationRecovery.h"

#include <Arduino.h>
#include <esp_heap_caps.h>
#include <string.h>
extern "C" {
#include <btstack.h>
#include <ble/le_device_db.h>
#include <bt/uni_bt.h>
#include <bt/uni_bt_allowlist.h>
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
AcarBluetooth::AllocationRecovery allocation_recovery;
#if ACAR_ESPNOW_TELEMETRY
ClassicInquiryStopRetry classic_stop_retry;

void PollClassicInquiryStop(uint32_t now) {
  DiscoveryDiagnostics &diagnostic = bt_state.discovery;
  if (classic_stop_retry.Expire(now)) { ++diagnostic.classic_stop_timeouts; }
  if (classic_stop_retry.Due(now)) {
    // All commands stay on the existing BTstack timer. Record the attempt
    // first: the pending-start path can synchronously emit GAP completion.
    classic_stop_retry.Attempted(now);
    ++diagnostic.classic_stop_calls;
    diagnostic.classic_stop_result = gap_inquiry_stop();
  }
  diagnostic.classic_stop_pending = classic_stop_retry.Pending();
  diagnostic.classic_exit_confirmed = classic_stop_retry.Confirmed();
}
#endif

void UpdateDiscovery(bool attached) {
  if (!uni_bt_setup_is_ready() || hci_get_state() != HCI_STATE_WORKING) { return; }
  if (!discovery_configured || uni_bt_enable_new_connections_is_enabled()) {
    // Bluepad32 4.1.0's general discovery starts both Classic inquiry and
    // continuous BLE scanning. This vehicle accepts one BLE Xbox controller.
    // Use only the BLE scanner and leave time for Wi-Fi telemetry.
#if ACAR_ESPNOW_TELEMETRY
    classic_stop_retry.Arm(millis());
#endif
    uni_bt_enable_new_connections_unsafe(false);
#if !ACAR_ESPNOW_TELEMETRY
    uni_bt_bredr_scan_stop();
#endif
    gap_connectable_control(0);
    gap_discoverable_control(0);
    uni_bt_le_scan_stop();
    gap_set_scan_parameters(0, kDiscoveryIntervalUnits, kDiscoveryWindowUnits);
    discovery_configured = true;
    discovery_scanning = false;
    ++bt_state.event_counter;
  }
#if ACAR_ESPNOW_TELEMETRY
  // Bluepad's one-shot stop can race an asynchronous periodic inquiry start.
  // Retry only Classic inquiry; never restart or stop the BLE scanner here.
  PollClassicInquiryStop(millis());
#endif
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

void ObserveDiscoveryEvent(uint8_t type, const uint8_t *packet, uint16_t size) {
  // Classic events only update retry state; commands run on the BT timer.
  // Observation never grants guard permission or changes bonding keys.
  // The BT timer publishes this data; only the main task prints it at 0.5 Hz.
  if (size < 2 || (uint16_t)packet[1] + 2U > size) { return; }
  DiscoveryDiagnostics &diagnostic = bt_state.discovery;
  if (type == GAP_EVENT_ADVERTISING_REPORT && size >= 12) {
    ++diagnostic.advertisements;
    diagnostic.last_advertisement_ms = millis();
  } else if (type == HCI_EVENT_COMMAND_COMPLETE && size >= 6) {
    uint16_t opcode = hci_event_command_complete_get_command_opcode(packet);
    uint8_t status = hci_event_command_complete_get_return_parameters(packet)[0];
    if (opcode == HCI_OPCODE_HCI_LE_SET_SCAN_PARAMETERS) {
      ++diagnostic.scan_parameter_completions;
      diagnostic.scan_parameter_status = status;
    } else if (opcode == HCI_OPCODE_HCI_LE_SET_SCAN_ENABLE) {
      ++diagnostic.scan_enable_completions;
      diagnostic.scan_enable_status = status;
    } else if (opcode == HCI_OPCODE_HCI_PERIODIC_INQUIRY_MODE) {
      ++diagnostic.classic_periodic_completions;
      diagnostic.classic_periodic_status = status;
#if ACAR_ESPNOW_TELEMETRY
      if (status == 0 && !uni_bt_enable_new_connections_is_enabled()) {
        classic_stop_retry.Arm(millis());
      }
#endif
    } else if (opcode == HCI_OPCODE_HCI_EXIT_PERIODIC_INQUIRY_MODE) {
      ++diagnostic.classic_exit_completions;
      diagnostic.classic_exit_status = status;
#if ACAR_ESPNOW_TELEMETRY
      classic_stop_retry.ExitComplete(status);
#endif
    }
  } else if (type == HCI_EVENT_COMMAND_STATUS && size >= 6 &&
             hci_event_command_status_get_command_opcode(packet) == HCI_OPCODE_HCI_LE_CREATE_CONNECTION) {
    ++diagnostic.create_command_statuses;
    diagnostic.create_command_status = hci_event_command_status_get_status(packet);
  } else if (type == HCI_EVENT_LE_META && size >= 21 &&
             hci_event_le_meta_get_subevent_code(packet) == HCI_SUBEVENT_LE_CONNECTION_COMPLETE) {
    ++diagnostic.connection_completions;
    diagnostic.connection_status = hci_subevent_le_connection_complete_get_status(packet);
    if (diagnostic.connection_status != 0) { ++diagnostic.connection_failures; }
  } else if (type == HCI_EVENT_DISCONNECTION_COMPLETE && size >= 6) {
    ++diagnostic.disconnections;
    diagnostic.disconnect_reason = hci_event_disconnection_complete_get_reason(packet);
  }
}

void HciEvent(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size) {
  (void)channel;
  if (packet_type != HCI_EVENT_PACKET || size < 2) { return; }
  uint8_t type = hci_event_packet_get_type(packet);
  ObserveDiscoveryEvent(type, packet, size);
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
  bt_state.discovery.setup_ready = uni_bt_setup_is_ready();
  bt_state.discovery.hci_state = (uint8_t)hci_get_state();
  bt_state.discovery.configured = discovery_configured;
  bt_state.discovery.scan_requested = discovery_scanning;
  bt_state.discovery.general_discovery = uni_bt_enable_new_connections_is_enabled();
  bt_state.discovery.hid_pending = 0;
  bt_state.discovery.hid_ready = 0;
  bt_state.discovery.pending_state_mask = 0;
  bt_state.discovery.pending_protocol_mask = 0;
  for (int index = 0; index < CONFIG_BLUEPAD32_MAX_DEVICES; ++index) {
    const uni_hid_device_t *device = uni_hid_device_get_instance_for_idx(index);
    if (device == nullptr || device->conn.state == UNI_BT_CONN_STATE_DEVICE_NONE) { continue; }
    if (device->conn.state == UNI_BT_CONN_STATE_DEVICE_READY) {
      ++bt_state.discovery.hid_ready;
      continue;
    }
    ++bt_state.discovery.hid_pending;
    unsigned state = (unsigned)device->conn.state;
    unsigned protocol = (unsigned)device->conn.protocol;
    if (state < 32U) { bt_state.discovery.pending_state_mask |= UINT32_C(1) << state; }
    if (protocol < 8U) { bt_state.discovery.pending_protocol_mask |= (uint8_t)(1U << protocol); }
  }
  // Bluepad32 stops scanning before gap_connect and leaves a failed malloc's
  // HID record until its own timeout. Never interfere with that pending record.
  // Once it is gone, one memory-gated scan reassertion can recover discovery.
  allocation_recovery.Observe(bt_state.discovery.gap_connect_calls,
                             bt_state.discovery.gap_connect_result, now);
  if (attached || bt_state.discovery.hid_ready != 0) { allocation_recovery.Cancel(); }
  const AcarBluetooth::DiscoveryConditions conditions = {
      bt_state.discovery.setup_ready && hci_get_state() == HCI_STATE_WORKING &&
          bt_state.discovery.ble_enabled && discovery_configured,
      attached, bt_state.discovery.hid_pending, bt_state.discovery.hid_ready};
  if (allocation_recovery.Due(now, conditions)) {
    const uint32_t capabilities = MALLOC_CAP_DEFAULT | MALLOC_CAP_INTERNAL;
    uint32_t available = heap_caps_get_free_size(capabilities);
    uint32_t largest = heap_caps_get_largest_free_block(capabilities);
    bt_state.discovery.recovery_heap_free = available;
    bt_state.discovery.recovery_heap_largest = largest;
    // This pinned BTstack malloc backend adds an eight-byte tracking header.
    if (allocation_recovery.Check(now, conditions, sizeof(hci_connection_t) + 8U,
                                  available, largest)) {
      uni_bt_le_scan_start();
      discovery_scanning = true;
      ++bt_state.event_counter;
    }
  }
  bt_state.discovery.recovery_waiting = allocation_recovery.Waiting();
  bt_state.discovery.recovery_checks = allocation_recovery.Checks();
  bt_state.discovery.recovery_memory_waits = allocation_recovery.MemoryWaits();
  bt_state.discovery.recovery_resumes = allocation_recovery.Resumes();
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
  DiscoveryDiagnostics &diagnostic = bt_state.discovery;
  diagnostic.scan_parameter_status = 0xff;
  diagnostic.scan_enable_status = 0xff;
  diagnostic.classic_stop_result = -1;
  diagnostic.classic_periodic_status = 0xff;
  diagnostic.classic_exit_status = 0xff;
  diagnostic.create_command_status = 0xff;
  diagnostic.connection_status = 0xff;
  diagnostic.disconnect_reason = 0xff;
  // The wrapper can observe the original discovery before Arduino setup.
  // Preserve those early results rather than replacing them with "unseen".
  if (diagnostic.gap_connect_calls == 0) {
    diagnostic.gap_connect_result = 0xff;
    diagnostic.gap_connect_address_type = 0xff;
  }
  // Sample persisted configuration once at startup, without changing it or
  // exposing addresses, bonding keys, advertising payloads or other contents.
  diagnostic.ble_enabled = uni_bt_le_is_enabled();
  diagnostic.allowlist_enabled = uni_bt_allowlist_is_enabled();
  const bd_addr_t *addresses = nullptr;
  int total = 0;
  uni_bt_allowlist_get_all(&addresses, &total);
  const bd_addr_t empty_address = {};
  if (addresses != nullptr) {
    for (int index = 0; index < total && index < 4; ++index) {
      if (memcmp(addresses[index], empty_address, sizeof(empty_address)) != 0) {
        ++diagnostic.allowlist_entries;
      }
    }
  }
  diagnostic.ble_bonds_boot = diagnostic.ble_enabled ? le_device_db_count() : -1;
  diagnostic.properties_sampled = true;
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

// Called only by the BTstack task's wrapped gap_connect. No input address is
// retained, and the observation never changes discovery, link or motor state.
void ObserveGapConnectMemory() {
  DiscoveryDiagnostics &diagnostic = bt_state.discovery;
  diagnostic.connect_heap_default_free = heap_caps_get_free_size(MALLOC_CAP_DEFAULT);
  diagnostic.connect_heap_default_largest = heap_caps_get_largest_free_block(MALLOC_CAP_DEFAULT);
  diagnostic.connect_heap_internal_free =
      heap_caps_get_free_size(MALLOC_CAP_DEFAULT | MALLOC_CAP_INTERNAL);
  diagnostic.connect_heap_internal_largest =
      heap_caps_get_largest_free_block(MALLOC_CAP_DEFAULT | MALLOC_CAP_INTERNAL);
  diagnostic.hci_connection_bytes = sizeof(hci_connection_t);
}

void ObserveGapConnectResult(uint8_t result, uint8_t address_type) {
  ++bt_state.discovery.gap_connect_calls;
  bt_state.discovery.gap_connect_result = result;
  bt_state.discovery.gap_connect_address_type = address_type;
}
}

extern "C" uint8_t __real_gap_connect(const bd_addr_t addr, bd_addr_type_t addr_type);
extern "C" uint8_t __wrap_gap_connect(const bd_addr_t addr, bd_addr_type_t addr_type) {
  BtLinkGuard::ObserveGapConnectMemory();
  uint8_t result = __real_gap_connect(addr, addr_type);
  BtLinkGuard::ObserveGapConnectResult(result, (uint8_t)addr_type);
  return result;
}
