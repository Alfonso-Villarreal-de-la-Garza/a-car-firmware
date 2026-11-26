#include "lidar_probe.h"
#ifdef ACAR_LIDAR_C1
#include "lidar_protocol.h"
#include "lidar_uart_stm32.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define LINE_BYTES 448U
#define LINE_COUNT 8U
#define POINT_COUNT 720U
#define QUERY_TIMEOUT_MS 1000U
#define SCAN_DURATION_MS 5000U
#define STOP_SETTLE_MS 100U

typedef enum {
  IDLE, INITIAL_STOP, INFO_DESCRIPTOR, INFO_DATA, HEALTH_DESCRIPTOR,
  HEALTH_DATA, SCAN_DESCRIPTOR, SCAN_DATA, FINAL_STOP, FINISHED
} ProbeState;
static ProbeState state;
static bool initialized, have_info, have_health, stop_sent, capture_started;
static bool check_only;
static bool capturing, capture_complete, capture_truncated, dump_active, dump_started, peek_ready;
static uint32_t state_since, scan_since, probe_sequence, nodes, ranges, starts;
static uint32_t sync_bytes, discarded, report_dropped, last_rx_ms;
static uint16_t min_range, max_range;
static uint64_t coverage;
static LidarInfo info;
static LidarHealth health;
static LidarUartStats baseline;
static uint8_t packet[20];
static size_t packet_used, sample_count, dump_index;
static LidarNode samples[POINT_COUNT];
static char lines[LINE_COUNT][LINE_BYTES], reason[32];
static unsigned line_head, line_tail, line_used, peek_kind;

static void Emit(const char *format, ...)
{
  if (line_used == LINE_COUNT) { ++report_dropped; return; }
  va_list args;
  va_start(args, format);
  int length = vsnprintf(lines[line_head], LINE_BYTES, format, args);
  va_end(args);
  if (length < 0 || (size_t)length >= LINE_BYTES) { ++report_dropped; return; }
  line_head = (line_head + 1U) % LINE_COUNT;
  ++line_used;
}

static bool Send(uint8_t operation)
{
  const uint8_t command[] = {0xa5U, operation};
  return LidarUart_Send(command, sizeof(command));
}

bool LidarProbe_Busy(void) { return state != IDLE && state != FINISHED; }

static void Finish(const char *why, uint32_t now)
{
  if (state == FINAL_STOP) { return; }
  (void)snprintf(reason, sizeof(reason), "%s", why);
  stop_sent = Send(0x25U);
  state = FINAL_STOP;
  state_since = now;
  last_rx_ms = now;
  packet_used = 0;
  capturing = false;
}

static bool Query(uint8_t operation, ProbeState next, uint32_t now)
{
  LidarUart_FlushRx();
  packet_used = 0;
  if (!Send(operation)) { Finish("tx_failed", now); return false; }
  state = next;
  state_since = now;
  if (operation == 0x20U) { scan_since = now; }
  return true;
}

void LidarProbe_Init(void)
{
  state = IDLE;
  initialized = LidarUart_Init();
  have_info = have_health = dump_active = peek_ready = false;
  line_head = line_tail = line_used = 0;
  probe_sequence = report_dropped = 0;
  sample_count = 0;
  stop_sent = initialized && Send(0x25U);
  Emit("lidar event=init ready=%u uart=4 tx=PC10 rx=PC11 baud=460800 motor_outputs=locked startup_stop_sent=%u\r\n",
       (unsigned)initialized, (unsigned)stop_sent);
}

static bool Begin(uint32_t now, bool only_check)
{
  if (!initialized || LidarProbe_Busy() || dump_active) { return false; }
  ++probe_sequence;
  check_only = only_check;
  nodes = ranges = starts = sync_bytes = discarded = 0;
  coverage = 0;
  min_range = UINT16_MAX; max_range = 0;
  sample_count = packet_used = 0;
  have_info = have_health = capture_started = capturing = capture_complete = capture_truncated = false;
  baseline = LidarUart_GetStats();
  LidarUart_FlushRx();
  stop_sent = Send(0x25U);
  state = INITIAL_STOP; state_since = now;
  Emit("lidar event=test_begin probe=%lu scan_ms=%u initial_stop_sent=%u\r\n",
       (unsigned long)probe_sequence, check_only ? 0U : SCAN_DURATION_MS, (unsigned)stop_sent);
  if (!stop_sent) { Finish("initial_stop_tx_failed", now); }
  return true;
}

bool LidarProbe_Start(uint32_t now) { return Begin(now, false); }
bool LidarProbe_Check(uint32_t now) { return Begin(now, true); }

void LidarProbe_Stop(uint32_t now)
{
  dump_active = false;
  if (!initialized) { return; }
  if (state == FINAL_STOP) {
    stop_sent = Send(0x25U);
    (void)snprintf(reason, sizeof(reason), "user_stop");
    state_since = last_rx_ms = now;
    return;
  }
  Finish("user_stop", now);
}

static void Node(const LidarNode *node)
{
  ++nodes;
  if (node->start) {
    ++starts;
    if (!capture_started) { capture_started = capturing = true; }
    else if (capturing) { capturing = false; capture_complete = true; }
  }
  if (capturing) {
    if (sample_count < POINT_COUNT) { samples[sample_count++] = *node; }
    else { capture_truncated = true; }
  }
  /* Format-valid zero range remains aligned but is not a usable distance. */
  if (node->distance_q2 == 0) { return; }
  ++ranges;
  if (node->distance_q2 < min_range) { min_range = node->distance_q2; }
  if (node->distance_q2 > max_range) { max_range = node->distance_q2; }
  coverage |= UINT64_C(1) << (node->angle_q6 / 640U);
}

static void Byte(uint8_t value, uint32_t now)
{
  if (state == FINAL_STOP) { last_rx_ms = now; ++discarded; return; }
  if (state == INITIAL_STOP || state == IDLE || state == FINISHED) { return; }
  packet[packet_used++] = value;
  if (state == INFO_DESCRIPTOR || state == HEALTH_DESCRIPTOR || state == SCAN_DESCRIPTOR) {
    if (packet_used < 7U) { return; }
    LidarDescriptor descriptor;
    if (!Lidar_ParseDescriptor(packet, &descriptor)) {
      memmove(packet, packet + 1, 6); packet_used = 6; ++discarded; return;
    }
    bool expected = (state == INFO_DESCRIPTOR && descriptor.length == 20U && descriptor.mode == 0 && descriptor.type == 4U) ||
        (state == HEALTH_DESCRIPTOR && descriptor.length == 3U && descriptor.mode == 0 && descriptor.type == 6U) ||
        (state == SCAN_DESCRIPTOR && descriptor.length == 5U && descriptor.mode == 1 && descriptor.type == 0x81U);
    if (!expected) {
      Emit("lidar event=unexpected_descriptor length=%lu mode=%u type=%u\r\n",
           (unsigned long)descriptor.length, descriptor.mode, descriptor.type);
      Finish("unexpected_descriptor", now); return;
    }
    packet_used = 0;
    state = state == INFO_DESCRIPTOR ? INFO_DATA : state == HEALTH_DESCRIPTOR ? HEALTH_DATA : SCAN_DATA;
    return;
  }
  if (state == INFO_DATA && packet_used == 20U) {
    if (!Lidar_ParseInfo(packet, packet_used, &info)) { Finish("bad_info", now); return; }
    have_info = true;
    char serial[33];
    for (unsigned i = 0; i < 16U; ++i) { (void)snprintf(serial + i * 2U, 3, "%02X", info.serial[i]); }
    Emit("lidar event=info probe=%lu model=%u firmware_major=%u firmware_minor=%u hardware=%u serial=%s\r\n",
         (unsigned long)probe_sequence, info.model, info.firmware_major, info.firmware_minor, info.hardware, serial);
    if ((info.model >> 4) != 4U) { Finish("not_c1_model", now); return; }
    (void)Query(0x52U, HEALTH_DESCRIPTOR, now);
  } else if (state == HEALTH_DATA && packet_used == 3U) {
    if (!Lidar_ParseHealth(packet, packet_used, &health)) { Finish("bad_health", now); return; }
    have_health = true;
    Emit("lidar event=health probe=%lu status=%u error_code=%u\r\n",
         (unsigned long)probe_sequence, health.status, health.error_code);
    if (health.status == 2U) { Finish("health_error", now); return; }
    if (check_only) { Finish("check_complete", now); return; }
    if (Query(0x20U, SCAN_DESCRIPTOR, now)) {
      Emit("lidar event=scan_begin probe=%lu deadline_ms=%u\r\n", (unsigned long)probe_sequence, SCAN_DURATION_MS);
    }
  } else if (state == SCAN_DATA && packet_used == 5U) {
    LidarNode node;
    if (Lidar_ParseNode(packet, &node)) { Node(&node); packet_used = 0; }
    else { memmove(packet, packet + 1, 4); packet_used = 4; ++sync_bytes; }
  }
}

static unsigned CoverageBins(void)
{
  unsigned count = 0;
  for (unsigned i = 0; i < 36U; ++i) { count += (unsigned)((coverage >> i) & 1U); }
  return count;
}

void LidarProbe_Process(uint32_t now)
{
  LidarUart_Poll();
  LidarUartStats current = LidarUart_GetStats();
  if (LidarProbe_Busy() && state != FINAL_STOP &&
      (current.overruns != baseline.overruns || current.error_count != baseline.error_count ||
       current.rearm_failures != baseline.rearm_failures)) { Finish("uart_rx_error", now); }
  if ((state == SCAN_DESCRIPTOR || state == SCAN_DATA) && now - scan_since >= SCAN_DURATION_MS) {
    Finish("scan_complete", now);
  } else if ((state == INFO_DESCRIPTOR || state == INFO_DATA || state == HEALTH_DESCRIPTOR || state == HEALTH_DATA) &&
             now - state_since >= QUERY_TIMEOUT_MS) { Finish("query_timeout", now); }
  else if (state == SCAN_DESCRIPTOR && now - state_since >= QUERY_TIMEOUT_MS) { Finish("scan_descriptor_timeout", now); }
  uint8_t received[512];
  size_t count = LidarUart_Read(received, sizeof(received));
  for (size_t i = 0; i < count; ++i) { Byte(received[i], now); }
  if (state == INITIAL_STOP && now - state_since >= STOP_SETTLE_MS) { (void)Query(0x50U, INFO_DESCRIPTOR, now); }
  if (state == FINAL_STOP && now - state_since >= STOP_SETTLE_MS) {
    bool quiet = now - last_rx_ms >= 30U;
    if (!quiet && now - state_since < 300U) { return; }
    current = LidarUart_GetStats();
    bool io_ok = current.overruns == baseline.overruns && current.error_count == baseline.error_count &&
        current.rearm_failures == baseline.rearm_failures;
    bool scan_ok = strcmp(reason, "scan_complete") == 0 && stop_sent && quiet && io_ok &&
        nodes >= 100U && ranges >= 100U && starts >= 2U && sync_bytes == 0;
    bool check_ok = check_only && strcmp(reason, "check_complete") == 0 &&
        have_info && have_health && health.status != 2U && stop_sent && quiet && io_ok;
    Emit("lidar event=result probe=%lu scan_ok=%u check_ok=%u reason=%s nodes=%lu ranges=%lu starts=%lu complete_revolutions=%lu coverage_bins=%u min_q2=%u max_q2=%u sync_bytes=%lu rx_bytes=%lu overruns=%lu errors=%lu stop_sent=%u quiet=%u saved=%u truncated=%u\r\n",
         (unsigned long)probe_sequence, (unsigned)scan_ok, (unsigned)check_ok, reason, (unsigned long)nodes,
         (unsigned long)ranges, (unsigned long)starts, (unsigned long)(starts ? starts - 1U : 0U), CoverageBins(),
         ranges ? min_range : 0U, max_range, (unsigned long)sync_bytes,
         (unsigned long)(current.rx_bytes - baseline.rx_bytes), (unsigned long)(current.overruns - baseline.overruns),
         (unsigned long)(current.error_count - baseline.error_count), (unsigned)stop_sent, (unsigned)quiet,
         (unsigned)sample_count, (unsigned)capture_truncated);
    state = FINISHED;
  }
}

void LidarProbe_RequestStatus(void)
{
  LidarUartStats current = LidarUart_GetStats();
  Emit("lidar event=status ready=%u busy=%u state=%u probe=%lu info=%u health=%u rx_bytes=%lu overruns=%lu errors=%lu hal_error_bits=%lu rearm_failures=%lu rx_level=%lu saved=%u report_dropped=%lu\r\n",
       (unsigned)initialized, (unsigned)LidarProbe_Busy(), (unsigned)state, (unsigned long)probe_sequence,
       (unsigned)have_info, (unsigned)have_health, (unsigned long)current.rx_bytes, (unsigned long)current.overruns,
       (unsigned long)current.error_count, (unsigned long)current.hal_error_bits, (unsigned long)current.rearm_failures,
       (unsigned long)current.rx_level, (unsigned)sample_count, (unsigned long)report_dropped);
}

bool LidarProbe_RequestDump(void)
{
  if (LidarProbe_Busy() || dump_active || sample_count == 0) { return false; }
  dump_active = true; dump_started = false; dump_index = 0;
  return true;
}

size_t LidarProbe_PeekLine(char *destination, size_t capacity)
{
  peek_ready = false;
  if (!destination || capacity == 0) { return 0; }
  int length = 0;
  if (line_used) {
    size_t used = strlen(lines[line_tail]);
    if (used >= capacity) { return 0; }
    memcpy(destination, lines[line_tail], used + 1U); peek_kind = 1; length = (int)used;
  } else if (dump_active) {
    if (!dump_started) {
      length = snprintf(destination, capacity, "lidar event=dump_begin probe=%lu points=%u frame=lidar first_complete_revolution=%u\r\n",
                        (unsigned long)probe_sequence, (unsigned)sample_count,
                        (unsigned)(capture_complete && !capture_truncated)); peek_kind = 2;
    } else if (dump_index < sample_count) {
      const LidarNode *node = &samples[dump_index];
      length = snprintf(destination, capacity, "lidar_point probe=%lu index=%u angle_q6=%u distance_q2=%u quality=%u start=%u\r\n",
          (unsigned long)probe_sequence, (unsigned)dump_index, node->angle_q6, node->distance_q2, node->quality, (unsigned)node->start);
      peek_kind = 3;
    } else {
      length = snprintf(destination, capacity, "lidar event=dump_end probe=%lu points=%u\r\n",
                        (unsigned long)probe_sequence, (unsigned)sample_count); peek_kind = 4;
    }
  }
  peek_ready = length > 0 && (size_t)length < capacity;
  return peek_ready ? (size_t)length : 0;
}

void LidarProbe_LineSent(void)
{
  if (!peek_ready) { return; }
  if (peek_kind == 1 && line_used) { line_tail = (line_tail + 1U) % LINE_COUNT; --line_used; }
  else if (peek_kind == 2) { dump_started = true; }
  else if (peek_kind == 3) { ++dump_index; }
  else if (peek_kind == 4) { dump_active = false; }
  peek_ready = false;
}
#endif
