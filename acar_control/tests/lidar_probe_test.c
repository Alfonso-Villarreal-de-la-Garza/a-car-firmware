#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* The existing fake HAL covers GPIO/timers. This opaque declaration is all
 * the transport callback declarations need; no HAL or MCU code is linked. */
typedef struct __UART_HandleTypeDef UART_HandleTypeDef;
#include "../lidar_probe.h"
#include "../lidar_uart_stm32.h"

#ifndef ACAR_LIDAR_C1
#define ACAR_LIDAR_C1
#endif
#ifndef ACAR_LIDAR_TIMED_STREAM
#define ACAR_LIDAR_DIAGNOSTIC
#endif

#define COMMAND_STOP 0x25U
#define COMMAND_INFO 0x50U
#define COMMAND_HEALTH 0x52U
#define COMMAND_SCAN 0x20U
#define TEST_RX_CAPACITY 8192U
#define TEST_TX_CAPACITY 128U
#define TRANSCRIPT_CAPACITY 65536U

typedef struct {
  uint8_t command;
  uint32_t at_ms;
} TestCommand;

static uint8_t incoming[TEST_RX_CAPACITY];
static size_t incoming_head, incoming_tail;
static LidarUartStats uart_stats;
static TestCommand commands[TEST_TX_CAPACITY];
static size_t command_count;
static uint32_t now_ms;
static bool init_result, send_result;
static char transcript[TRANSCRIPT_CAPACITY];
static size_t transcript_length;

bool LidarUart_Init(void) { return init_result; }

bool LidarUart_Send(const uint8_t *bytes, size_t length)
{
  assert(bytes != NULL && length == 2U && bytes[0] == 0xa5U);
  assert(command_count < TEST_TX_CAPACITY);
  commands[command_count++] = (TestCommand){bytes[1], now_ms};
  return send_result;
}

size_t LidarUart_Read(uint8_t *bytes, size_t maximum)
{
  size_t count = incoming_head - incoming_tail;
  if (count > maximum) { count = maximum; }
  memcpy(bytes, incoming + incoming_tail, count);
  incoming_tail += count;
  return count;
}

void LidarUart_FlushRx(void) { incoming_tail = incoming_head; }
void LidarUart_Poll(void) {}

LidarUartStats LidarUart_GetStats(void)
{
  LidarUartStats result = uart_stats;
  result.rx_level = (uint32_t)(incoming_head - incoming_tail);
  return result;
}

/* Include the actual FSM after its transport fakes. The host runner links
 * this test and lidar_protocol.c, without the hardware transport or HAL. */
#include "../lidar_probe.c"

static void Feed(const uint8_t *bytes, size_t length)
{
  assert(incoming_head + length <= sizeof(incoming));
  memcpy(incoming + incoming_head, bytes, length);
  incoming_head += length;
  uart_stats.rx_bytes += (uint32_t)length;
}

static void ProcessAt(uint32_t time)
{
  now_ms = time;
  LidarProbe_Process(time);
}

static void Drain(void)
{
  char line[512];
  for (unsigned iteration = 0; iteration < 1024U; ++iteration) {
    size_t length = LidarProbe_PeekLine(line, sizeof(line));
    if (length == 0U) { return; }
    assert(length < sizeof(line));
    assert(line[length] == '\0');
    assert(length >= 2U && line[length - 1U] == '\n');
    assert(strncmp(line, "@L1,", 4U) == 0 || strncmp(line, "@L2,", 4U) == 0 || line[length - 2U] == '\r');
    assert(transcript_length + length < sizeof(transcript));
    memcpy(transcript + transcript_length, line, length);
    transcript_length += length;
    transcript[transcript_length] = '\0';
    LidarProbe_LineSent();
  }
  assert(!"output failed to drain within its bounded point count");
}

static void Reset(void)
{
  incoming_head = incoming_tail = command_count = 0U;
  transcript_length = 0U;
  transcript[0] = '\0';
  memset(&uart_stats, 0, sizeof(uart_stats));
  memset(commands, 0, sizeof(commands));
  init_result = send_result = true;
  now_ms = 1000U;
  LidarProbe_Init();
  assert(command_count == 1U && commands[0].command == COMMAND_STOP);
  assert(commands[0].at_ms == now_ms);
  command_count = 0U;
  Drain();
  transcript_length = 0U;
  transcript[0] = '\0';
}

static size_t CountCommand(uint8_t command)
{
  size_t count = 0U;
  for (size_t index = 0; index < command_count; ++index) {
    if (commands[index].command == command) { ++count; }
  }
  return count;
}

static void ExpectLastCommand(uint8_t command)
{
  assert(command_count != 0U);
  assert(commands[command_count - 1U].command == command);
}

static void PumpToCommand(uint8_t command)
{
  for (unsigned attempt = 0; attempt < 10U; ++attempt) {
    if (command_count != 0U && commands[command_count - 1U].command == command) {
      return;
    }
    ProcessAt(now_ms + 1U);
  }
  ExpectLastCommand(command);
}

static void FeedInfo(uint8_t model)
{
  const uint8_t descriptor[] = {0xa5, 0x5a, 20, 0, 0, 0, 4};
  uint8_t payload[20] = {model, 0x24, 1, 2};
  for (unsigned index = 0; index < 16U; ++index) {
    payload[index + 4U] = (uint8_t)index;
  }
  Feed(descriptor, sizeof(descriptor));
  Feed(payload, sizeof(payload));
}

static void FeedHealth(uint8_t status)
{
  const uint8_t descriptor[] = {0xa5, 0x5a, 3, 0, 0, 0, 6};
  const uint8_t payload[] = {status, 0, 0};
  Feed(descriptor, sizeof(descriptor));
  Feed(payload, sizeof(payload));
}

static void FeedScanDescriptor(void)
{
  const uint8_t descriptor[] = {0xa5, 0x5a, 5, 0, 0, 0x40, 0x81};
  Feed(descriptor, sizeof(descriptor));
}

static void ConsumeInput(void)
{
  for (unsigned iteration = 0; iteration < 32U; ++iteration) {
    if (incoming_tail == incoming_head) { return; }
    ProcessAt(now_ms + 1U);
  }
  assert(!"finite fixture input was not consumed");
}

static void BeginToInfo(bool only_check)
{
  size_t prior = command_count;
  assert(only_check ? LidarProbe_Check(now_ms) : LidarProbe_Start(now_ms));
  assert(LidarProbe_Busy());
  assert(command_count == prior + 1U);
  ExpectLastCommand(COMMAND_STOP);
  assert(!LidarProbe_Start(now_ms));
  assert(!LidarProbe_Check(now_ms));
  assert(!LidarProbe_RequestDump());
  uint32_t start = now_ms;
  ProcessAt(start + 99U);
  assert(command_count == prior + 1U);
  ProcessAt(start + 100U);
  ExpectLastCommand(COMMAND_INFO);
  assert(command_count == prior + 2U);
}

static void StartToInfo(void) { BeginToInfo(false); }
static void CheckToInfo(void) { BeginToInfo(true); }

static uint32_t StartToScan(void)
{
  StartToInfo();
  FeedInfo(0x40U);
  PumpToCommand(COMMAND_HEALTH);
  FeedHealth(0U);
  PumpToCommand(COMMAND_SCAN);
  return commands[command_count - 1U].at_ms;
}

static void FinishStop(void)
{
  uint32_t stopped = now_ms;
  assert(LidarProbe_Busy());
  ProcessAt(stopped + 99U);
  assert(LidarProbe_Busy());
  ProcessAt(stopped + 100U);
  assert(!LidarProbe_Busy());
  Drain();
}

static void CaptureStopsAtFiveSeconds(void)
{
  Reset();
  uint32_t scan_start = StartToScan();
  FeedScanDescriptor();
  ProcessAt(now_ms + 1U);
  const uint8_t nodes[] = {
    0xfd, 0x81, 0x16, 0x49, 0x13, /* quality 63, 45 deg, 1234.25 mm */
    0x1e, 0x01, 0x00, 0x00, 0x00, /* quality 7, zero distance */
    0x02, 0x01, 0x00, 0xa0, 0x0f, /* zero quality, 1000 mm */
    0x06, 0x01, 0x2d, 0xd0, 0x07  /* quality 1, 90 deg, 500 mm */
  };
  Feed(nodes, sizeof(nodes));
  const uint8_t next_start[] = {0xfd, 0x01, 0x5a, 0x40, 0x1f};
  const uint8_t additional[] = {0x06, 0x01, 0x2d, 0xd0, 0x07};
  Feed(next_start, sizeof(next_start));
  for (unsigned index = 0; index < 100U; ++index) {
    Feed(additional, sizeof(additional));
  }
  ProcessAt(now_ms + 1U);
  ProcessAt(now_ms + 1U);
  Drain();
  assert(!LidarProbe_RequestDump());
  ProcessAt(scan_start + 4999U);
  assert(CountCommand(COMMAND_STOP) == 1U);
  ProcessAt(scan_start + 5000U);
  assert(CountCommand(COMMAND_STOP) == 2U);
  ExpectLastCommand(COMMAND_STOP);
  assert(commands[command_count - 1U].at_ms == scan_start + 5000U);
  assert(command_count == 5U);
  FinishStop();
  assert(strstr(transcript, "event=info probe=1 model=64 firmware_major=1 firmware_minor=36 hardware=2 serial=000102030405060708090A0B0C0D0E0F\r\n"));
  assert(strstr(transcript, "event=health probe=1 status=0 error_code=0\r\n"));
  assert(strstr(transcript, "scan_ok=1 check_ok=0 reason=scan_complete nodes=105 ranges=104 starts=2 complete_revolutions=1 coverage_bins=4 min_q2=2000 max_q2=8000 sync_bytes=0"));
  assert(strstr(transcript, "overruns=0 errors=0 stop_sent=1 quiet=1 saved=4 truncated=0\r\n"));
  assert(LidarProbe_RequestDump());
  assert(!LidarProbe_Start(now_ms));
  assert(!LidarProbe_Check(now_ms));
  assert(!LidarProbe_RequestDump());
  Drain();
  assert(strstr(transcript, "event=dump_begin probe=1 points=4 frame=lidar first_complete_revolution=1\r\n"));
  assert(strstr(transcript, "lidar_point probe=1 index=0 angle_q6=2880 distance_q2=4937 quality=63 start=1\r\n"));
  assert(strstr(transcript, "lidar_point probe=1 index=1 angle_q6=0 distance_q2=0 quality=7 start=0\r\n"));
  assert(strstr(transcript, "lidar_point probe=1 index=2 angle_q6=0 distance_q2=4000 quality=0 start=0\r\n"));
  assert(strstr(transcript, "lidar_point probe=1 index=3 angle_q6=5760 distance_q2=2000 quality=1 start=0\r\n"));
  assert(strstr(transcript, "event=dump_end probe=1 points=4\r\n"));
}

static void ExplicitStopAtEveryStage(void)
{
  for (unsigned stage = 0; stage < 6U; ++stage) {
    Reset();
    if (stage == 1U) {
      assert(LidarProbe_Start(now_ms));
    } else if (stage >= 2U) {
      StartToInfo();
      if (stage >= 3U) {
        FeedInfo(0x40U);
        PumpToCommand(COMMAND_HEALTH);
      }
      if (stage >= 4U) {
        FeedHealth(0U);
        PumpToCommand(COMMAND_SCAN);
      }
      if (stage == 5U) {
        FeedScanDescriptor();
        ProcessAt(now_ms + 1U);
      }
    }
    size_t prior = command_count;
    LidarProbe_Stop(now_ms);
    assert(command_count == prior + 1U);
    ExpectLastCommand(COMMAND_STOP);
    FinishStop();
    if (stage < 4U) { assert(CountCommand(COMMAND_SCAN) == 0U); }
  }
}

static void WrongModelAndHealthBlockScan(void)
{
  Reset();
  StartToInfo();
  FeedInfo(0x30U);
  PumpToCommand(COMMAND_STOP);
  assert(CountCommand(COMMAND_SCAN) == 0U);
  assert(CountCommand(COMMAND_HEALTH) == 0U);
  FinishStop();

  Reset();
  StartToInfo();
  FeedInfo(0x40U);
  PumpToCommand(COMMAND_HEALTH);
  FeedHealth(2U);
  PumpToCommand(COMMAND_STOP);
  assert(CountCommand(COMMAND_SCAN) == 0U);
  FinishStop();
}

static void ReplyTimeoutsAlwaysStop(void)
{
  for (unsigned stage = 0; stage < 5U; ++stage) {
    Reset();
    StartToInfo();
    if (stage == 1U) {
      const uint8_t partial[] = {0xa5, 0x5a, 20};
      Feed(partial, sizeof(partial));
      ProcessAt(now_ms + 1U);
    } else if (stage == 2U) {
      const uint8_t descriptor[] = {0xa5, 0x5a, 20, 0, 0, 0, 4};
      Feed(descriptor, sizeof(descriptor));
      ProcessAt(now_ms + 1U);
    } else if (stage >= 3U) {
      FeedInfo(0x40U);
      PumpToCommand(COMMAND_HEALTH);
      if (stage == 4U) {
        FeedHealth(0U);
        PumpToCommand(COMMAND_SCAN);
      }
    }
    size_t prior = CountCommand(COMMAND_STOP);
    ProcessAt(now_ms + 10000U);
    ExpectLastCommand(COMMAND_STOP);
    assert(CountCommand(COMMAND_STOP) == prior + 1U);
    FinishStop();
    if (stage < 4U) { assert(CountCommand(COMMAND_SCAN) == 0U); }
  }
}

static void MalformedDescriptorStops(void)
{
  Reset();
  StartToInfo();
  const uint8_t wrong_type[] = {0xa5, 0x5a, 20, 0, 0, 0, 6};
  Feed(wrong_type, sizeof(wrong_type));
  PumpToCommand(COMMAND_STOP);
  assert(CountCommand(COMMAND_SCAN) == 0U);
  FinishStop();
}

static void TransportLossStops(void)
{
  for (unsigned stage = 0; stage < 2U; ++stage) {
    for (unsigned failure = 0; failure < 3U; ++failure) {
      Reset();
      if (stage == 0U) { StartToInfo(); }
      else {
        (void)StartToScan();
        FeedScanDescriptor();
        ProcessAt(now_ms + 1U);
      }
      if (failure == 0U) {
        ++uart_stats.error_count;
        uart_stats.hal_error_bits |= 8U;
      } else if (failure == 1U) { ++uart_stats.overruns; }
      else { ++uart_stats.rearm_failures; }
      size_t prior = CountCommand(COMMAND_STOP);
      ProcessAt(now_ms + 1U);
      ExpectLastCommand(COMMAND_STOP);
      assert(CountCommand(COMMAND_STOP) == prior + 1U);
      FinishStop();
    }
  }
}

static void PeekDoesNotConsume(void)
{
  Reset();
  LidarProbe_RequestStatus();
  char original[512], again[512], small[1];
  size_t length = LidarProbe_PeekLine(original, sizeof(original));
  assert(length != 0U && length < sizeof(original));
  assert(LidarProbe_PeekLine(small, sizeof(small)) == 0U);
  LidarProbe_LineSent();
  assert(LidarProbe_PeekLine(NULL, sizeof(original)) == 0U);
  LidarProbe_LineSent();
  assert(LidarProbe_PeekLine(again, 0U) == 0U);
  LidarProbe_LineSent();
  assert(LidarProbe_PeekLine(again, sizeof(again)) == length);
  assert(strcmp(original, again) == 0);
  LidarProbe_LineSent();
  Drain();
}

static void StoredRevolutionHasABoundedCapacity(void)
{
  Reset();
  uint32_t scan_start = StartToScan();
  FeedScanDescriptor();
  const uint8_t first[] = {0x05, 1, 0, 0xa0, 0x0f};
  const uint8_t other[] = {0x06, 1, 0, 0xa0, 0x0f};
  Feed(first, sizeof(first));
  for (unsigned index = 0; index < 720U; ++index) { Feed(other, sizeof(other)); }
  Feed(first, sizeof(first));
  ConsumeInput();
  Drain();
  ProcessAt(scan_start + 5000U);
  FinishStop();
  assert(strstr(transcript, "nodes=722 ranges=722 starts=2 complete_revolutions=1 coverage_bins=1 min_q2=4000 max_q2=4000 sync_bytes=0"));
  assert(strstr(transcript, "saved=720 truncated=1\r\n"));
  assert(LidarProbe_RequestDump());
  Drain();
  assert(strstr(transcript, "event=dump_begin probe=1 points=720 frame=lidar first_complete_revolution=0\r\n"));
  assert(strstr(transcript, "lidar_point probe=1 index=719 angle_q6=0 distance_q2=4000 quality=1 start=0\r\n"));
  assert(strstr(transcript, "lidar_point probe=1 index=720 ") == NULL);
  assert(strstr(transcript, "event=dump_end probe=1 points=720\r\n"));
}

static void ContinuousBytesCannotDelayStop(void)
{
  Reset();
  uint32_t scan_start = StartToScan();
  FeedScanDescriptor();
  ProcessAt(now_ms + 1U);
  const uint8_t trailing[] = {0x05, 1, 0, 0xa0, 0x0f};
  Feed(trailing, sizeof(trailing));
  ProcessAt(scan_start + 5000U);
  ExpectLastCommand(COMMAND_STOP);
  Drain();
  for (unsigned duration = 100U; duration <= 300U; duration += 100U) {
    Feed(trailing, sizeof(trailing));
    ProcessAt(scan_start + 5000U + duration);
    if (duration < 300U) { assert(LidarProbe_Busy()); }
  }
  assert(!LidarProbe_Busy());
  Drain();
  assert(strstr(transcript, "scan_ok=0 check_ok=0 reason=scan_complete nodes=0 ranges=0"));
  assert(strstr(transcript, "stop_sent=1 quiet=0"));
}

static void ClockWrapDoesNotExtendScan(void)
{
  Reset();
  now_ms = UINT32_MAX - 150U;
  uint32_t scan_start = StartToScan();
  FeedScanDescriptor();
  ProcessAt(now_ms + 1U);
  ProcessAt(scan_start + 4999U);
  assert(CountCommand(COMMAND_STOP) == 1U);
  ProcessAt(scan_start + 5000U);
  ExpectLastCommand(COMMAND_STOP);
  assert(CountCommand(COMMAND_STOP) == 2U);
  FinishStop();
}

static void FailedCommandsStillAttemptFinalStop(void)
{
  Reset();
  send_result = false;
  assert(LidarProbe_Start(now_ms));
  assert(command_count == 2U && CountCommand(COMMAND_STOP) == 2U);
  FinishStop();
  assert(CountCommand(COMMAND_INFO) == 0U);
  assert(strstr(transcript, "scan_ok=0 check_ok=0 reason=initial_stop_tx_failed"));
  assert(strstr(transcript, "stop_sent=0"));

  Reset();
  StartToInfo();
  FeedInfo(0x40U);
  send_result = false;
  PumpToCommand(COMMAND_STOP);
  assert(CountCommand(COMMAND_HEALTH) == 1U);
  assert(CountCommand(COMMAND_SCAN) == 0U);
  FinishStop();
  assert(strstr(transcript, "scan_ok=0 check_ok=0 reason=tx_failed"));
  assert(strstr(transcript, "stop_sent=0"));

  Reset();
  uint32_t scan_start = StartToScan();
  FeedScanDescriptor();
  ProcessAt(now_ms + 1U);
  send_result = false;
  ProcessAt(scan_start + 5000U);
  ExpectLastCommand(COMMAND_STOP);
  assert(CountCommand(COMMAND_STOP) == 2U);
  FinishStop();
  assert(strstr(transcript, "scan_ok=0 check_ok=0 reason=scan_complete"));
  assert(strstr(transcript, "stop_sent=0"));
}

static void StartupAttemptsStopBeforeAnyProbe(void)
{
  Reset();
  transcript_length = 0U;
  transcript[0] = '\0';
  command_count = 0U;
  LidarProbe_Init();
  assert(command_count == 1U && commands[0].command == COMMAND_STOP);
  assert(!LidarProbe_Busy());
  ProcessAt(now_ms + 10000U);
  assert(command_count == 1U);
  Drain();
  assert(strstr(transcript, "event=init ready=1"));
  assert(strstr(transcript, "startup_stop_sent=1\r\n"));

  command_count = transcript_length = 0U;
  transcript[0] = '\0';
  send_result = false;
  LidarProbe_Init();
  assert(command_count == 1U && commands[0].command == COMMAND_STOP);
  Drain();
  assert(strstr(transcript, "startup_stop_sent=0\r\n"));

  command_count = transcript_length = 0U;
  transcript[0] = '\0';
  init_result = false;
  LidarProbe_Init();
  assert(command_count == 0U);
  assert(!LidarProbe_Start(now_ms));
  assert(!LidarProbe_Check(now_ms));
  LidarProbe_Stop(now_ms);
  assert(command_count == 0U);
  Drain();
  assert(strstr(transcript, "event=init ready=0"));
}

static void CheckOnlyQueriesIdentityAndHealth(void)
{
  for (uint8_t status = 0U; status <= 2U; ++status) {
    Reset();
    CheckToInfo();
    FeedInfo(0x40U);
    PumpToCommand(COMMAND_HEALTH);
    FeedHealth(status);
    PumpToCommand(COMMAND_STOP);
    assert(command_count == 4U);
    assert(CountCommand(COMMAND_STOP) == 2U);
    assert(CountCommand(COMMAND_INFO) == 1U);
    assert(CountCommand(COMMAND_HEALTH) == 1U);
    assert(CountCommand(COMMAND_SCAN) == 0U);
    FinishStop();
    assert(strstr(transcript, "event=test_begin probe=1 scan_ms=0 initial_stop_sent=1\r\n"));
    assert(strstr(transcript, "nodes=0 ranges=0 starts=0 complete_revolutions=0 coverage_bins=0 min_q2=0 max_q2=0 sync_bytes=0"));
    assert(strstr(transcript, "stop_sent=1 quiet=1 saved=0 truncated=0\r\n"));
    if (status == 2U) {
      assert(strstr(transcript, "event=health probe=1 status=2 error_code=0\r\n"));
      assert(strstr(transcript, "scan_ok=0 check_ok=0 reason=health_error"));
    } else {
      assert(strstr(transcript, "scan_ok=0 check_ok=1 reason=check_complete"));
      if (status == 1U) {
        assert(strstr(transcript, "event=health probe=1 status=1 error_code=0\r\n"));
      }
    }
    assert(!LidarProbe_RequestDump());
    ProcessAt(now_ms + 10000U);
    assert(CountCommand(COMMAND_SCAN) == 0U && command_count == 4U);
  }
}

static void CheckTimeoutsNeverStartScan(void)
{
  for (unsigned stage = 0; stage < 4U; ++stage) {
    Reset();
    CheckToInfo();
    if (stage == 1U) {
      const uint8_t descriptor[] = {0xa5, 0x5a, 20, 0, 0, 0, 4};
      const uint8_t partial[] = {0x40, 0x24, 1, 2};
      Feed(descriptor, sizeof(descriptor));
      Feed(partial, sizeof(partial));
      ProcessAt(now_ms + 1U);
    } else if (stage >= 2U) {
      FeedInfo(0x40U);
      PumpToCommand(COMMAND_HEALTH);
      if (stage == 3U) {
        const uint8_t descriptor[] = {0xa5, 0x5a, 3, 0, 0, 0, 6};
        const uint8_t partial[] = {0};
        Feed(descriptor, sizeof(descriptor));
        Feed(partial, sizeof(partial));
        ProcessAt(now_ms + 1U);
      }
    }
    uint32_t query_started = commands[command_count - 1U].at_ms;
    ProcessAt(query_started + 999U);
    assert(CountCommand(COMMAND_STOP) == 1U);
    ProcessAt(query_started + 1000U);
    ExpectLastCommand(COMMAND_STOP);
    assert(CountCommand(COMMAND_STOP) == 2U);
    assert(CountCommand(COMMAND_SCAN) == 0U);
    FinishStop();
    assert(strstr(transcript, "scan_ok=0 check_ok=0 reason=query_timeout"));
  }
}

static void CancelledCheckCannotReportSuccess(void)
{
  for (unsigned stage = 0; stage < 3U; ++stage) {
    Reset();
    CheckToInfo();
    if (stage >= 1U) {
      FeedInfo(0x40U);
      PumpToCommand(COMMAND_HEALTH);
    }
    if (stage == 2U) {
      FeedHealth(0U);
      PumpToCommand(COMMAND_STOP);
    }
    size_t prior = command_count;
    LidarProbe_Stop(now_ms);
    assert(command_count == prior + 1U);
    ExpectLastCommand(COMMAND_STOP);
    assert(CountCommand(COMMAND_SCAN) == 0U);
    FinishStop();
    assert(strstr(transcript, "scan_ok=0 check_ok=0 reason=user_stop"));
  }
}

static void CheckRejectsTransportFailureAfterHealth(void)
{
  Reset();
  CheckToInfo();
  FeedInfo(0x40U);
  PumpToCommand(COMMAND_HEALTH);
  FeedHealth(0U);
  PumpToCommand(COMMAND_STOP);
  uart_stats.rx_bytes = uart_stats.overruns = uart_stats.error_count = UINT32_MAX;
  uart_stats.hal_error_bits = uart_stats.rearm_failures = UINT32_MAX;
  FinishStop();
  assert(strstr(transcript, "scan_ok=0 check_ok=0 reason=check_complete"));
  assert(strstr(transcript, "rx_bytes=4294967295 overruns=4294967295 errors=4294967295 stop_sent=1 quiet=1 saved=0 truncated=0\r\n"));
  assert(CountCommand(COMMAND_SCAN) == 0U);
}

static void FeedNode(bool start, uint16_t angle_q6, uint16_t distance_q2)
{
  assert(angle_q6 < 23040U);
  const uint8_t encoded[] = {
    (uint8_t)((7U << 2U) | (start ? 1U : 2U)),
    (uint8_t)(((angle_q6 & 127U) << 1U) | 1U), (uint8_t)(angle_q6 >> 7U),
    (uint8_t)distance_q2, (uint8_t)(distance_q2 >> 8U)
  };
  Feed(encoded, sizeof(encoded));
}

static uint32_t LiveToScan(void)
{
  LidarProbe_SetSession(0x12345678U);
  assert(LidarProbe_Live(now_ms));
  ProcessAt(now_ms + 100U);
  ExpectLastCommand(COMMAND_INFO);
  FeedInfo(0x40U);
  PumpToCommand(COMMAND_HEALTH);
  FeedHealth(0U);
  PumpToCommand(COMMAND_SCAN);
  uint32_t started = commands[command_count - 1U].at_ms;
  FeedScanDescriptor();
  ProcessAt(now_ms + 1U);
  Drain();
  transcript_length = 0U; transcript[0] = '\0';
  return started;
}

static void CompleteSmallRevolution(uint16_t first, uint16_t second)
{
  FeedNode(true, 0U, first);
  FeedNode(false, 64U, first / 2U); /* Same sector: nearest return wins. */
  FeedNode(false, 64U, 0U); /* No-return must not erase a usable reading. */
  FeedNode(false, 30U * 64U, second);
  FeedNode(true, 0U, first + 1U);
  ConsumeInput();
}

static const char *AssertStreamLine(const char *line, unsigned part,
                                   uint32_t expected_boot, uint32_t expected_sequence)
{
  unsigned long boot, probe, sequence, time;
  unsigned index, parts, start, count;
  int header = 0;
  assert(sscanf(line, "@L1,%lu,%lu,%lu,%lu,%u,%u,%u,%u,%n",
      &boot, &probe, &sequence, &time, &index, &parts, &start, &count, &header) == 8);
  assert(boot == expected_boot && probe == probe_sequence && sequence == expected_sequence);
  assert(time == stream_time && index == part && parts == 3U && start == part * 60U && count == 60U);
  assert(header > 0);
  const char *payload = line + header;
  for (unsigned offset = 0; offset < 240U; ++offset) {
    assert((payload[offset] >= '0' && payload[offset] <= '9') || (payload[offset] >= 'A' && payload[offset] <= 'F'));
  }
  assert(payload[240] == '*');
  unsigned crc = 0;
  assert(sscanf(payload + 241U, "%4X", &crc) == 1);
  assert(crc == AcTelemetry_Crc16(line + 1U, (size_t)(payload + 240U - line - 1U)));
  assert(payload[245] == '\n' && payload[246] == '\0');
  assert(strlen(line) <= 330U);
  return payload;
}

static void LivePublishesClosedRevolutionsWithCrc(void)
{
  Reset();
  (void)LiveToScan();
  char line[448];
  FeedNode(false, 0U, 9000U); ConsumeInput();
  assert(LidarProbe_PeekLine(line, sizeof(line)) == 0U); /* Initial partial turn is ignored. */
  FeedNode(true, 0U, 4000U); ConsumeInput();
  assert(LidarProbe_PeekLine(line, sizeof(line)) == 0U);
  FeedNode(false, 64U, 2000U);
  FeedNode(false, 64U, 0U);
  FeedNode(false, 30U * 64U, 8000U);
  FeedNode(true, 0U, 6000U); ConsumeInput();
  assert(AcTelemetry_Crc16("123456789", 9U) == 0x29b1U);
  assert(stream_frames == 1U && stream_sequence == 1U);
  for (unsigned part = 0; part < 3U; ++part) {
    size_t length = LidarProbe_PeekLine(line, sizeof(line));
    assert(length != 0U);
    const char *payload = AssertStreamLine(line, part, 0x12345678U, 1U);
    if (part == 0U) {
      assert(strncmp(payload, "07D0", 4U) == 0);
      assert(strncmp(payload + 15U * 4U, "1F40", 4U) == 0);
      assert(strncmp(payload + 16U * 4U, "0000", 4U) == 0);
    } else {
      for (unsigned index = 0; index < 240U; ++index) { assert(payload[index] == '0'); }
    }
    LidarProbe_LineSent();
  }
  assert(LidarProbe_PeekLine(line, sizeof(line)) == 0U);
}

static void LivePartsRemainImmutableAndBounded(void)
{
  Reset();
  (void)LiveToScan();
  CompleteSmallRevolution(4000U, 8000U);
  char line[448], again[448], small[10];
  assert(LidarProbe_PeekLine(line, sizeof(line)) != 0U);
  assert(LidarProbe_PeekLine(small, sizeof(small)) == 0U);
  LidarProbe_LineSent(); /* A failed peek cannot consume any part. */
  assert(stream_part == 0U);
  assert(LidarProbe_PeekLine(again, sizeof(again)) != 0U && strcmp(line, again) == 0);
  LidarProbe_LineSent();
  uint32_t frozen_time = stream_time;
  ProcessAt(frozen_time + 200U);
  CompleteSmallRevolution(12000U, 16000U);
  assert(stream_sequence == 1U && stream_time == frozen_time && stream_dropped != 0U);
  for (unsigned part = 1U; part < 3U; ++part) {
    assert(LidarProbe_PeekLine(line, sizeof(line)) != 0U);
    (void)AssertStreamLine(line, part, 0x12345678U, 1U);
    LidarProbe_LineSent();
  }
  ProcessAt(frozen_time + 399U);
  CompleteSmallRevolution(16000U, 20000U);
  assert(stream_sequence == 2U && stream_time - frozen_time >= 200U);
  uint32_t new_time = stream_time;
  ProcessAt(new_time + 399U);
  assert(LidarProbe_PeekLine(line, sizeof(line)) != 0U);
  ProcessAt(new_time + 400U);
  assert(LidarProbe_PeekLine(line, sizeof(line)) == 0U && !stream_pending);
}

static void LivePublicationRateAndSessionInvalidation(void)
{
  Reset();
  assert(!LidarProbe_Live(now_ms));
  assert(command_count == 0U);
  (void)LiveToScan();
  CompleteSmallRevolution(4000U, 8000U);
  uint32_t first_time = stream_time;
  Drain();
  ProcessAt(first_time + 100U);
  CompleteSmallRevolution(8000U, 12000U);
  assert(stream_sequence == 1U); /* No more than five snapshots per second. */
  ProcessAt(first_time + 199U);
  FeedNode(true, 0U, 8000U); ProcessAt(now_ms);
  assert(stream_sequence == 1U);
  ProcessAt(first_time + 200U);
  FeedNode(true, 0U, 12000U); ProcessAt(now_ms);
  assert(stream_sequence == 2U);
  char line[448];
  assert(LidarProbe_PeekLine(line, sizeof(line)) != 0U);
  LidarProbe_SetSession(9U);
  LidarProbe_LineSent();
  assert(!stream_pending && stream_sequence == 0U);
  assert(LidarProbe_PeekLine(line, sizeof(line)) == 0U);
  CompleteSmallRevolution(2000U, 3000U);
  assert(LidarProbe_PeekLine(line, sizeof(line)) != 0U);
  (void)AssertStreamLine(line, 0U, 9U, 1U);
  LidarProbe_Stop(now_ms);
  LidarProbe_LineSent();
  assert(!stream_pending);
  FinishStop();
  assert(!LidarProbe_Busy());
  assert(LidarProbe_Live(now_ms));
  assert(probe_sequence == 2U && stream_sequence == 0U && !stream_pending);
}

static void LiveStopsAtSixtySecondsAcrossClockWrap(void)
{
  for (unsigned wrap = 0U; wrap < 2U; ++wrap) {
    Reset();
    if (wrap) { now_ms = UINT32_MAX - 1000U; }
    uint32_t started = LiveToScan();
    ProcessAt(started + 5000U);
    assert(CountCommand(COMMAND_STOP) == 1U && LidarProbe_Busy());
    ProcessAt(started + 59999U);
    assert(CountCommand(COMMAND_STOP) == 1U && LidarProbe_Busy());
    ProcessAt(started + 60000U);
    assert(CountCommand(COMMAND_STOP) == 2U);
    ExpectLastCommand(COMMAND_STOP);
    FinishStop();
    assert(strstr(transcript, "reason=scan_complete"));
  }
  Reset();
  probe_sequence = UINT32_MAX;
  (void)LiveToScan();
  assert(probe_sequence == 1U);
}

int main(void)
{
  CaptureStopsAtFiveSeconds();
  ExplicitStopAtEveryStage();
  WrongModelAndHealthBlockScan();
  ReplyTimeoutsAlwaysStop();
  MalformedDescriptorStops();
  TransportLossStops();
  PeekDoesNotConsume();
  StoredRevolutionHasABoundedCapacity();
  ContinuousBytesCannotDelayStop();
  ClockWrapDoesNotExtendScan();
  FailedCommandsStillAttemptFinalStop();
  StartupAttemptsStopBeforeAnyProbe();
  CheckOnlyQueriesIdentityAndHealth();
  CheckTimeoutsNeverStartScan();
  CancelledCheckCannotReportSuccess();
  CheckRejectsTransportFailureAfterHealth();
  LivePublishesClosedRevolutionsWithCrc();
  LivePartsRemainImmutableAndBounded();
  LivePublicationRateAndSessionInvalidation();
  LiveStopsAtSixtySecondsAcrossClockWrap();
  puts("lidar_probe_test: PASS");
  return 0;
}
