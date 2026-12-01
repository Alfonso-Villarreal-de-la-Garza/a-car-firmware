/* Reuse the real probe's transport fakes and generic stop/error regressions;
 * this executable exercises only the new L2 profile's stream expectations. */
#define ACAR_LIDAR_TIMED_STREAM
#define ACAR_LIDAR_C1
#define ACAR_AUTONOMY
#define ACAR_BMI088
#define ACAR_MANUAL_DRIVE
#define main LegacyLidarProbeMain
#include "lidar_probe_test.c"
#undef main

static const char *AssertTimedLine(const char *line, unsigned part,
    uint32_t expected_boot, uint32_t expected_sequence, uint32_t expected_time,
    uint32_t expected_duration)
{
  unsigned long boot, probe, sequence, time, duration;
  unsigned index, parts, start, count;
  int header = 0;
  assert(sscanf(line, "@L2,%lu,%lu,%lu,%lu,%lu,%u,%u,%u,%u,%n",
      &boot, &probe, &sequence, &time, &duration, &index, &parts, &start, &count, &header) == 9);
  assert(boot == expected_boot && probe == probe_sequence && sequence == expected_sequence);
  assert(time == expected_time && duration == expected_duration);
  assert(duration >= 1U && duration <= 1000U);
  assert(index == part && parts == 3U && start == part * 60U && count == 60U);
  assert(header > 0);
  const char *payload = line + header;
  for (unsigned offset = 0U; offset < 240U; ++offset)
    assert((payload[offset] >= '0' && payload[offset] <= '9') ||
           (payload[offset] >= 'A' && payload[offset] <= 'F'));
  assert(payload[240] == '*');
  unsigned crc = 0U;
  assert(sscanf(payload + 241U, "%4X", &crc) == 1);
  assert(crc == AcTelemetry_Crc16(line + 1U, (size_t)(payload + 240U - line - 1U)));
  assert(payload[245] == '\n' && payload[246] == '\0');
  assert(strlen(line) <= 350U);
  return payload;
}

static void TimedProcessAt(uint32_t time)
{
  /* The foreground normally polls continuously between sensor boundaries.
   * Deliberate scheduling gaps use raw ProcessAt in the fault test below. */
  while (time - now_ms > 10U) { ProcessAt(now_ms + 10U); }
  ProcessAt(time);
}

static void BoundaryAt(uint32_t time, uint16_t distance)
{
  while (time - now_ms > 10U) { ProcessAt(now_ms + 10U); }
  FeedNode(true, 0U, distance);
  ProcessAt(time);
}

static void TimedMidpointAndCompleteRevolutionOnly(void)
{
  Reset();
  (void)LiveToScan();
  const uint32_t first = now_ms + 10U;
  char line[448];
  FeedNode(false, 0U, 9000U); TimedProcessAt(first - 1U);
  assert(LidarProbe_PeekLine(line, sizeof(line)) == 0U);
  BoundaryAt(first, 4000U);
  assert(LidarProbe_PeekLine(line, sizeof(line)) == 0U);
  FeedNode(false, 64U, 2000U);
  FeedNode(false, 30U * 64U, 8000U);
  TimedProcessAt(first + 30U);
  BoundaryAt(first + 101U, 6000U);
  assert(stream_frames == 1U && stream_sequence == 1U);
  assert(stream_time == first + 50U && stream_duration_ms == 101U);
  assert(stream_published_ms == first + 101U);
  for (unsigned part = 0U; part < 3U; ++part) {
    assert(LidarProbe_PeekLine(line, sizeof(line)) != 0U);
    const char *payload = AssertTimedLine(line, part, 0x12345678U, 1U, first + 50U, 101U);
    if (part == 0U) {
      assert(strncmp(payload, "07D0", 4U) == 0);
      assert(strncmp(payload + 15U * 4U, "1F40", 4U) == 0);
    }
    LidarProbe_LineSent();
  }
  assert(!stream_pending);
}

static void TimedPartsAndPublicationExpiryAreIndependentOfAcquisitionMidpoint(void)
{
  Reset();
  (void)LiveToScan();
  uint32_t first = now_ms + 5U;
  BoundaryAt(first, 4000U);
  BoundaryAt(first + 1000U, 8000U);
  const uint32_t published = first + 1000U;
  const uint32_t midpoint = first + 500U;
  char line[448], original[448], small[10];
  /* A slow but allowed revolution's midpoint is already 500 ms old. It
   * still receives its full bounded 400-ms UART publication residence. */
  assert(LidarProbe_PeekLine(line, sizeof(line)) != 0U);
  assert(LidarProbe_PeekLine(small, sizeof(small)) == 0U);
  LidarProbe_LineSent();
  assert(stream_part == 0U);
  assert(LidarProbe_PeekLine(original, sizeof(original)) != 0U);
  assert(strcmp(line, original) == 0);
  LidarProbe_LineSent();
  BoundaryAt(published + 210U, 12000U);
  assert(stream_sequence == 1U && stream_duration_ms == 1000U && stream_time == midpoint);
  assert(stream_dropped == 1U);
  for (unsigned part = 1U; part < 3U; ++part) {
    assert(LidarProbe_PeekLine(line, sizeof(line)) != 0U);
    (void)AssertTimedLine(line, part, 0x12345678U, 1U, midpoint, 1000U);
    LidarProbe_LineSent();
  }
  BoundaryAt(published + 399U, 16000U);
  assert(stream_sequence == 2U && stream_duration_ms == 189U);
  assert(stream_published_ms == published + 399U);
  uint32_t second_published = stream_published_ms;
  TimedProcessAt(second_published + 399U);
  assert(LidarProbe_PeekLine(line, sizeof(line)) != 0U);
  TimedProcessAt(second_published + 400U);
  assert(LidarProbe_PeekLine(line, sizeof(line)) == 0U && !stream_pending);
}

static void TimedDurationBoundsAndClockWrap(void)
{
  const uint32_t durations[] = {0U, 1U, 1000U, 1001U};
  for (unsigned i = 0U; i < 4U; ++i) {
    Reset(); (void)LiveToScan();
    const uint32_t first = now_ms + 10U;
    BoundaryAt(first, 4000U);
    BoundaryAt(first + durations[i], 8000U);
    const bool valid = durations[i] >= 1U && durations[i] <= 1000U;
    assert(stream_frames == (valid ? 1U : 0U));
    assert(stream_dropped == (valid ? 0U : 1U));
  }
  Reset();
  now_ms = UINT32_MAX - 1000U;
  (void)LiveToScan();
  stream_sequence = UINT32_MAX;
  const uint32_t first = UINT32_MAX - 39U;
  BoundaryAt(first, 4000U);
  BoundaryAt(first + 100U, 8000U);
  assert(stream_sequence == 1U && stream_duration_ms == 100U);
  assert(stream_time == 10U && stream_published_ms == 60U);
  char line[448];
  assert(LidarProbe_PeekLine(line, sizeof(line)) != 0U);
  (void)AssertTimedLine(line, 0U, 0x12345678U, 1U, 10U, 100U);
}

static void TimedTransportLossAndSessionChangeNeverPublishCachedParts(void)
{
  Reset(); (void)LiveToScan();
  const uint32_t first = now_ms + 10U;
  BoundaryAt(first, 4000U); BoundaryAt(first + 100U, 8000U);
  char line[448];
  assert(LidarProbe_PeekLine(line, sizeof(line)) != 0U);
  LidarProbe_SetSession(9U);
  LidarProbe_LineSent();
  assert(!stream_pending && !revolution_started && stream_sequence == 0U);
  assert(LidarProbe_PeekLine(line, sizeof(line)) == 0U);
  BoundaryAt(first + 200U, 10000U); BoundaryAt(first + 300U, 12000U);
  assert(LidarProbe_PeekLine(line, sizeof(line)) != 0U);
  (void)AssertTimedLine(line, 0U, 9U, 1U, first + 250U, 100U);
  ++uart_stats.error_count;
  ProcessAt(first + 301U);
  assert(!stream_pending && CountCommand(COMMAND_STOP) == 2U);
  assert(LidarProbe_PeekLine(line, sizeof(line)) == 0U);
  FinishStop();
  assert(strstr(transcript, "reason=uart_rx_error"));
}

static void TimedBacklogAndSchedulingGapsRequireFreshBoundaries(void)
{
  for (unsigned backlog_case = 0U; backlog_case < 2U; ++backlog_case) {
    Reset(); (void)LiveToScan();
    uint32_t first = now_ms + 10U;
    BoundaryAt(first, 4000U);
    if (backlog_case) {
      /* More than one read batch, including multiple compressed S markers. */
      for (unsigned i = 0U; i < 120U; ++i) FeedNode(i % 20U == 0U, 0U, 8000U);
      ProcessAt(first + 1U);
      assert(timing_blocked && !stream_pending);
      ProcessAt(first + 2U);
    } else {
      FeedNode(true, 0U, 8000U);
      FeedNode(true, 0U, 12000U);
      ProcessAt(first + 21U);
    }
    assert(!timing_blocked && !revolution_started && stream_frames == 0U);
    assert(timing_invalidations == 1U && stream_dropped == 1U);
    assert(LidarProbe_Busy() && CountCommand(COMMAND_STOP) == 1U);
    /* No-return/partial-tail points alone cannot start a timed revolution. */
    FeedNode(false, 0U, 16000U); TimedProcessAt(now_ms + 1U);
    assert(!stream_pending);
    uint32_t recovered = now_ms + 5U;
    BoundaryAt(recovered, 4000U);
    assert(!stream_pending);
    BoundaryAt(recovered + 100U, 8000U);
    char line[448];
    assert(LidarProbe_PeekLine(line, sizeof(line)) != 0U);
    (void)AssertTimedLine(line, 0U, 0x12345678U, 1U, recovered + 50U, 100U);
    LidarProbe_RequestStatus(); Drain();
    assert(strstr(transcript, "event=timing_status invalidated=1 gap_limit_ms=20 backlog_limit_bytes=512 blocked=0"));
  }
}

static void TimedParserResynchronizationDropsTheOpenRevolution(void)
{
  Reset(); (void)LiveToScan();
  uint32_t first = now_ms + 10U;
  BoundaryAt(first, 4000U);
  const uint8_t damaged[] = {0U, 0U, 0U, 0U, 0U};
  Feed(damaged, sizeof(damaged)); ProcessAt(first + 1U);
  assert(!revolution_started && !stream_pending && stream_dropped == 1U);
  BoundaryAt(first + 100U, 8000U);
  assert(!stream_pending); /* First valid marker only starts a new interval. */
  BoundaryAt(first + 200U, 12000U);
  char line[448];
  assert(LidarProbe_PeekLine(line, sizeof(line)) != 0U);
  (void)AssertTimedLine(line, 0U, 0x12345678U, 1U, first + 150U, 100U);
}

static void IndependentRadioSnapshotAndLeasedStop(void)
{
  Reset();(void)LiveToScan();
  uint32_t first=now_ms+10U;
  BoundaryAt(first,4000U);BoundaryAt(first+100U,8000U);
  AcLidarCloud cloud;
  assert(LidarProbe_CopyCloud(&cloud));
  assert(cloud.boot_id==0x12345678U && cloud.probe==probe_sequence && cloud.seq!=0U);
  assert(cloud.time_ms==first+50U && cloud.duration_ms==100U && cloud.bins[0]==4000U);
  uint32_t prior=cloud.seq;
  BoundaryAt(first+200U,12000U);
  assert(LidarProbe_CopyCloud(&cloud) && cloud.seq!=prior && cloud.time_ms==first+150U);
  LidarProbe_Stop(now_ms);assert(!LidarProbe_CopyCloud(&cloud));FinishStop();

  Reset();LidarProbe_SetSession(7U);assert(LidarProbe_RemoteLive(now_ms));
  assert(remote_mode);
  ProcessAt(now_ms+100U);FeedInfo(0x40U);PumpToCommand(COMMAND_HEALTH);
  FeedHealth(0U);PumpToCommand(COMMAND_SCAN);FeedScanDescriptor();ProcessAt(now_ms+1U);
  AcLidarStatus status;LidarProbe_RadioStatus(&status,now_ms,91U);
  assert((status.flags&15U)==15U && status.token==91U && status.boot_id==7U);
  /* The caller owns the independent renewable lease; the old USB limit is
   * intentionally bypassed only in leased mode. UART faults still stop it. */
  scan_since=now_ms-60001U;last_rx_ms=now_ms;
  ProcessAt(now_ms+1U);assert(state==SCAN_DATA);
  ++uart_stats.error_count;ProcessAt(now_ms+1U);assert(state==FINAL_STOP);
  FinishStop();
  LidarProbe_RadioStatus(&status,now_ms,0U);assert(!(status.flags&14U));
}

int main(void)
{
  /* These are the unchanged FSM safety regressions under the new profile. */
  CaptureStopsAtFiveSeconds(); ExplicitStopAtEveryStage(); WrongModelAndHealthBlockScan();
  ReplyTimeoutsAlwaysStop(); MalformedDescriptorStops(); TransportLossStops();
  PeekDoesNotConsume(); StoredRevolutionHasABoundedCapacity(); ContinuousBytesCannotDelayStop();
  ClockWrapDoesNotExtendScan(); FailedCommandsStillAttemptFinalStop();
  StartupAttemptsStopBeforeAnyProbe(); CheckOnlyQueriesIdentityAndHealth();
  CheckTimeoutsNeverStartScan(); CancelledCheckCannotReportSuccess();
  CheckRejectsTransportFailureAfterHealth(); LiveStopsAtSixtySecondsAcrossClockWrap();
  TimedMidpointAndCompleteRevolutionOnly();
  TimedPartsAndPublicationExpiryAreIndependentOfAcquisitionMidpoint();
  TimedDurationBoundsAndClockWrap();
  TimedTransportLossAndSessionChangeNeverPublishCachedParts();
  TimedBacklogAndSchedulingGapsRequireFreshBoundaries();
  TimedParserResynchronizationDropsTheOpenRevolution();
  IndependentRadioSnapshotAndLeasedStop();
  puts("lidar_timed_probe_test: PASS");
  return 0;
}
