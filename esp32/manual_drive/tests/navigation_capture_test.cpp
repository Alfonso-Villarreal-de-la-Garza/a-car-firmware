#include "../NavigationCapture.h"
#include <assert.h>
#include <stdio.h>

static AcNavigationPose Pose(uint32_t sequence = 1, uint32_t boot = 100, uint32_t frame = 1) {
  AcNavigationPose pose = {};
  pose.boot_id = boot; pose.frame_seq = frame; pose.seq = sequence; pose.time_ms = 1000 + sequence;
  pose.valid = 1; pose.x_mm = 1234; pose.y_mm = -567; pose.heading_mdeg = 90000;
  pose.wheel_diameter_um = 68000; pose.track_um = 200000;
  return pose;
}

static void EdgeAndFrozenPose() {
  NavigationCapture capture;
  capture.SetSession(77);
  capture.ObserveStmStatus(1001, 10);
  assert(capture.AcceptPose(Pose(), 10));
  AcNavigationCapture event = {};
  assert(!capture.Input(true, true, true, 20, &event)); // Held at connect is not a press.
  assert(!capture.Input(false, true, true, 21, &event));
  assert(capture.Input(true, true, true, 22, &event));
  assert(event.accepted && event.reason == AC_NAV_CAPTURE_OK && event.session == 77 && event.seq == 1);
  assert(event.pressed_ms == 22 && event.pose_age_ms == 12);
  assert(event.boot_id == 100 && event.frame_seq == 1 && event.pose_seq == 1 && event.pose_ms == 1001);
  assert(event.x_mm == 1234 && event.y_mm == -567 && event.heading_mdeg == 90000);
  for (uint32_t now = 23; now < 100; ++now) assert(!capture.Input(true, true, true, now, &event));
  AcNavigationPose next = Pose(2); next.x_mm = 9999;
  assert(capture.AcceptPose(next, 100));
  const NavigationCaptureSnapshot snapshot = capture.Snapshot();
  assert(snapshot.events[0].x_mm == 1234 && snapshot.pose.x_mm == 9999);
  assert(snapshot.event_count == 1 && snapshot.dropped == 0);
  assert(!capture.Input(false, true, true, 101, &event));
  assert(capture.Input(true, true, true, 102, &event) && event.seq == 2 && event.x_mm == 9999);
}

static void MissingStaleAndInvalidNeverInventZeroPoints() {
  NavigationCapture capture; capture.SetSession(8);
  capture.ObserveStmStatus(0, 0);
  AcNavigationCapture event = {};
  capture.Input(false, true, true, 0, nullptr);
  assert(capture.Input(true, true, true, 1, &event));
  assert(!event.accepted && event.reason == AC_NAV_CAPTURE_NO_POSE && event.pose_age_ms == UINT32_MAX);
  assert(event.x_mm == 0 && event.y_mm == 0 && event.boot_id == 0 && event.frame_seq == 0);
  capture.ObserveStmStatus(1001, 10);
  assert(capture.AcceptPose(Pose(), 10));
  capture.Input(false, true, true, 11, nullptr);
  assert(capture.Input(true, true, true, 160, &event) && event.accepted && event.pose_age_ms == 150);
  capture.Input(false, true, true, 161, nullptr);
  assert(capture.Input(true, true, true, 162, &event) && !event.accepted && event.reason == AC_NAV_CAPTURE_STALE);
  assert(event.x_mm == 0 && event.y_mm == 0 && event.heading_mdeg == 0);
  AcNavigationPose invalid = Pose(2); invalid.valid = 0; invalid.time_ms = 1200;
  invalid.x_mm = invalid.y_mm = invalid.heading_mdeg = 0;
  capture.ObserveStmStatus(1200, 200);
  assert(capture.AcceptPose(invalid, 200));
  capture.Input(false, true, true, 201, nullptr);
  assert(capture.Input(true, true, true, 202, &event) && !event.accepted && event.reason == AC_NAV_CAPTURE_INVALID);
  assert(AcNavigation_ValidCapture(&event));
}

static void ReplayAndFramesDoNotRenewFreshnessOrConsent() {
  NavigationCapture capture; capture.SetSession(9);
  assert(capture.AcceptPose(Pose(10), 0));
  capture.ObserveStmStatus(1010, 0);
  assert(!capture.AcceptPose(Pose(10), 100));
  assert(!capture.AcceptPose(Pose(9), 100));
  capture.Input(false, true, true, 150, nullptr);
  AcNavigationCapture event = {};
  assert(capture.Input(true, true, true, 151, &event) && event.reason == AC_NAV_CAPTURE_STALE);
  capture.Input(false, true, true, 152, nullptr);
  AcNavigationPose next_frame = Pose(1, 100, 2); next_frame.time_ms = 1160;
  assert(capture.AcceptPose(next_frame, 160));
  capture.ObserveStmStatus(1160, 160);
  assert(!capture.Input(true, true, true, 161, &event)); // New origin invalidates held consent.
  assert(!capture.AcceptPose(Pose(11, 100, 1), 162)); // Retired frame cannot return.
  capture.Input(false, true, true, 163, nullptr);
  assert(capture.Input(true, true, true, 164, &event) && event.frame_seq == 2);
  capture.Invalidate();
  assert(!capture.Snapshot().have_pose && capture.Snapshot().event_count == 2);
  assert(!capture.AcceptPose(Pose(1, 100, 2), 165));
  next_frame.seq = 2; next_frame.time_ms = 1166;
  assert(capture.AcceptPose(next_frame, 166));
  assert(!capture.Input(true, true, true, 167, &event));
}

static void UnsafeLinksAndResetNeedAnotherRelease() {
  NavigationCapture capture; capture.SetSession(4); capture.AcceptPose(Pose(), 0);
  capture.ObserveStmStatus(1001, 0);
  AcNavigationCapture event = {};
  capture.Input(false, true, true, 1, nullptr);
  assert(!capture.Input(true, false, true, 2, &event));
  assert(!capture.Input(true, true, true, 3, &event));
  capture.Input(false, true, true, 4, nullptr);
  assert(capture.Input(true, true, false, 5, &event) && !event.accepted && event.reason == AC_NAV_CAPTURE_INVALID);
  assert(!capture.Input(true, true, true, 6, &event));
  capture.Input(false, true, true, 7, nullptr);
  assert(capture.Input(true, true, true, 8, &event) && event.accepted);
  capture.SetSession(5); capture.AcceptPose(Pose(), 9);
  capture.ObserveStmStatus(1001, 9);
  assert(capture.Snapshot().event_count == 0);
  assert(!capture.Input(true, true, true, 10, &event));
  capture.Input(false, true, true, 11, nullptr);
  assert(capture.Input(true, true, true, 12, &event) && event.seq == 1 && event.session == 5);
}

static void RingWrapAndTimerWrap() {
  NavigationCapture capture; capture.SetSession(1);
  capture.AcceptPose(Pose(UINT32_MAX), UINT32_MAX - 50U);
  assert(capture.AcceptPose(Pose(0), UINT32_MAX - 40U));
  capture.ObserveStmStatus(1000, UINT32_MAX - 40U);
  AcNavigationCapture event = {};
  capture.Input(false, true, true, 0, nullptr);
  assert(capture.Input(true, true, true, 20, &event) && event.accepted && event.pose_age_ms == 61);
  for (uint32_t i = 1; i <= 12; ++i) {
    capture.Input(false, true, true, 20 + 2 * i, nullptr);
    assert(capture.Input(true, true, true, 21 + 2 * i, &event));
  }
  const NavigationCaptureSnapshot snapshot = capture.Snapshot();
  assert(snapshot.event_count == 8 && snapshot.dropped == 5);
  assert(snapshot.events[0].seq == 6 && snapshot.events[7].seq == 13);
  for (unsigned i = 0; i < snapshot.event_count; ++i) assert(AcNavigation_ValidCapture(&snapshot.events[i]));
}

static void WireBudgetAndMalformedInput() {
  NavigationCapture capture; capture.SetSession(UINT32_MAX);
  AcNavigationPose pose = Pose(UINT32_MAX, UINT32_MAX, UINT32_MAX);
  pose.time_ms = UINT32_MAX; pose.x_mm = -1000000000; pose.y_mm = -1000000000;
  pose.heading_mdeg = -180000; pose.wheel_diameter_um = 1000000; pose.track_um = 3000000;
  assert(capture.AcceptPose(pose, 100));
  capture.ObserveStmStatus(UINT32_MAX, 100);
  char wire[AC_NAVIGATION_FRAME_BYTES];
  size_t pose_length = AcNavigation_FormatPose(wire, sizeof(wire), &pose);
  assert(pose_length > 0 && pose_length < sizeof(wire));
  AcNavigationCapture event = {};
  capture.Input(false, true, true, 101, nullptr);
  assert(capture.Input(true, true, true, 102, &event));
  size_t capture_length = AcNavigation_FormatCapture(wire, sizeof(wire), &event);
  assert(capture_length > 0 && capture_length < sizeof(wire));
  // Count frame capacities rather than average packet sizes, including quotes,
  // commas and keys. The server's fixed4096 includes the existing1919 schema.
  assert(1919U + (ACAR_NAV_CAPTURE_HISTORY + 1U) * AC_NAVIGATION_FRAME_BYTES + 128U < 4096U);
  AcNavigationPose broken = pose; broken.valid = 2;
  assert(!capture.AcceptPose(broken, 120));
  broken = pose; broken.wheel_diameter_um = 1;
  assert(!capture.AcceptPose(broken, 121));
  broken = Pose(1, UINT32_MAX, UINT32_MAX - 1U);
  assert(!capture.AcceptPose(broken, 122)); // Never return to an older origin.
  assert(capture.Snapshot().pose_received_ms == 100);
}

static void SourceTimestampAndStatusFreshness() {
  NavigationCapture capture; capture.SetSession(20);
  capture.ObserveStmStatus(5000, 100);
  AcNavigationPose pose = Pose(); pose.time_ms = 4800;
  assert(!capture.AcceptPose(pose, 100)); // Old UART backlog does not become fresh on receipt.
  assert(!capture.Snapshot().have_pose);
  pose.seq = 2; pose.time_ms = 4950;
  assert(capture.AcceptPose(pose, 100));
  assert(NavigationCapture_PoseAge(capture.Snapshot(), 150) == 100);
  capture.ObserveStmStatus(5100, 200);
  assert(NavigationCapture_PoseAge(capture.Snapshot(), 201) == 151);
  AcNavigationCapture event = {};
  capture.Input(false, true, true, 200, nullptr);
  assert(capture.Input(true, true, true, 201, &event) && event.reason == AC_NAV_CAPTURE_STALE);
  pose.seq = 3; pose.time_ms = 5160;
  assert(capture.AcceptPose(pose, 202)); // P1 can precede the next S1 due to report ordering.
  capture.Input(false, true, true, 203, nullptr);
  assert(capture.Input(true, true, true, 204, &event) && event.accepted && event.pose_age_ms == 2);
  capture.Input(false, true, true, 500, nullptr);
  assert(capture.Input(true, true, true, 501, &event) && event.reason == AC_NAV_CAPTURE_INVALID);
  capture.SetSession(21);
  pose = Pose(); pose.time_ms = UINT32_MAX - 20U;
  capture.ObserveStmStatus(UINT32_MAX - 10U, 0);
  assert(capture.AcceptPose(pose, 0));
  assert(NavigationCapture_PoseAge(capture.Snapshot(), 15) == 25);
}

static void RebootBacklogCannotLookFresh() {
  NavigationCapture capture; capture.SetSession(30);
  AcNavigationPose old = Pose(100, 100, 1); old.time_ms = 60000;
  capture.ObserveStmStatus(60000, 0);
  assert(capture.AcceptPose(old, 0));
  capture.Invalidate();
  capture.ObserveStmStatus(100, 1000);
  old.seq = 101; old.time_ms = 60010;
  assert(!capture.AcceptPose(old, 1001));
  assert(!capture.Snapshot().have_pose);
  AcNavigationPose current = Pose(1, 200, 1); current.time_ms = 110;
  assert(capture.AcceptPose(current, 1002)); // Normal P1 sample slightly ahead of S1.
  AcNavigationCapture event = {};
  capture.Input(false, true, true, 1003, nullptr);
  assert(capture.Input(true, true, true, 1004, &event) && event.accepted && event.boot_id == 200);
  current.seq = 2; current.time_ms = 255;
  assert(capture.AcceptPose(current, 1005)); // Exactly +150 ms is permitted.
  current.seq = 3; current.time_ms = 257;
  assert(!capture.AcceptPose(current, 1006)); // +151 ms cannot be a current sample.
  capture.ObserveStmStatus(UINT32_MAX - 10U, 1100);
  current.seq = 3; current.time_ms = 4U;
  assert(capture.AcceptPose(current, 1101)); // Positive lead across uptime wrap.
}

int main() {
  EdgeAndFrozenPose(); MissingStaleAndInvalidNeverInventZeroPoints();
  ReplayAndFramesDoNotRenewFreshnessOrConsent(); UnsafeLinksAndResetNeedAnotherRelease();
  RingWrapAndTimerWrap(); WireBudgetAndMalformedInput(); SourceTimestampAndStatusFreshness();
  RebootBacklogCannotLookFresh();
  puts("navigation capture tests passed");
}
