#ifndef ACAR_NAVIGATION_CAPTURE_H
#define ACAR_NAVIGATION_CAPTURE_H

#include <AcNavigationProtocol.h>
#include <stdint.h>

static const unsigned ACAR_NAV_CAPTURE_HISTORY = 8;
static const uint32_t ACAR_NAV_CAPTURE_MAX_AGE_MS = 150;

struct NavigationCaptureSnapshot {
  AcNavigationPose pose = {};
  uint32_t pose_received_ms = 0;
  bool have_pose = false;
  uint32_t status_uptime_ms = 0, status_received_ms = 0;
  bool have_status = false;
  AcNavigationCapture events[ACAR_NAV_CAPTURE_HISTORY] = {};
  uint8_t event_count = 0;
  uint32_t dropped = 0;
};

static inline uint32_t NavigationCapture_PoseAge(const NavigationCaptureSnapshot &snapshot, uint32_t now) {
  if (!snapshot.have_pose) { return UINT32_MAX; }
  uint32_t age = now - snapshot.pose_received_ms;
  if (snapshot.have_status) {
    uint32_t estimated_uptime = snapshot.status_uptime_ms + (now - snapshot.status_received_ms);
    int32_t lag = (int32_t)(estimated_uptime - snapshot.pose.time_ms);
    if (lag > 0 && (uint32_t)lag > age) { age = (uint32_t)lag; }
  }
  return age;
}

// Observational Xbox X handling. This class cannot arm or command an actuator.
// A frame/sequence is accepted once; duplicates never extend pose freshness.
class NavigationCapture {
 public:
  void SetSession(uint32_t session) {
    *this = NavigationCapture();
    session_ = session;
  }

  void ResetInput() { released_ = false; last_pressed_ = false; }

  void Invalidate() {
    have_pose_ = false;
    have_status_ = false;
    ResetInput();
    // Keep sequence/frame replay protection and the frozen event history.
  }

  // Caller supplies only fresh, CRC-valid, current-session, advancing ACKs.
  void ObserveStmStatus(uint32_t uptime_ms, uint32_t now) {
    status_uptime_ms_ = uptime_ms; status_received_ms_ = now; have_status_ = true;
  }

  bool AcceptPose(const AcNavigationPose &pose, uint32_t now) {
    if (!AcNavigation_ValidPose(&pose)) { return false; }
    if (have_status_ && now - status_received_ms_ <= 300U) {
      uint32_t estimated_uptime = status_uptime_ms_ + (now - status_received_ms_);
      int32_t source_lag = (int32_t)(estimated_uptime - pose.time_ms);
      // The report puts S1 before P1, so one sampling tick ahead is normal.
      // A far-future old-boot P1 after reset must not look freshly received.
      if (source_lag > (int32_t)ACAR_NAV_CAPTURE_MAX_AGE_MS ||
          source_lag < -(int32_t)ACAR_NAV_CAPTURE_MAX_AGE_MS) { return false; }
    }
    bool same_frame = have_version_ && pose.boot_id == last_boot_ && pose.frame_seq == last_frame_;
    if (same_frame && !Newer(pose.seq, last_sequence_)) { return false; }
    if (!same_frame && have_version_) {
      if (pose.boot_id == last_boot_ && !Newer(pose.frame_seq, last_frame_)) { return false; }
      for (unsigned index = 0; index < retired_count_; ++index) {
        if (pose.boot_id == retired_[index].boot && pose.frame_seq == retired_[index].frame) { return false; }
      }
      retired_[retired_next_].boot = last_boot_;
      retired_[retired_next_].frame = last_frame_;
      retired_next_ = (retired_next_ + 1U) % 4U;
      if (retired_count_ < 4U) { ++retired_count_; }
      ResetInput();
    }
    pose_ = pose;
    pose_received_ms_ = now;
    have_pose_ = have_version_ = true;
    last_boot_ = pose.boot_id; last_frame_ = pose.frame_seq; last_sequence_ = pose.seq;
    return true;
  }

  // One immutable event per deliberate release->press edge. ACK loss can emit
  // an INVALID rejection, but never an accepted point or a manual lease update.
  bool Input(bool pressed, bool ble_safe, bool ack_healthy, uint32_t now,
             AcNavigationCapture *event) {
    if (!ble_safe || session_ == 0U) { ResetInput(); return false; }
    bool rising = released_ && pressed && !last_pressed_;
    last_pressed_ = pressed;
    if (!pressed) { released_ = true; return false; }
    if (!rising) { return false; }
    AcNavigationCapture captured = {};
    captured.session = session_;
    captured.seq = ++event_sequence_;
    captured.pressed_ms = now;
    captured.pose_age_ms = NavigationCapture_PoseAge(Snapshot(), now);
    if (!ack_healthy || !have_status_ || now - status_received_ms_ > 300U) {
      captured.reason = AC_NAV_CAPTURE_INVALID;
      ResetInput();
    } else if (!have_pose_) {
      captured.reason = AC_NAV_CAPTURE_NO_POSE;
    } else if (captured.pose_age_ms > ACAR_NAV_CAPTURE_MAX_AGE_MS) {
      captured.reason = AC_NAV_CAPTURE_STALE;
    } else if (!pose_.valid) {
      captured.reason = AC_NAV_CAPTURE_INVALID;
    } else {
      captured.accepted = 1;
      captured.reason = AC_NAV_CAPTURE_OK;
      captured.boot_id = pose_.boot_id; captured.frame_seq = pose_.frame_seq;
      captured.pose_seq = pose_.seq; captured.pose_ms = pose_.time_ms;
      captured.x_mm = pose_.x_mm; captured.y_mm = pose_.y_mm;
      captured.heading_mdeg = pose_.heading_mdeg;
    }
    if (!AcNavigation_ValidCapture(&captured)) { return false; }
    events_[event_next_] = captured;
    event_next_ = (event_next_ + 1U) % ACAR_NAV_CAPTURE_HISTORY;
    if (event_count_ < ACAR_NAV_CAPTURE_HISTORY) { ++event_count_; }
    else { ++dropped_; }
    if (event != nullptr) { *event = captured; }
    return true;
  }

  NavigationCaptureSnapshot Snapshot() const {
    NavigationCaptureSnapshot snapshot;
    snapshot.pose = pose_; snapshot.pose_received_ms = pose_received_ms_;
    snapshot.have_pose = have_pose_; snapshot.event_count = event_count_;
    snapshot.status_uptime_ms = status_uptime_ms_;
    snapshot.status_received_ms = status_received_ms_;
    snapshot.have_status = have_status_;
    snapshot.dropped = dropped_;
    unsigned first = (event_next_ + ACAR_NAV_CAPTURE_HISTORY - event_count_) % ACAR_NAV_CAPTURE_HISTORY;
    for (unsigned index = 0; index < event_count_; ++index) {
      snapshot.events[index] = events_[(first + index) % ACAR_NAV_CAPTURE_HISTORY];
    }
    return snapshot;
  }

 private:
  static bool Newer(uint32_t candidate, uint32_t previous) {
    uint32_t difference = candidate - previous;
    return difference != 0U && difference < UINT32_C(0x80000000);
  }
  struct Frame { uint32_t boot = 0, frame = 0; };
  uint32_t session_ = 0, event_sequence_ = 0;
  AcNavigationPose pose_ = {};
  uint32_t pose_received_ms_ = 0, last_boot_ = 0, last_frame_ = 0, last_sequence_ = 0;
  uint32_t status_uptime_ms_ = 0, status_received_ms_ = 0;
  bool have_status_ = false;
  bool have_pose_ = false, have_version_ = false, released_ = false, last_pressed_ = false;
  Frame retired_[4] = {};
  unsigned retired_next_ = 0, retired_count_ = 0;
  AcNavigationCapture events_[ACAR_NAV_CAPTURE_HISTORY] = {};
  unsigned event_next_ = 0;
  uint8_t event_count_ = 0;
  uint32_t dropped_ = 0;
};

#endif
