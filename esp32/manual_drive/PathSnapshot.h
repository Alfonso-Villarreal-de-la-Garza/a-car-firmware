#ifndef ACAR_PATH_SNAPSHOT_H
#define ACAR_PATH_SNAPSHOT_H

#include <AcControlProtocol.h>

static constexpr size_t ACAR_PATH_JSON_BOUND = 208U;

// Q1 is observational. Only the N1 publication from the same source tick can
// anchor it; duplicates never refresh age or reappear after invalidation.
class PathSnapshot {
 public:
  bool ObserveOrigin(const AcControlNavigation &origin, uint32_t now) {
    if (!AcControl_ValidNavigation(&origin)) return false;
    for (unsigned index=0; index<4U; ++index)
      if (retired_[index]==origin.boot_id) return false;
    const bool same_boot=have_origin_ && origin.boot_id==boot_;
    const bool same_frame=same_boot && origin.frame_seq==frame_;
    if (same_boot && !same_frame && !AcControl_SequenceNewer(origin.frame_seq,frame_)) return false;
    if (same_frame && (!AcControl_SequenceNewer(origin.seq,origin_seq_) ||
        !AcControl_SequenceNewer(origin.time_ms,origin_time_))) return false;
    if (!same_frame) {
      if (have_origin_ && !same_boot) {
        for (unsigned index=3U; index>0U; --index) retired_[index]=retired_[index-1U];
        retired_[0]=boot_;
      }
      have_=have_sequence_=false;
    }
    boot_=origin.boot_id; frame_=origin.frame_seq;
    origin_seq_=origin.seq; origin_time_=origin.time_ms; origin_received_=now;
    have_origin_=enabled_=true; return true;
  }
  bool Accept(const AcControlPath &value, uint32_t now) {
    if (!enabled_ || !AcControl_ValidPath(&value) || value.boot_id!=boot_ ||
        value.frame_seq!=frame_ || value.seq!=origin_seq_ || value.time_ms!=origin_time_ ||
        now-origin_received_>=150U || (have_sequence_ &&
        (!AcControl_SequenceNewer(value.seq,value_.seq) ||
         !AcControl_SequenceNewer(value.time_ms,value_.time_ms)))) return false;
    value_=value; received_=now; have_=have_sequence_=true; return true;
  }
  void Invalidate() { have_=enabled_=false; }
  bool Have() const { return have_; }
  const AcControlPath &Value() const { return value_; }
  uint32_t ReceivedMs() const { return received_; }
 private:
  AcControlPath value_={};
  uint32_t boot_=0,frame_=0,origin_seq_=0,origin_time_=0,origin_received_=0,received_=0;
  uint32_t retired_[4]={};
  bool have_origin_=false,enabled_=false,have_=false,have_sequence_=false;
};

inline bool PathSnapshot_AppendJson(char *out,size_t capacity,size_t &used,
                                    const AcControlPath *value,uint32_t age) {
  if (!out || used>=capacity) return false;
  int written;
  if (!value) written=snprintf(out+used,capacity-used,",\"path\":null");
  else {
    char wire[AC_CONTROL_PATH_BYTES];
    size_t length=AcControl_FormatPath(wire,sizeof(wire),value);
    if (!length || length>AC_CONTROL_PATH_WIRE_BOUND) return false;
    while (length && (wire[length-1U]=='\n' || wire[length-1U]=='\r')) --length;
    written=snprintf(out+used,capacity-used,",\"path\":{\"wire\":\"%.*s\",\"age_ms\":%" PRIu32 "}",
        (int)length,wire,age);
  }
  if (written<0 || (size_t)written>=capacity-used) return false;
  used+=(size_t)written; return true;
}
#endif
