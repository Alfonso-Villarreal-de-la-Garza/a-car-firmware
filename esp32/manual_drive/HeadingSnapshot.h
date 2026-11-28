#ifndef ACAR_HEADING_SNAPSHOT_H
#define ACAR_HEADING_SNAPSHOT_H

#include <AcControlProtocol.h>

static constexpr size_t ACAR_HEADING_WIRE_BOUND = 128U;
static constexpr size_t ACAR_HEADING_JSON_BOUND = 192U;

// Numeric H1 contents need no JSON escaping. A failed append leaves the cursor
// unchanged; its caller discards the incomplete payload instead of sending it.
inline bool HeadingSnapshot_AppendJson(char *destination,size_t capacity,size_t &used,
                                     const AcControlHeading *heading,uint32_t age) {
  if (!destination || used>=capacity) return false;
  int written;
  if (!heading) written=snprintf(destination+used,capacity-used,",\"heading\":null");
  else {
    char wire[AC_CONTROL_HEADING_BYTES];
    size_t length=AcControl_FormatHeading(wire,sizeof(wire),heading);
    if (!length || length>ACAR_HEADING_WIRE_BOUND) return false;
    while(length && (wire[length-1U]=='\r' || wire[length-1U]=='\n')) --length;
    written=snprintf(destination+used,capacity-used,
        ",\"heading\":{\"wire\":\"%.*s\",\"age_ms\":%" PRIu32 "}",(int)length,wire,age);
  }
  if (written<0 || (size_t)written>=capacity-used) return false;
  used+=(size_t)written;return true;
}

// H1 is observational and follows the current N1 epoch. Repeated source
// reports cannot renew its age, including after a temporary link invalidation.
class HeadingSnapshot {
 public:
  bool ObserveOrigin(const AcControlNavigation &origin) {
    if (!AcControl_ValidNavigation(&origin)) return false;
    for (unsigned i=0;i<4U;++i) if (retired_boots_[i]==origin.boot_id) return false;
    if (have_origin_ && origin.boot_id==boot_ && origin.frame_seq!=frame_ &&
        !AcControl_SequenceNewer(origin.frame_seq,frame_)) return false;
    if (!have_origin_ || origin.boot_id!=boot_ || origin.frame_seq!=frame_) {
      if (have_origin_ && origin.boot_id!=boot_) {
        for(unsigned i=3U;i>0U;--i) retired_boots_[i]=retired_boots_[i-1U];
        retired_boots_[0]=boot_;
      }
      have_=false;have_sequence_=false;boot_=origin.boot_id;frame_=origin.frame_seq;
    }
    have_origin_=true;enabled_=true;return true;
  }
  bool Accept(const AcControlHeading &value,uint32_t now) {
    if (!enabled_ || !AcControl_ValidHeading(&value) || value.boot_id!=boot_ || value.frame_seq!=frame_ ||
        (have_sequence_ && (!AcControl_SequenceNewer(value.seq,value_.seq) ||
         !AcControl_SequenceNewer(value.time_ms,value_.time_ms)))) return false;
    value_=value;received_ms_=now;have_=have_sequence_=true;return true;
  }
  void Invalidate() { have_=false;enabled_=false; }
  bool Have() const { return have_; }
  const AcControlHeading &Value() const { return value_; }
  uint32_t ReceivedMs() const { return received_ms_; }
 private:
  AcControlHeading value_={};
  uint32_t boot_=0,frame_=0,received_ms_=0,retired_boots_[4]={};
  bool have_origin_=false,enabled_=false,have_=false,have_sequence_=false;
};

#endif
