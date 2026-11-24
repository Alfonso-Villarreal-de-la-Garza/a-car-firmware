#ifndef ACAR_TELEMETRY_LINES_JSON_H
#define ACAR_TELEMETRY_LINES_JSON_H

#include <AcTelemetryProtocol.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace AcarTelemetryJson {
namespace detail {
class Writer {
 public:
  Writer(char *destination, size_t capacity, size_t used)
      : destination_(destination), capacity_(capacity), used_(used) {}

  bool Text(const char *text) {
    size_t length = strlen(text);
    if (used_ >= capacity_ || length >= capacity_ - used_) { return false; }
    memcpy(destination_ + used_, text, length);
    used_ += length;
    destination_[used_] = '\0';
    return true;
  }

  bool Number(int64_t value) {
    char number[21];
    // The wire codec handles INT64_MIN without overflow or long-long printf.
    AcTelemetry_FormatCounts(number, value);
    return Text(number);
  }

  size_t Used() const { return used_; }

 private:
  char *destination_;
  size_t capacity_;
  size_t used_;
};
}

// Append the legacy three-string JSON field from an already validated wheel
// snapshot. All variable contents are decimal integers, so JSON escaping is
// unnecessary. No intermediate lines or heap storage are allocated. On failure
// the caller's cursor and earlier prefix remain unchanged; discard the suffix.
inline bool AppendLines(char *destination, size_t capacity, size_t &used,
                        const AcTelemetryWheel wheels[4]) {
  if (destination == nullptr || wheels == nullptr || used >= capacity) { return false; }
  detail::Writer writer(destination, capacity, used);
  const AcTelemetryWheel &first = wheels[0];
  const char *names[] = {"LF", "RF", "LB", "RB"};
  if (!writer.Text(",\"lines\":[\"t=") || !writer.Number(first.time) || !writer.Text(" ")) { return false; }
  for (unsigned index = 0; index < 4; ++index) {
    const AcTelemetryWheel &wheel = wheels[index];
    if ((index != 0 && !writer.Text(" | ")) ||
        !writer.Text(names[index]) || !writer.Text("=") || !writer.Number(wheel.counts) ||
        !writer.Text(" A/B=") || !writer.Number((wheel.ab >> 1) & 1U) ||
        !writer.Text("/") || !writer.Number(wheel.ab & 1U) ||
        !writer.Text(" err=") || !writer.Number(wheel.errors)) { return false; }
  }
  if (!writer.Text("\",\"control state=") || !writer.Number(first.state) ||
      !writer.Text(" faults=") || !writer.Number(first.faults) ||
      !writer.Text(" drivers=") || !writer.Number(first.drivers) ||
      !writer.Text(" valid=") || !writer.Number(first.valid)) { return false; }
  const char *control_names[] = {"rpm_milli", "duty_milli", "cpr_milli", "sign"};
  for (unsigned field = 0; field < 4; ++field) {
    if (!writer.Text(" ") || !writer.Text(control_names[field]) || !writer.Text("=")) { return false; }
    for (unsigned index = 0; index < 4; ++index) {
      const AcTelemetryWheel &wheel = wheels[index];
      int64_t value = field == 0 ? (int64_t)wheel.rpm_milli :
          field == 1 ? (int64_t)wheel.duty_milli :
          field == 2 ? (int64_t)wheel.cpr_milli : (int64_t)wheel.sign;
      if ((index != 0 && !writer.Text(",")) || !writer.Number(value)) { return false; }
    }
  }
  if (!writer.Text("\",\"pid t=") || !writer.Number(first.time)) { return false; }
  const char *pid_names[] = {"ref_milli", "ramp_milli", "kp_bits", "ki_bits", "kd_bits"};
  for (unsigned field = 0; field < 5; ++field) {
    if (!writer.Text(" ") || !writer.Text(pid_names[field]) || !writer.Text("=")) { return false; }
    for (unsigned index = 0; index < 4; ++index) {
      const AcTelemetryWheel &wheel = wheels[index];
      int64_t value = field == 0 ? (int64_t)wheel.ref_milli :
          field == 1 ? (int64_t)wheel.ramp_milli :
          field == 2 ? (int64_t)wheel.kp_bits :
          field == 3 ? (int64_t)wheel.ki_bits : (int64_t)wheel.kd_bits;
      if ((index != 0 && !writer.Text(",")) || !writer.Number(value)) { return false; }
    }
  }
  if (!writer.Text("\"]")) { return false; }
  used = writer.Used();
  return true;
}
}

#endif
