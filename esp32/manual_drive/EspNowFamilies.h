#ifndef ACAR_ESPNOW_FAMILIES_H
#define ACAR_ESPNOW_FAMILIES_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <AcControlProtocol.h>

namespace AcarEspNowFamilies {
enum class Family : uint8_t { Core, Navigation, Route, Status };
inline bool Coherent(const AcControlNavigation *navigation, const AcControlPath *path) {
  return navigation && path && navigation->boot_id == path->boot_id &&
      navigation->frame_seq == path->frame_seq && navigation->seq == path->seq &&
      navigation->time_ms == path->time_ms;
}
inline const char *Name(Family f) {
  switch (f) {
    case Family::Core: return "core";
    case Family::Navigation: return "navigation";
    case Family::Route: return "route";
    default: return "status";
  }
}

/* One current publication per 100-ms slot, never a catch-up/history queue.
 * Core owns alternate slots. Auxiliary substitutions cannot be consecutive,
 * so navigation has at most one scheduled 400-ms gap. Route revisions receive
 * the next metadata slot; continuous changes cannot starve status for 5 s. */
class Schedule {
 public:
  bool Take(uint32_t now, uint32_t route_generation, Family *family) {
    if (!family || (started_ && now - last_slot_ < 100U)) return false;
    if (!started_) {
      started_ = true;
      route_attempt_ = now - 1000U;
      status_attempt_ = now - 2000U;
    }
    last_slot_ = now;
    if (core_next_) { core_next_ = false; *family = Family::Core; return true; }
    core_next_ = true;
    const bool route_changed = !have_route_generation_ || route_generation != route_generation_;
    const bool route_due = route_changed || now - route_attempt_ >= 1000U;
    const bool status_due = now - status_attempt_ >= 2000U;
    if (!metadata_last_ && (route_due || status_due)) {
      // A continuously changing route may defer status, but never beyond 3.4 s
      // in the nominal schedule; failures also cannot monopolize slots.
      const bool status_priority = status_due &&
          (now - status_attempt_ >= 3000U || (!route_changed && route_was_last_));
      if (route_due && !status_priority) {
        *family = Family::Route; route_attempt_ = now;
        route_generation_ = route_generation; have_route_generation_ = true;
        route_was_last_ = true;
      } else {
        *family = Family::Status; status_attempt_ = now; route_was_last_ = false;
      }
      metadata_last_ = true;
    } else {
      *family = Family::Navigation; metadata_last_ = false;
    }
    return true;
  }
 private:
  uint32_t last_slot_ = 0, route_attempt_ = 0, status_attempt_ = 0, route_generation_ = 0;
  bool started_ = false, core_next_ = true, metadata_last_ = false;
  bool have_route_generation_ = false, route_was_last_ = false;
};

namespace Detail {
inline bool Space(char c) { return c == ' ' || c == '\n' || c == '\r' || c == '\t'; }
inline void Skip(const char *input, size_t size, size_t &at) {
  while (at < size && Space(input[at])) ++at;
}
inline bool String(const char *input, size_t size, size_t &at) {
  if (at >= size || input[at++] != '"') return false;
  while (at < size) {
    const unsigned char c = (unsigned char)input[at++];
    if (c == '"') return true;
    if (c < 0x20U) return false;
    if (c == '\\') {
      if (at >= size) return false;
      const char escape = input[at++];
      if (escape == 'u') {
        for (unsigned n = 0; n < 4U; ++n) {
          if (at >= size) return false;
          const char h = input[at++];
          if (!((h >= '0' && h <= '9') || (h >= 'A' && h <= 'F') || (h >= 'a' && h <= 'f'))) return false;
        }
      } else if (!strchr("\"\\/bfnrt", escape)) return false;
    }
  }
  return false;
}
inline bool Value(const char *input, size_t size, size_t &at) {
  if (at >= size) return false;
  if (input[at] == '"') return String(input, size, at);
  if (input[at] == '{' || input[at] == '[') {
    char closing[32]; unsigned depth = 0;
    do {
      const char c = input[at];
      if (c == '"') { if (!String(input, size, at)) return false; continue; }
      if (c == '{' || c == '[') {
        if (depth == sizeof(closing)) return false;
        closing[depth++] = c == '{' ? '}' : ']';
      } else if (c == '}' || c == ']') {
        if (!depth || closing[depth - 1U] != c) return false;
        --depth;
      } else if ((unsigned char)c < 0x20U && !Space(c)) return false;
      ++at;
      if (!depth) return true;
    } while (at < size);
    return false;
  }
  const size_t start = at;
  while (at < size && input[at] != ',' && input[at] != '}' && !Space(input[at])) {
    if ((unsigned char)input[at] < 0x20U || input[at] == '[' || input[at] == ']' || input[at] == '"') return false;
    ++at;
  }
  return at != start;
}
inline int Key(const char *input, size_t size) {
  static const char *keys[] = {"schema", "session", "sequence", "age_ms", "boot", "lines", "manual", "error",
      "navigation", "path", "imu", "remote_ack", "route", "diagnostic", "network"};
  for (unsigned i = 0; i < sizeof(keys) / sizeof(keys[0]); ++i)
    if (strlen(keys[i]) == size && memcmp(input, keys[i], size) == 0) return (int)i;
  return -1;
}
inline uint32_t Mask(Family family) {
  const uint32_t common = 31U;
  switch (family) {
    case Family::Core: return common | (1U << 5) | (1U << 6) | (1U << 7);
    case Family::Navigation: return common | (1U << 8) | (1U << 9) | (1U << 10) | (1U << 11);
    case Family::Route: return common | (1U << 12);
    default: return common | (1U << 13) | (1U << 14);
  }
}
}

/* Select exact top-level spans from the validated, locally generated full JSON.
 * Nested wire strings, sensor ages, values and source sequence are copied byte
 * for byte. This is a bounded structural selector, not an inbound JSON parser.
 * Input/output must not overlap. Failure clears the output and byte count. */
inline bool Select(const char *input, size_t size, Family family,
                   char *output, size_t capacity, size_t *written) {
  if (written) *written = 0;
  if (output && capacity) output[0] = 0;
  if (!input || !output || !written || capacity < 3U || size == 0U || size > 4095U ||
      (unsigned)family > (unsigned)Family::Status) return false;
  size_t at = 0, used = 1; uint32_t found = 0;
  const uint32_t selected = Detail::Mask(family);
  output[0] = '{';
  Detail::Skip(input, size, at);
  if (at == size || input[at++] != '{') { output[0] = 0; return false; }
  bool first = true, closed = false;
  while (at < size) {
    Detail::Skip(input, size, at);
    if (at < size && input[at] == '}') { ++at; closed = true; break; }
    const size_t start = at;
    if (!Detail::String(input, size, at)) break;
    const int key = Detail::Key(input + start + 1U, at - start - 2U);
    Detail::Skip(input, size, at);
    if (at >= size || input[at++] != ':') break;
    Detail::Skip(input, size, at);
    if (!Detail::Value(input, size, at)) break;
    const size_t end = at;
    if (key >= 0) {
      const uint32_t bit = 1U << (unsigned)key;
      if (found & bit) break;
      found |= bit;
      if (selected & bit) {
        const size_t need = end - start + (first ? 0U : 1U);
        if (need >= capacity - used) break;
        if (!first) output[used++] = ',';
        memcpy(output + used, input + start, end - start); used += end - start; first = false;
      }
    }
    Detail::Skip(input, size, at);
    if (at < size && input[at] == ',') { ++at; continue; }
    if (at < size && input[at] == '}') { ++at; closed = true; break; }
    break;
  }
  Detail::Skip(input, size, at);
  const uint32_t common = 31U;
  bool fields = (found & common) == common;
  if (family == Family::Core) fields = fields && ((found & (3U << 5)) == (3U << 5) || (found & (1U << 7)));
  else if (family == Family::Navigation) fields = fields && (found & (15U << 8)) == (15U << 8);
  else if (family == Family::Route) fields = fields && (found & (1U << 12));
  else fields = fields && (found & (1U << 14));
  const char *name = Name(family);
  const char tag[] = ",\"radio_family\":\"";
  const size_t tail = sizeof(tag) - 1U + strlen(name) + 2U;
  if (!closed || at != size || !fields || tail >= capacity - used) { output[0] = 0; return false; }
  memcpy(output + used, tag, sizeof(tag) - 1U); used += sizeof(tag) - 1U;
  memcpy(output + used, name, strlen(name)); used += strlen(name);
  output[used++] = '"'; output[used++] = '}'; output[used] = 0;
  *written = used;
  return true;
}
}
#endif
