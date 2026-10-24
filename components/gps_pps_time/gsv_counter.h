#pragma once

// Per-constellation "satellites in view" from NMEA GSV, counted as distinct SV IDs.
//
// Since NMEA 4.10 a receiver emits one GSV group per signal (issue #9). Field 3 of a group
// counts only that group's satellites, so reading it undercounts whenever a talker emits more
// than one group. Summing the groups is not the fix either: a dual-band receiver repeats a PRN
// in each band's group. The union of SV IDs across a burst is right in both cases, and on a
// single-band receiver it equals field 3.
//
// Dependency-free so it can be host-tested (tests/gsv_counter_test.cpp).

#include <bitset>
#include <cstdint>
#include <cstdlib>

namespace esphome {
namespace gps_pps_time {

/// Satellite blocks actually present in GSV message `msg_num` of a group reporting
/// `sv_in_view` satellites: min(4, sv_in_view - 4 * (msg_num - 1)), or 0 on bad input.
/// The field after the last block is the NMEA 4.10 signalId, so a message with fewer than
/// four satellites has a signalId sitting where the next SV ID would be -- never read past this.
inline int gsv_sv_slots(int msg_num, int sv_in_view) {
  if (msg_num < 1 || sv_in_view < 1)
    return 0;
  const int remaining = sv_in_view - 4 * (msg_num - 1);
  if (remaining <= 0)
    return 0;
  return remaining < 4 ? remaining : 4;
}

/// Longest silence between two GSV messages of the same burst. A burst is a few hundred bytes
/// sent back to back, but our loop() may process it across several iterations, and u-blox
/// may slip a $GPTXT in between -- so "any other sentence" is not a burst boundary. Bursts
/// are at least ~1 s apart on a 1 Hz receiver (every 30 s on the reference device), so a
/// receiver emitting GSV faster than ~3 Hz would merge consecutive bursts.
static constexpr uint32_t GSV_BURST_GAP_MS = 300;

/// Recognises the start of a GSV burst from the time since the previous GSV message.
class GsvBurstTracker {
 public:
  /// Call for every GSV message; true when it starts a new burst.
  bool on_gsv(uint32_t now_ms) {
    const bool starts_burst = !this->seen_ || (now_ms - this->last_gsv_ms_) > GSV_BURST_GAP_MS;
    this->seen_ = true;
    this->last_gsv_ms_ = now_ms;
    return starts_burst;
  }

 protected:
  uint32_t last_gsv_ms_{0};
  bool seen_{false};
};

/// Distinct SV IDs one talker reported in its latest GSV burst.
class GsvTalkerCounter {
 public:
  /// The next add_message() starts a new set. Until then the previous burst's count stays
  /// readable -- a receiver may emit GSV only every Nth fix.
  void begin_burst() { this->fresh_ = true; }

  /// One GSV message: its number within the group, the group's satellites in view (field 3),
  /// and the raw text of fields 4, 8, 12 and 16. Fields beyond gsv_sv_slots() are ignored,
  /// as are empty, non-numeric and out-of-range IDs.
  void add_message(int msg_num, int sv_in_view, const char *const sv_id_fields[4]) {
    if (this->fresh_) {
      this->ids_.reset();
      this->max_in_view_ = 0;
      this->fresh_ = false;
    }
    this->has_count_ = true;
    if (sv_in_view > this->max_in_view_)
      this->max_in_view_ = sv_in_view;
    const int slots = gsv_sv_slots(msg_num, sv_in_view);
    for (int i = 0; i < slots; i++) {
      const char *text = sv_id_fields[i];
      if (text == nullptr || *text == '\0')
        continue;
      char *end = nullptr;
      const long id = std::strtol(text, &end, 10);
      if (*end != '\0' || id < 1 || id >= static_cast<long>(MAX_SV_ID))
        continue;
      this->ids_.set(static_cast<size_t>(id));
    }
  }

  /// Distinct IDs, floored by the largest field 3 seen this burst. Each group's field 3 is at
  /// most the true distinct count, so the floor never overcounts; it keeps a lost or
  /// corrupted message from undercounting (with one group per talker, it IS field 3).
  uint16_t count() const {
    const size_t distinct = this->ids_.count();
    const size_t floor = this->max_in_view_ > 0 ? static_cast<size_t>(this->max_in_view_) : 0;
    return static_cast<uint16_t>(distinct > floor ? distinct : floor);
  }
  /// False until the first GSV message for this talker arrives.
  bool has_count() const { return this->has_count_; }

 protected:
  /// NMEA 4.11 extended IDs stay well below this.
  static constexpr size_t MAX_SV_ID = 1024;
  std::bitset<MAX_SV_ID> ids_;
  int max_in_view_{0};
  bool fresh_{true};
  bool has_count_{false};
};

}  // namespace gps_pps_time
}  // namespace esphome
