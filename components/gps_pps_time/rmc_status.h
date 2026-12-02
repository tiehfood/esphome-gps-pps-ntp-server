#pragma once

// The status field of an NMEA RMC sentence (A = valid fix, V = receiver warning), and a small
// tracker around it.
//
// ESPHome 2026.12's gps component takes NMEA time only from an RMC with status A (or a GGA with
// a fix quality), and the module's timepulse only runs with a GNSS lock. Whether this receiver
// always reports status A while it emits PPS is not known, so gps_pps_time reads the status
// itself from the raw UART bytes -- on every ESPHome version, independent of the GPSData API --
// and says so when PPS is locked but RMC reports V.
//
// Dependency-free so it can be host-tested (tests/rmc_status_test.cpp).

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "gsv_line.h"

namespace esphome {
namespace gps_pps_time {

enum RmcStatus : uint8_t {
  RMC_STATUS_NONE,    ///< no RMC seen yet
  RMC_STATUS_ACTIVE,  ///< 'A': valid fix
  RMC_STATUS_VOID,    ///< 'V': receiver warning, no valid fix
};

/// Reads the status of one NMEA line of `len` bytes (no line end), without changing it. As in
/// parse_gsv_line() the sentence starts at the last '$'. Returns true for an RMC sentence with a
/// good checksum from a GP, GN, GA, GL, BD, GB or GQ talker whose status field is A or V; on any
/// other line `out` is left unchanged and false is returned. Fields after the status (the
/// NMEA 4.10 mode indicator and navigation status) are not looked at.
inline bool parse_rmc_status(const char *line, size_t len, RmcStatus &out) {
  size_t pos = len;
  while (pos != 0 && line[pos - 1] != '$')
    pos--;
  if (pos == 0)
    return false;
  const char *start = line + pos - 1;
  const size_t sentence_len = len - (pos - 1);
  // An embedded NUL would end the sentence early: treat it as corruption.
  if (memchr(start, '\0', sentence_len) != nullptr)
    return false;

  const char *star = static_cast<const char *>(memchr(start, '*', sentence_len));
  if (star == nullptr || static_cast<size_t>(start + sentence_len - star) != 3)
    return false;
  const int hi = detail::gsv_hex_digit(star[1]);
  const int lo = detail::gsv_hex_digit(star[2]);
  if (hi < 0 || lo < 0)
    return false;
  uint8_t sum = 0;
  for (const char *p = start + 1; p != star; p++)
    sum ^= static_cast<uint8_t>(*p);
  if (sum != static_cast<uint8_t>(hi * 16 + lo))
    return false;

  // "$" + talker (2) + "RMC," + time field + "," + status.
  if (star - start < 7 || memcmp(start + 3, "RMC,", 4) != 0)
    return false;
  const char t0 = start[1];
  const char t1 = start[2];
  const bool talker_ok = (t0 == 'G' && (t1 == 'P' || t1 == 'N' || t1 == 'A' || t1 == 'L' || t1 == 'B' || t1 == 'Q')) ||
                         (t0 == 'B' && t1 == 'D');
  if (!talker_ok)
    return false;

  // Skip field 1 (UTC time, may be empty); field 2 is the status.
  const char *p = static_cast<const char *>(memchr(start + 7, ',', static_cast<size_t>(star - (start + 7))));
  if (p == nullptr)
    return false;
  p++;
  // Exactly one character, then a separator or the end of the sentence.
  if (p >= star || (p[1] != ',' && p + 1 != star))
    return false;
  if (*p == 'A') {
    out = RMC_STATUS_ACTIVE;
  } else if (*p == 'V') {
    out = RMC_STATUS_VOID;
  } else {
    return false;
  }
  return true;
}

/// What the RMC status has been since boot, and when to speak up about it.
///
/// The warning is decided on a PPS edge, not on the RMC: after a fix loss the receiver still emits
/// one V sentence for the epoch whose pulse never came, so "V while locked" at RMC time cannot tell
/// a lost fix from pulses that continue. A pulse arriving while the last RMC said V can.
class RmcStatusTracker {
 public:
  enum Event : uint8_t {
    EVENT_NONE,
    EVENT_BACK_TO_ACTIVE,  ///< status A held for REARM_ACTIVE_COUNT RMCs after a warning: info
  };

  /// Consecutive A statuses needed after a warning before it can fire again, so a marginal fix
  /// toggling A/V does not log a pair of lines every two seconds.
  static constexpr uint32_t REARM_ACTIVE_COUNT = 10;

  /// Records one RMC status. Returns EVENT_BACK_TO_ACTIVE once, when A has held long enough to
  /// re-arm a warning that was given.
  Event on_status(RmcStatus status) {
    const RmcStatus previous = this->last_;
    this->last_ = status;
    if (status == RMC_STATUS_ACTIVE) {
      this->active_count_++;
      this->active_run_++;
      if (this->warned_ && this->active_run_ >= REARM_ACTIVE_COUNT) {
        this->warned_ = false;
        return EVENT_BACK_TO_ACTIVE;
      }
    } else if (status == RMC_STATUS_VOID) {
      this->void_count_++;
      this->active_run_ = 0;
      if (previous != RMC_STATUS_VOID)
        this->void_episode_count_++;
    }
    return EVENT_NONE;
  }

  /// Call on every accepted PPS edge while PPS is synchronised. Returns true once per episode when
  /// the last RMC said V: pulses continue although the receiver reports no fix.
  bool on_pps_while_void() {
    if (this->last_ != RMC_STATUS_VOID || this->warned_)
      return false;
    this->warned_ = true;
    return true;
  }

  RmcStatus last() const { return this->last_; }
  uint32_t active_count() const { return this->active_count_; }
  uint32_t void_count() const { return this->void_count_; }
  /// Number of transitions into V (A->V, or the first RMC being V).
  uint32_t void_episode_count() const { return this->void_episode_count_; }
  /// 'A', 'V', or '-' before the first RMC.
  char last_char() const {
    return this->last_ == RMC_STATUS_ACTIVE ? 'A' : (this->last_ == RMC_STATUS_VOID ? 'V' : '-');
  }

 protected:
  RmcStatus last_{RMC_STATUS_NONE};
  uint32_t active_count_{0};
  uint32_t void_count_{0};
  uint32_t void_episode_count_{0};
  uint32_t active_run_{0};
  bool warned_{false};
};

}  // namespace gps_pps_time
}  // namespace esphome
