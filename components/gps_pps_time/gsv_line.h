#pragma once

// One NMEA GSV line, split into the fields GsvTalkerCounter needs.
//
// ESPHome's gps component no longer hands GSV to its listeners (the native NMEA parser that
// replaced TinyGPS++ only decodes GGA and RMC), so gps_pps_time reads GSV itself from the raw
// bytes of the GPS UART. This is the line-level half of that: checksum, talker and fields.
//
// Dependency-free so it can be host-tested (tests/gsv_line_test.cpp).

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace esphome {
namespace gps_pps_time {

enum GsvConstellation : uint8_t {
  GSV_CONSTELLATION_GPS,
  GSV_CONSTELLATION_GLONASS,
  GSV_CONSTELLATION_GALILEO,
  GSV_CONSTELLATION_BEIDOU,
};

/// A parsed GSV message. The text pointers point into the line buffer passed to
/// parse_gsv_line() and are valid only until that buffer is reused.
struct GsvLine {
  GsvConstellation constellation{GSV_CONSTELLATION_GPS};
  int msg_num{0};     ///< field 2: number of this message within its group (1-based)
  int sv_in_view{0};  ///< field 3: satellites the group reports
  /// Raw text of fields 4, 8, 12 and 16 ("" when the message does not reach them). Which of
  /// them are SV IDs is decided by gsv_sv_slots(): in a short last message the NMEA 4.10
  /// signalId sits in the slot after the last satellite.
  const char *sv_id[4]{"", "", "", ""};
};

namespace detail {

inline int gsv_hex_digit(char c) {
  if (c >= '0' && c <= '9')
    return c - '0';
  if (c >= 'A' && c <= 'F')
    return c - 'A' + 10;
  if (c >= 'a' && c <= 'f')
    return c - 'a' + 10;
  return -1;
}

/// Non-empty run of decimal digits, at most four (GSV counts and message numbers are small).
inline bool gsv_parse_count(const char *s, int &out) {
  if (*s == '\0')
    return false;
  int value = 0;
  int digits = 0;
  for (; *s != '\0'; s++, digits++) {
    if (*s < '0' || *s > '9' || digits == 4)
      return false;
    value = value * 10 + (*s - '0');
  }
  out = value;
  return true;
}

}  // namespace detail

/// Parses one NMEA line of `len` bytes (no line end), changing it in place. As in
/// gps::parse_nmea_sentence(), the sentence starts at the last '$', so noise or the tail of a
/// sentence that lost its line end is skipped. Returns true for a GSV sentence with a good
/// checksum from a GPS (GP), GLONASS (GL), Galileo (GA) or Beidou (GB or BD) talker; on any
/// other line `out` is left unchanged and false is returned.
inline bool parse_gsv_line(char *line, size_t len, GsvLine &out) {
  size_t pos = len;
  while (pos != 0 && line[pos - 1] != '$')
    pos--;
  if (pos == 0)
    return false;
  char *start = line + pos - 1;
  // An embedded NUL would end the sentence early: treat it as corruption.
  if (strlen(start) != len - (pos - 1))
    return false;

  char *star = strchr(start, '*');
  if (star == nullptr || strlen(star + 1) != 2)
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

  // Address: two talker characters, then "GSV", then the first field separator.
  if (star - start < 7 || strncmp(start + 3, "GSV,", 4) != 0)
    return false;
  GsvConstellation constellation;
  const char t0 = start[1];
  const char t1 = start[2];
  if (t0 == 'G' && t1 == 'P') {
    constellation = GSV_CONSTELLATION_GPS;
  } else if (t0 == 'G' && t1 == 'L') {
    constellation = GSV_CONSTELLATION_GLONASS;
  } else if (t0 == 'G' && t1 == 'A') {
    constellation = GSV_CONSTELLATION_GALILEO;
  } else if ((t0 == 'G' && t1 == 'B') || (t0 == 'B' && t1 == 'D')) {
    // Beidou answers to either talker ID depending on CFG-NMEA-BDSTALKERID.
    constellation = GSV_CONSTELLATION_BEIDOU;
  } else {
    return false;
  }

  *star = '\0';
  // Field 0 is the address; 1-3 the group header; four blocks of four from 4; then signalId.
  static constexpr size_t MAX_FIELDS = 21;
  const char *fields[MAX_FIELDS];
  size_t count = 0;
  fields[count++] = start + 1;
  for (char *p = start + 1; *p != '\0' && count < MAX_FIELDS; p++) {
    if (*p == ',') {
      *p = '\0';
      fields[count++] = p + 1;
    }
  }
  if (count < 4)
    return false;
  int msg_num;
  int sv_in_view;
  if (!detail::gsv_parse_count(fields[2], msg_num) || msg_num < 1 || !detail::gsv_parse_count(fields[3], sv_in_view))
    return false;

  out.constellation = constellation;
  out.msg_num = msg_num;
  out.sv_in_view = sv_in_view;
  for (size_t i = 0; i < 4; i++) {
    const size_t index = 4 + 4 * i;
    out.sv_id[i] = index < count ? fields[index] : "";
  }
  return true;
}

}  // namespace gps_pps_time
}  // namespace esphome
