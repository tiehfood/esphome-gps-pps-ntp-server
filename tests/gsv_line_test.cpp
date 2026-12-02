// Host unit tests for gps_pps_time's GSV line parser (gsv_line.h).
//
//   clang++ -std=c++17 -Wall -Wextra -Werror -I components/gps_pps_time \
//       tests/gsv_line_test.cpp -o /tmp/gsv_line_test && /tmp/gsv_line_test
//
// Since ESPHome replaced TinyGPS++ with its own GGA/RMC-only parser, gps_pps_time reads GSV
// from the raw UART bytes. These tests pin the line-level half: '$' search, checksum, talker,
// fields -- and, end to end with GsvTalkerCounter, the counts the sensors publish.

#include "gsv_counter.h"
#include "gsv_line.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using esphome::gps_pps_time::GSV_CONSTELLATION_BEIDOU;
using esphome::gps_pps_time::GSV_CONSTELLATION_GALILEO;
using esphome::gps_pps_time::GSV_CONSTELLATION_GLONASS;
using esphome::gps_pps_time::GSV_CONSTELLATION_GPS;
using esphome::gps_pps_time::GsvLine;
using esphome::gps_pps_time::GsvTalkerCounter;
using esphome::gps_pps_time::parse_gsv_line;

static int g_failures = 0;

static void check(bool ok, const char *name) {
  std::printf("%s  %s\n", ok ? "PASS" : "FAIL", name);
  if (!ok)
    g_failures++;
}

// parse_gsv_line() changes the line in place, so every call gets its own writable copy, kept
// alive in `storage` for as long as the returned pointers are read.
static bool parse(const std::string &text, GsvLine &out, std::vector<char> &storage) {
  storage.assign(text.begin(), text.end());
  storage.push_back('\0');
  return parse_gsv_line(storage.data(), text.size(), out);
}

static bool parse(const std::string &text, GsvLine &out) {
  static std::vector<char> storage;
  return parse(text, out, storage);
}

// Four counters fed the way GPSPPSTime does: one begin_burst() for all, then every line.
struct Counters {
  GsvTalkerCounter c[4];
  void begin_burst() {
    for (auto &counter : this->c)
      counter.begin_burst();
  }
  void feed(const std::string &text) {
    GsvLine gsv;
    std::vector<char> storage;
    if (parse(text, gsv, storage))
      this->c[gsv.constellation].add_message(gsv.msg_num, gsv.sv_in_view, gsv.sv_id);
  }
};

// LEA-M8T sentence format (NMEA 4.0, the TIM 1.10 default: no signalId field). These are
// constructed in that format with computed checksums, not captured from the device.
static const char *const M8_GP1 = "$GPGSV,3,1,11,02,47,295,33,05,12,040,26,10,22,315,30,12,71,138,41*7D";
static const char *const M8_GP2 = "$GPGSV,3,2,11,13,35,077,35,15,40,061,38,18,32,264,29,23,30,293,31*7D";
static const char *const M8_GP3 = "$GPGSV,3,3,11,24,72,119,44,25,11,181,22,29,05,229,*4B";
static const char *const M8_GL1 = "$GLGSV,2,1,07,65,30,047,30,66,62,128,36,67,28,207,25,75,15,329,*6C";
static const char *const M8_GL2 = "$GLGSV,2,2,07,76,47,284,33,77,37,212,28,86,10,050,*5B";
static const char *const M8_GA1 = "$GAGSV,2,1,06,02,40,282,30,07,12,321,,08,29,057,34,13,63,184,40*6C";
static const char *const M8_GA2 = "$GAGSV,2,2,06,15,21,104,31,26,58,151,37*66";
static const char *const M8_GB1 = "$GBGSV,1,1,03,11,61,174,38,12,20,059,26,34,49,264,35*53";
static const char *const M8_BD1 = "$BDGSV,1,1,03,11,61,174,38,12,20,059,26,34,49,264,35*50";

static void test_lea_m8t_talkers() {
  GsvLine gsv;
  check(parse(M8_GP1, gsv) && gsv.constellation == GSV_CONSTELLATION_GPS && gsv.msg_num == 1 &&
            gsv.sv_in_view == 11 && std::strcmp(gsv.sv_id[0], "02") == 0 && std::strcmp(gsv.sv_id[3], "12") == 0,
        "GPGSV: talker, message number, in view and SV IDs");
  check(parse(M8_GL1, gsv) && gsv.constellation == GSV_CONSTELLATION_GLONASS && std::strcmp(gsv.sv_id[3], "75") == 0,
        "GLGSV: GLONASS, trailing empty C/N0 does not shift the fields");
  check(parse(M8_GA1, gsv) && gsv.constellation == GSV_CONSTELLATION_GALILEO && std::strcmp(gsv.sv_id[2], "08") == 0,
        "GAGSV: Galileo, an empty C/N0 mid-message does not shift the fields");
  check(parse(M8_GB1, gsv) && gsv.constellation == GSV_CONSTELLATION_BEIDOU, "GBGSV is Beidou");
  check(parse(M8_BD1, gsv) && gsv.constellation == GSV_CONSTELLATION_BEIDOU, "BDGSV is Beidou too");

  Counters n;
  n.begin_burst();
  for (const char *line : {M8_GP1, M8_GP2, M8_GP3, M8_GL1, M8_GL2, M8_GA1, M8_GA2, M8_GB1})
    n.feed(line);
  check(n.c[GSV_CONSTELLATION_GPS].count() == 11, "LEA-M8T burst: GPS 11");
  check(n.c[GSV_CONSTELLATION_GLONASS].count() == 7, "LEA-M8T burst: GLONASS 7");
  check(n.c[GSV_CONSTELLATION_GALILEO].count() == 6, "LEA-M8T burst: Galileo 6");
  check(n.c[GSV_CONSTELLATION_BEIDOU].count() == 3, "LEA-M8T burst: Beidou 3");
}

// The NEO-M10 capture from issue #9 (NMEA 4.10: one group per signal, trailing signalId),
// verbatim with its checksums. Expected per the issue: GP 9, GL 10, GA 7.
static void test_issue9_capture_with_signal_id() {
  static const char *const capture =
      "$GPGSV,3,1,09,10,23,294,32,12,41,226,30,13,48,232,28,15,35,189,27,1*62\r\n"
      "$GPGSV,3,2,09,17,32,056,16,19,43,099,24,20,15,163,17,23,18,259,32,1*65\r\n"
      "$GPGSV,3,3,09,24,87,199,36,1*50\r\n"
      "$GLGSV,2,1,06,65,58,275,32,66,23,331,33,72,36,195,16,74,59,048,29,1*70\r\n"
      "$GLGSV,2,2,06,75,58,268,31,83,23,044,27,1*70\r\n"
      "$GLGSV,1,1,04,73,12,066,,76,07,251,,82,07,354,,84,15,099,,0*7D\r\n"
      "$GAGSV,2,1,05,02,77,135,34,07,46,300,31,08,66,190,32,12,08,020,18,7*72\r\n"
      "$GAGSV,2,2,05,30,34,218,34,7*4E\r\n"
      "$GAGSV,1,1,02,10,06,042,,11,00,067,,0*76\r\n";
  // Split the way LineReader does: '\n' ends a line, '\r' is dropped.
  Counters n;
  n.begin_burst();
  int parsed = 0;
  std::string line;
  for (const char *p = capture; *p != '\0'; p++) {
    if (*p == '\r')
      continue;
    if (*p != '\n') {
      line += *p;
      continue;
    }
    GsvLine gsv;
    if (parse(line, gsv))
      parsed++;
    n.feed(line);
    line.clear();
  }
  check(parsed == 9, "issue #9: all nine lines parse (checksums good)");
  check(n.c[GSV_CONSTELLATION_GPS].count() == 9, "issue #9: GPS 9");
  check(n.c[GSV_CONSTELLATION_GLONASS].count() == 10, "issue #9: GLONASS 10");
  check(n.c[GSV_CONSTELLATION_GALILEO].count() == 7, "issue #9: Galileo 7");

  GsvLine gsv;
  check(parse("$GPGSV,3,3,09,24,87,199,36,1*50", gsv) && gsv.sv_in_view == 9 && std::strcmp(gsv.sv_id[0], "24") == 0 &&
            std::strcmp(gsv.sv_id[1], "1") == 0,
        "signalId lands in the second SV slot of a one-satellite message (the counter ignores it)");
}

static void test_bad_checksum() {
  GsvLine gsv;
  gsv.msg_num = 42;
  check(!parse("$GPGSV,3,1,11,02,47,295,33,05,12,040,26,10,22,315,30,12,71,138,41*7C", gsv),
        "checksum off by one bit is rejected");
  check(gsv.msg_num == 42, "a rejected line leaves the output untouched");
  check(!parse("$GPGSV,3,1,11,02,47,295,33,05,12,040,26,10,22,315,30,12,71,138,42*7D", gsv),
        "a corrupted payload byte is rejected");
  check(!parse("$GPGSV,1,1,00", gsv), "missing checksum is rejected");
  check(!parse("$GPGSV,1,1,00*7", gsv), "one-digit checksum is rejected");
  check(!parse("$GPGSV,1,1,00*79A", gsv), "three-character checksum is rejected");
  check(!parse("$GPGSV,1,1,00*G9", gsv), "non-hex checksum is rejected");
  check(parse("$GAGSV,2,2,06,15,21,104,31,26,58,151,37*66", gsv), "upper-case checksum accepted");
  check(parse("$GLGSV,2,1,07,65,30,047,30,66,62,128,36,67,28,207,25,75,15,329,*6c", gsv),
        "lower-case checksum accepted");
}

static void test_noise_before_dollar() {
  GsvLine gsv;
  check(parse(std::string("\x01\xff garbage ") + M8_GB1, gsv) && gsv.constellation == GSV_CONSTELLATION_BEIDOU &&
            gsv.sv_in_view == 3,
        "noise before '$' is skipped");
  std::string with_nul("xx");
  with_nul += '\0';
  with_nul += M8_GP1;
  check(parse(with_nul, gsv) && gsv.msg_num == 1, "a NUL in the noise before '$' is skipped");
  // A UBX frame (binary, may contain '$' = 0x24) followed by a sentence on the same line.
  std::string ubx("\xb5\x62\x01\x07\x24\x00", 6);
  check(parse(ubx + M8_GA2, gsv) && gsv.constellation == GSV_CONSTELLATION_GALILEO && gsv.msg_num == 2,
        "a binary UBX prefix containing '$' is skipped (last '$' wins)");
}

static void test_truncated() {
  GsvLine gsv;
  check(!parse("$GPGSV,3,1,11,02,47,2", gsv), "a line cut mid-sentence (no checksum) is rejected");
  check(!parse("$GPGSV,3,1,11,02,47,295,33,05,12,040,26,10,22,315,30,12,71,138,41*", gsv),
        "a line cut right after '*' is rejected");
  // Lost line end: the cut sentence runs into the next one; only the complete one counts.
  check(parse(std::string("$GPGSV,3,1,11,02,47,2") + M8_GP2, gsv) && gsv.msg_num == 2 &&
            std::strcmp(gsv.sv_id[0], "13") == 0,
        "a cut sentence followed by a complete one yields the complete one");
  std::string embedded_nul(M8_GP1);
  embedded_nul[20] = '\0';
  check(!parse(embedded_nul, gsv), "a NUL inside the sentence is rejected");
  check(!parse("", gsv), "an empty line is rejected");
  check(!parse("$", gsv), "a lone '$' is rejected");
}

static void test_non_gsv() {
  GsvLine gsv;
  check(!parse("$GPRMC,123519.00,A,4807.03800,N,01131.00000,E,0.010,,021226,,,A*7B", gsv),
        "RMC (good checksum) is not GSV");
  check(!parse("$GNGSV,1,1,01,01,10,100,30*54", gsv), "GN talker is not a constellation we count");
  check(!parse("$GQGSV,1,1,01,01,10,100,30*4B", gsv), "QZSS talker is not counted");
  check(!parse("$GPGSV*55", gsv), "GSV address with no fields is rejected");
}

static void test_short_last_message() {
  GsvLine gsv;
  // Three satellites in the last message (NMEA 4.0: nothing after the last block).
  check(parse(M8_GP3, gsv) && gsv.msg_num == 3 && std::strcmp(gsv.sv_id[0], "24") == 0 &&
            std::strcmp(gsv.sv_id[1], "25") == 0 && std::strcmp(gsv.sv_id[2], "29") == 0 && gsv.sv_id[3][0] == '\0',
        "3 slots: IDs in fields 4/8/12, field 16 absent -> \"\"");
  // Two satellites.
  check(parse(M8_GA2, gsv) && std::strcmp(gsv.sv_id[0], "15") == 0 && std::strcmp(gsv.sv_id[1], "26") == 0 &&
            gsv.sv_id[2][0] == '\0' && gsv.sv_id[3][0] == '\0',
        "2 slots: IDs in fields 4/8, the rest \"\"");
  // One satellite with a trailing signalId (NMEA 4.10).
  check(parse("$GAGSV,2,2,05,30,34,218,34,7*4E", gsv) && std::strcmp(gsv.sv_id[0], "30") == 0 &&
            std::strcmp(gsv.sv_id[1], "7") == 0 && gsv.sv_id[2][0] == '\0',
        "1 slot + signalId: the signalId is reported raw, gsv_sv_slots() limits it to 1");
  // Zero satellites in view: still a valid message, and the sensor must be able to read 0.
  Counters n;
  n.begin_burst();
  n.feed("$GPGSV,1,1,00*79");
  check(parse("$GPGSV,1,1,00*79", gsv) && gsv.sv_in_view == 0 && n.c[GSV_CONSTELLATION_GPS].has_count() &&
            n.c[GSV_CONSTELLATION_GPS].count() == 0,
        "0 in view: parsed, counted as 0");
  check(!parse("$GPGSV,1,,00*48", gsv), "empty message number is rejected");
}

int main() {
  test_lea_m8t_talkers();
  test_issue9_capture_with_signal_id();
  test_bad_checksum();
  test_noise_before_dollar();
  test_truncated();
  test_non_gsv();
  test_short_last_message();
  std::printf("%s: %d failure(s)\n", g_failures ? "FAILED" : "OK", g_failures);
  return g_failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
