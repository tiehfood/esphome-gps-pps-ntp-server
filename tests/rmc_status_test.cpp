// Host unit tests for gps_pps_time's RMC status reader and tracker (rmc_status.h).
//
//   clang++ -std=c++17 -Wall -Wextra -Werror -I components/gps_pps_time \
//       tests/rmc_status_test.cpp -o /tmp/rmc_status_test && /tmp/rmc_status_test

#include "rmc_status.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

using esphome::gps_pps_time::parse_rmc_status;
using esphome::gps_pps_time::RMC_STATUS_ACTIVE;
using esphome::gps_pps_time::RMC_STATUS_NONE;
using esphome::gps_pps_time::RMC_STATUS_VOID;
using esphome::gps_pps_time::RmcStatus;
using esphome::gps_pps_time::RmcStatusTracker;

static int g_failures = 0;

static void check(bool ok, const char *name) {
  std::printf("%s  %s\n", ok ? "PASS" : "FAIL", name);
  if (!ok)
    g_failures++;
}

/// Returns the parsed status, or RMC_STATUS_NONE when the line is rejected.
static RmcStatus status_of(const std::string &line) {
  RmcStatus out = RMC_STATUS_NONE;
  return parse_rmc_status(line.c_str(), line.size(), out) ? out : RMC_STATUS_NONE;
}

static void test_status() {
  check(status_of("$GNRMC,123519.00,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W,A,V*4D") == RMC_STATUS_ACTIVE,
        "valid A, NMEA 4.10 mode + navStatus fields after the status");
  check(status_of("$GPRMC,123519.00,V,,,,,,,230394,,,N,V*05") == RMC_STATUS_VOID,
        "valid V with empty position fields");
  check(status_of("$GPRMC,,A,,,*26") == RMC_STATUS_ACTIVE, "empty time field, status A");
}

static void test_talkers() {
  check(status_of("$GARMC,123519.00,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W,A*38") == RMC_STATUS_ACTIVE,
        "GA talker");
  check(status_of("$GLRMC,123519.00,A,4807.038,N,01131.000,E,0,0,230394,,,A*42") == RMC_STATUS_ACTIVE, "GL talker");
  check(status_of("$GQRMC,1,V,,,,,,,230394,,,N*6C") == RMC_STATUS_VOID, "GQ talker");
  check(status_of("$BDRMC,1,A,,*2A") == RMC_STATUS_ACTIVE, "BD talker");
  check(status_of("$GBRMC,1,A,,*29") == RMC_STATUS_ACTIVE, "GB talker");
  check(status_of("$GXRMC,123519.00,A,,*21") == RMC_STATUS_NONE, "unknown talker GX rejected");
}

static void test_rejects() {
  check(status_of("$GNRMC,123519.00,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W,A,V*4E") == RMC_STATUS_NONE,
        "bad checksum rejected");
  check(status_of("$GPRMC,123519.00,V,,,,,,,230394,,,N,V") == RMC_STATUS_NONE, "no checksum rejected");
  check(status_of("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47") == RMC_STATUS_NONE,
        "GGA is not RMC");
  check(status_of("$GPRMC,123519.00,AV,,,,*7F") == RMC_STATUS_NONE, "two-character status rejected");
  check(status_of("$GPRMC,123519.00,X,,*30") == RMC_STATUS_NONE, "status other than A/V rejected");
  check(status_of("") == RMC_STATUS_NONE, "empty line");
  check(status_of("GPRMC,123519.00,A,,*00") == RMC_STATUS_NONE, "no '$'");
}

static void test_truncated() {
  const std::string full = "$GNRMC,123519.00,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W,A,V*4D";
  bool any_accepted = false;
  for (size_t n = 0; n < full.size(); n++) {
    RmcStatus out = RMC_STATUS_NONE;
    if (parse_rmc_status(full.c_str(), n, out))
      any_accepted = true;
  }
  check(!any_accepted, "every proper prefix of a sentence is rejected");
  // A line with the tail of a lost sentence in front: the sentence starts at the last '$'.
  check(status_of("e,W,A*12$GPRMC,123519.00,V,,,,,,,230394,,,N,V*05") == RMC_STATUS_VOID,
        "noise before '$' skipped");
  // Embedded NUL.
  std::string with_nul = "$GPRMC,123519.00,V,,,,,,,230394,,,N,V*05";
  with_nul[10] = '\0';
  RmcStatus out = RMC_STATUS_NONE;
  check(!parse_rmc_status(with_nul.c_str(), with_nul.size(), out), "embedded NUL rejected");
}

static void test_out_unchanged() {
  RmcStatus out = RMC_STATUS_VOID;
  const std::string bad = "$GPRMC,123519.00,A,,*00";
  check(!parse_rmc_status(bad.c_str(), bad.size(), out) && out == RMC_STATUS_VOID, "rejected line leaves out alone");
}

static void test_tracker() {
  using E = RmcStatusTracker;
  const uint32_t N = RmcStatusTracker::REARM_ACTIVE_COUNT;
  RmcStatusTracker t;
  check(t.last() == RMC_STATUS_NONE && t.last_char() == '-' && t.active_count() == 0 && t.void_count() == 0 &&
            t.void_episode_count() == 0,
        "tracker starts empty");
  check(!t.on_pps_while_void(), "pulse before any RMC: no warning");
  t.on_status(RMC_STATUS_ACTIVE);
  check(!t.on_pps_while_void(), "pulse while last RMC is A: no warning");
  check(t.on_status(RMC_STATUS_VOID) == E::EVENT_NONE, "V: no event from on_status");
  check(t.on_pps_while_void(), "pulse after a V: one warning");
  check(!t.on_pps_while_void(), "further pulses in the episode: no repeat");
  t.on_status(RMC_STATUS_VOID);
  check(!t.on_pps_while_void(), "still V: no repeat");
  // A single A does not rearm, and the info comes only once A has held.
  bool info_early = false;
  for (uint32_t i = 0; i + 1 < N; i++)
    info_early |= t.on_status(RMC_STATUS_ACTIVE) != E::EVENT_NONE;
  check(!info_early, "fewer than N consecutive A: no info");
  t.on_status(RMC_STATUS_VOID);
  check(!t.on_pps_while_void(), "A run broken by V: warning stays latched");
  uint32_t infos = 0;
  for (uint32_t i = 0; i < N + 3; i++)
    infos += t.on_status(RMC_STATUS_ACTIVE) == E::EVENT_BACK_TO_ACTIVE;
  check(infos == 1, "N consecutive A after the warning: exactly one info");
  t.on_status(RMC_STATUS_VOID);
  check(t.on_pps_while_void(), "next episode after a held A warns again");
  check(t.last() == RMC_STATUS_VOID && t.last_char() == 'V', "last status V");
}

static void test_flapping() {
  // 60 alternating RMCs with a pulse after each: one warning, no info, 30 episodes counted.
  RmcStatusTracker t;
  uint32_t warns = 0, infos = 0;
  for (int i = 0; i < 60; i++) {
    infos += t.on_status(i % 2 == 0 ? RMC_STATUS_ACTIVE : RMC_STATUS_VOID) == RmcStatusTracker::EVENT_BACK_TO_ACTIVE;
    warns += t.on_pps_while_void();
  }
  check(warns == 1 && infos == 0, "flapping A/V: one warning, no info");
  check(t.void_episode_count() == 30, "flapping A/V: 30 V episodes counted");
}

int main() {
  test_status();
  test_talkers();
  test_rejects();
  test_truncated();
  test_out_unchanged();
  test_tracker();
  test_flapping();
  std::printf("%s: %d failure(s)\n", g_failures ? "FAILED" : "OK", g_failures);
  return g_failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
