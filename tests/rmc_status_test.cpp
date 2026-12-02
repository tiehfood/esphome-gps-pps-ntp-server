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
  RmcStatusTracker t;
  check(t.last() == RMC_STATUS_NONE && t.last_char() == '-' && t.active_count() == 0 && t.void_count() == 0,
        "tracker starts empty");
  check(t.on_status(RMC_STATUS_VOID, false) == E::EVENT_NONE, "V while PPS not locked: no event");
  check(t.on_status(RMC_STATUS_ACTIVE, false) == E::EVENT_NONE, "A without a prior warning: no event");
  check(t.on_status(RMC_STATUS_VOID, true) == E::EVENT_VOID_WHILE_LOCKED, "V while locked: one warning");
  check(t.on_status(RMC_STATUS_VOID, true) == E::EVENT_NONE && t.on_status(RMC_STATUS_VOID, true) == E::EVENT_NONE,
        "further V while locked: rate-limited, no repeat");
  check(t.on_status(RMC_STATUS_ACTIVE, true) == E::EVENT_BACK_TO_ACTIVE, "A after the warning: one info");
  check(t.on_status(RMC_STATUS_ACTIVE, true) == E::EVENT_NONE, "A again: no event");
  check(t.on_status(RMC_STATUS_VOID, true) == E::EVENT_VOID_WHILE_LOCKED, "next V episode warns again");
  check(t.last() == RMC_STATUS_VOID && t.last_char() == 'V', "last status V");
  check(t.active_count() == 3 && t.void_count() == 5, "counts: 3 A, 5 V since boot");
}

int main() {
  test_status();
  test_talkers();
  test_rejects();
  test_truncated();
  test_out_unchanged();
  test_tracker();
  std::printf("%s: %d failure(s)\n", g_failures ? "FAILED" : "OK", g_failures);
  return g_failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
