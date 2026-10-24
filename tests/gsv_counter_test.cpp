// Host unit tests for gps_pps_time's per-constellation satellite counter (issue #9).
//
//   clang++ -std=c++17 -Wall -Wextra -Werror -I components/gps_pps_time \
//       tests/gsv_counter_test.cpp -o /tmp/gsv_counter_test && /tmp/gsv_counter_test
//
// Since NMEA 4.10 a receiver emits one GSV group per signal, and field 3 of each group only
// counts that group's satellites. Reading field 3 of "whichever group came last" undercounted
// GLONASS 10 -> 4 and Galileo 7 -> 2 on a NEO-M10. The counter instead takes the union of the
// SV IDs a talker reports across one GSV burst.

#include "gsv_counter.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using esphome::gps_pps_time::GsvTalkerCounter;
using esphome::gps_pps_time::gsv_sv_slots;
using esphome::gps_pps_time::GsvBurstTracker;
using esphome::gps_pps_time::GSV_BURST_GAP_MS;

static int g_failures = 0;

static void check(bool ok, const char *name) {
  std::printf("%s  %s\n", ok ? "PASS" : "FAIL", name);
  if (!ok)
    g_failures++;
}

// Feeds one GSV sentence (without '$' and '*checksum') the way the component does: message
// number from field 2, satellites in view from field 3, and whatever sits in fields 4, 8, 12
// and 16 -- including a signalId that lands there when the message carries < 4 satellites.
static void feed(GsvTalkerCounter &counter, const char *sentence) {
  std::vector<std::string> fields;
  std::string cur;
  for (const char *p = sentence;; p++) {
    if (*p == ',' || *p == '\0') {
      fields.push_back(cur);
      cur.clear();
      if (*p == '\0')
        break;
    } else {
      cur += *p;
    }
  }
  const char *sv_ids[4];
  for (int i = 0; i < 4; i++) {
    size_t idx = 4 + 4 * i;
    sv_ids[i] = idx < fields.size() ? fields[idx].c_str() : "";
  }
  counter.add_message(std::atoi(fields[2].c_str()), std::atoi(fields[3].c_str()), sv_ids);
}

// Epoch 1 of the NEO-M10 capture in issue #9.
static void test_capture_epoch1() {
  GsvTalkerCounter gp, gl, ga;
  gp.begin_burst();
  gl.begin_burst();
  ga.begin_burst();
  feed(gp, "GPGSV,3,1,09,10,23,294,32,12,41,226,30,13,48,232,28,15,35,189,27,1");
  feed(gp, "GPGSV,3,2,09,17,32,056,16,19,43,099,24,20,15,163,17,23,18,259,32,1");
  feed(gp, "GPGSV,3,3,09,24,87,199,36,1");
  feed(gl, "GLGSV,2,1,06,65,58,275,32,66,23,331,33,72,36,195,16,74,59,048,29,1");
  feed(gl, "GLGSV,2,2,06,75,58,268,31,83,23,044,27,1");
  feed(gl, "GLGSV,1,1,04,73,12,066,,76,07,251,,82,07,354,,84,15,099,,0");
  feed(ga, "GAGSV,2,1,05,02,77,135,34,07,46,300,31,08,66,190,32,12,08,020,18,7");
  feed(ga, "GAGSV,2,2,05,30,34,218,34,7");
  feed(ga, "GAGSV,1,1,02,10,06,042,,11,00,067,,0");
  check(gp.has_count() && gp.count() == 9, "capture epoch 1: GPS 9");
  check(gl.has_count() && gl.count() == 10, "capture epoch 1: GLONASS 10 (6 tracked + 4 untracked)");
  check(ga.has_count() && ga.count() == 7, "capture epoch 1: Galileo 7 (5 tracked + 2 untracked)");
}

// "$GPGSV,3,3,09,24,87,199,36,1": one satellite, so field 8 holds signalId 1, not PRN 1.
static void test_signal_id_not_counted() {
  GsvTalkerCounter gp;
  gp.begin_burst();
  feed(gp, "GPGSV,3,1,09,10,23,294,32,12,41,226,30,13,48,232,28,15,35,189,27,1");
  feed(gp, "GPGSV,3,2,09,17,32,056,16,19,43,099,24,20,15,163,17,23,18,259,32,1");
  feed(gp, "GPGSV,3,3,09,24,87,199,36,1");
  check(gp.count() == 9, "trailing signalId is not counted as a satellite");
  check(gsv_sv_slots(3, 9) == 1, "slots: message 3 of a 9-satellite group carries 1");
  check(gsv_sv_slots(1, 9) == 4, "slots: a full message carries 4");
  check(gsv_sv_slots(2, 4) == 0, "slots: a message past the group's satellites carries 0");
  check(gsv_sv_slots(0, 9) == 0 && gsv_sv_slots(1, -1) == 0, "slots: bad input carries 0");
}

// Dual-band receivers (F9P, M9 L1+L5) report the same PRN in two signal groups.
static void test_dual_band_dedup() {
  GsvTalkerCounter gp;
  gp.begin_burst();
  feed(gp, "GPGSV,1,1,02,10,23,294,32,12,41,226,30,1");
  feed(gp, "GPGSV,1,1,02,10,23,294,28,12,41,226,27,7");
  check(gp.count() == 2, "same PRNs in two signal groups count once");
}

// This device emits GSV only every 30th fix: the count must hold between bursts.
static void test_count_persists_between_bursts() {
  GsvTalkerCounter gp;
  check(!gp.has_count(), "no count before any GSV");
  gp.begin_burst();
  feed(gp, "GPGSV,2,1,05,01,10,100,30,02,10,100,30,03,10,100,30,04,10,100,30,1");
  feed(gp, "GPGSV,2,2,05,05,10,100,30,1");
  check(gp.count() == 5, "count after the first burst");
  gp.begin_burst();
  check(gp.has_count() && gp.count() == 5, "count still readable after begin_burst, before new data");
  feed(gp, "GPGSV,1,1,03,07,10,100,30,08,10,100,30,09,10,100,30,1");
  check(gp.count() == 3, "new burst replaces the old set");
}

// Empty and non-numeric IDs are ignored rather than counted as PRN 0.
static void test_ignores_empty_and_garbage_ids() {
  // Two dual-band groups of two each: the field-3 floor is 2, so any accepted bad ID would
  // push the distinct count above it.
  GsvTalkerCounter gp;
  gp.begin_burst();
  const char *good[4] = {"10", "12", "", ""};
  const char *bad[4] = {"0", "x1", "", ""};
  const char *empty[4] = {"", "", "", ""};
  gp.add_message(1, 2, good);
  gp.add_message(1, 2, bad);
  gp.add_message(1, 1, empty);
  check(gp.count() == 2, "empty, zero and non-numeric IDs are not counted");
}

// NMEA 4.0 (LEA-M8T): GPGSV 2/2 fails its checksum and never reaches the counter. Field 3 of
// the message that did arrive still says 6, and the old field-3 read reported 6.
static void test_lost_message_does_not_undercount() {
  GsvTalkerCounter gp;
  gp.begin_burst();
  feed(gp, "GPGSV,2,1,06,01,10,100,30,02,10,100,30,03,10,100,30,04,10,100,30");
  check(gp.count() == 6, "a lost second message still reports field 3's 6");
}

// Dual-band: each signal group's field 3 is at most the true distinct count, so taking the
// max with field 3 never overcounts.
static void test_field3_floor_never_overcounts() {
  GsvTalkerCounter gp;
  gp.begin_burst();
  feed(gp, "GPGSV,1,1,02,10,23,294,32,12,41,226,30,1");
  feed(gp, "GPGSV,1,1,03,10,23,294,28,12,41,226,27,14,10,100,20,7");
  check(gp.count() == 3, "distinct 3 = max(field 3) 3, not 2 + 3");
}

// A new burst is recognised by a gap since the previous GSV message, not by "any other
// sentence": u-blox interleaves $GPTXT and our loop() can split one burst across iterations.
static void test_burst_tracker_gap() {
  GsvBurstTracker tracker;
  check(tracker.on_gsv(1000), "first GSV ever starts a burst");
  check(!tracker.on_gsv(1040), "next message 40 ms later is the same burst");
  check(!tracker.on_gsv(1040 + GSV_BURST_GAP_MS), "a gap of exactly the threshold is the same burst");
  const uint32_t second_burst = 1040 + GSV_BURST_GAP_MS + 1000;
  check(tracker.on_gsv(second_burst), "a second later starts a new burst");
  check(!tracker.on_gsv(second_burst + 120), "120 ms later is still the same burst");
  check(tracker.on_gsv(second_burst + 120 + 30000), "30 s later (GSV every 30th fix) starts a new burst");
}

// millis() wraps after ~49.7 days; the gap must be computed with unsigned arithmetic.
static void test_burst_tracker_wraps() {
  GsvBurstTracker tracker;
  tracker.on_gsv(0xFFFFFFF0u);
  check(!tracker.on_gsv(0x00000010u), "a 32 ms gap across the millis() wrap is the same burst");
}

int main() {
  test_lost_message_does_not_undercount();
  test_field3_floor_never_overcounts();
  test_burst_tracker_gap();
  test_burst_tracker_wraps();
  test_capture_epoch1();
  test_signal_id_not_counted();
  test_dual_band_dedup();
  test_count_persists_between_bursts();
  test_ignores_empty_and_garbage_ids();
  std::printf("%s: %d failure(s)\n", g_failures ? "FAILED" : "OK", g_failures);
  return g_failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
