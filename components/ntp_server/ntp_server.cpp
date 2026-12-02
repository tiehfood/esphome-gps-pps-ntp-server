#include "ntp_server.h"
#include "esphome/core/log.h"
#include "esphome/components/gps_pps_time/gps_pps_time.h"
#include "arp_wait.h"

#include <sys/time.h>
#include <algorithm>
#include <cerrno>
#include <cstring>
#include <new>

#ifdef USE_ESP_IDF
#include <unistd.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_timer.h>
#include <esp_heap_caps.h>
#include <atomic>
#include "esphome/components/ethernet/ethernet_component.h"
#include "esphome/components/ethernet/w5500_custom_spi.h"
#include <lwip/etharp.h>
#include <lwip/tcpip.h>
#include <esp_netif_net_stack.h>
#endif

namespace esphome {
namespace ntp_server {

static const char *const TAG = "ntp_server";

/// Offset between Unix epoch (1970) and NTP epoch (1900) in seconds
static const uint32_t NTP_UNIX_OFFSET = 2208988800UL;

/// NTP packet size
static const int NTP_PACKET_SIZE = 48;

/// Root dispersion budget, seconds. Reflects measured server-added error;
/// revise down once serving latency is fixed. Floor matches ntpd MINDISTANCE.
/// RFC 5905 s11.1: root dispersion BOUNDS our error against the reference clock. It does
/// NOT cover network path asymmetry -- that is the client's to discover, not ours to
/// declare. Every term below is measured on this device.
///
/// Serving from the system clock (gettimeofday path):
///   clock vs GPS        50 us  -- 7-day mean 5.0, worst daily extreme +/-41, and the
///                                 drift spike filter accepts up to 50
///   T2 stamping         21 us  -- vs the hardware INTn edge (MCPWM capture)
///   T3 prediction       23 us  -- vs the measured Sn_CR=SEND instant
///   timestamp grain     31 us  -- 2^-15 s
///   worst-case sum     125 us  -> 250 us with 2x margin
static const float ROOT_DISP_BASE_S = 0.000250f;

/// Serving from the PPS anchor. The system clock, and with it the adjtime sawtooth, is out
/// of the path entirely -- time comes from the GPS second boundary directly:
///   GPS PPS itself      ~0     -- ~30 ns RMS, tAcc measured at 19 ns
///   PPS edge capture     3 us  -- micros() in the ISR
///   extrapolation        5 us  -- residual drift between edges after the frequency term
///   T2 stamping         21 us  -- unchanged
///   T3 prediction       23 us  -- unchanged
///   timestamp grain      2 us  -- esp_timer resolution
///   worst-case sum      54 us  -> 100 us with a comparable margin
/// Still deliberately conservative: the wire-to-INTn latency inside the W5500 is not
/// measurable from here, and under-advertising makes us a falseticker.
static const float ROOT_DISP_ANCHOR_S = 0.000100f;
/// Dispersion growth per second since last PPS (~10ppm crystal).
static const float ROOT_DISP_RATE_S_PER_S = 10.0e-6f;
/// NTP short format is 16.16 fixed point; 1 LSB = 15.259us.
static const float NTP_SHORT_SCALE = 65536.0f;

// The send estimate's bounds, EWMA rate and re-seed rules live in send_estimator.h.
// The receive-admission thresholds (RX_STALL_MAX_US, RX_STALL_EDGE_MAX_AGE_US,
// RX_EDGE_LEAD_STRICT_US) live in rx_admission.h, alongside the pure functions that use them.

/// How long recv_task_() waits for an ARP entry to resolve before giving up and refusing the
/// request outright. lwIP's own ARP round trip is ~1.5 ms on this network; 20 ms is a wide
/// margin that still fits comfortably inside a task's own budget (this is not the main loop,
/// so there is no watchdog concern -- see .claude/CLAUDE.md).
static const int64_t ARP_WAIT_MAX_US = 20000;
/// Per-request diagnostics are published as the largest-magnitude value per window. Publishing
/// on every request put ~16 state messages/s through API and SSE at a 4 Hz client: outbound
/// load of exactly the kind that stalls the receive path.
static const uint32_t TELEMETRY_INTERVAL_MS = 10000;
/// UDP port answering CLK / REQ / NET while the diagnostics switch is on.
static const uint16_t DIAG_PORT = 12301;

#ifdef USE_ESP_IDF
/// Design A ("W5500 Short Interrupt Wait"): the driver's boot default (0xFFFF, ~1.748 ms,
/// chosen to avoid missing a quickly re-asserted interrupt on the NEGEDGE GPIO) versus the
/// shortened value this feature switches to (0x0FFF, ~109 us) -- see .claude/CLAUDE.md.
static const uint16_t W5500_INT_LEVEL_SHORT = 0x0FFF;
static const uint16_t W5500_INT_LEVEL_DEFAULT = 0xFFFF;
/// Design A'': every boot keeps the ESP-IDF driver's own 0xFFFF for at least this long before
/// the on-by-default policy is allowed to write 0x0FFF -- guarantees an OTA window if the short
/// wait ever wedges the receive path. See the plan's "A'' default-on" section
/// (docs/superpowers/plans/2026-09-09-p4-ntp-probe.md, pre-registered 2026-09-13). This is the
/// recovery path that replaced the 30-minute dead-man.
static const uint32_t SHORT_INT_WAIT_BOOT_DELAY_MS = 60000;  // 60 seconds
/// How often loop() re-reads INTLEVEL while short_wait_effective_ is true, to catch the ESP-IDF
/// driver silently restoring its own 0xFFFF default (e.g. after re-initialising the W5500) --
/// see int_level_still_short() in deadman.h. Also the retry interval for the deferred
/// boot-enable above, while it has not yet succeeded.
static const uint32_t INT_LEVEL_RECHECK_MS = 60000;  // 60 seconds

/// Design G ("NTP T2 Frame Start"), pre-registered 2026-09-21: corrects T2 from "frame fully
/// received" (design E's INTn edge, or the burst-start/gap-refined stamp if E is off) to "frame
/// arrival began" -- the SFD, which is where the P4 probe's GPS-referenced T1/T4 are stamped.
/// At 100 Mbps a bit takes 10 ns, so a byte takes 80 ns; the correction is
/// (frame length + FCS) x 80 ns. Deliberately excludes the 8-byte preamble, which precedes the
/// SFD and is not part of the frame's own on-wire duration.
static const uint32_t FRAME_START_NS_PER_BYTE = 80;
/// esp_eth's W5500 MAC driver never includes the 4-byte FCS in the `length` it hands upward --
/// verified against esp_eth_mac_w5500.c's own runt-frame guard, which checks
/// `copy_len >= ETH_MIN_PACKET_SIZE - ETH_CRC_LEN`, i.e. the length it is comparing is already
/// CRC-less. So the FCS must be added back here.
static const uint32_t FRAME_START_FCS_BYTES = 4;
/// Sanity ceiling on the correction itself, not just on `length`: a maximum-size 1522 B Ethernet
/// frame is (1522 + 4) x 80 ns = ~122 us. Anything asking for more than this means `length` is
/// corrupt (SPI glitch, truncated read, etc.) -- refuse rather than apply an implausible shift,
/// the same philosophy as design E's edge-gap bounds.
static const int32_t FRAME_START_MAX_CORRECTION_US = 130;

/// Design J ("NTP Chip Latency"), pre-registered 2026-09-21: corrects both served timestamps by
/// the W5500's own measured stamping latencies. Measured on this hardware by a GPS-referenced
/// one-way-leg method (design I, 2026-09-21) and validated size-independent across a 90-byte and
/// a 500-byte request (17.53 vs 16.83 us, and 55.93 vs 57.54 us respectively) -- see
/// docs/superpowers/plans/2026-09-09-p4-ntp-probe.md, "Design I -- RESULT". Values below are the
/// mean of the two sizes, as design J's own pre-registration specifies.
///
/// The chip signals reception (asserts INTn) this long AFTER the frame's last bit actually
/// arrived on the wire. T2 -- already moved to the frame's first bit by design G -- is still
/// late by this amount.
static const int32_t W5500_RX_STAMP_LATE_US = 17;
/// The reply's first bit leaves the wire this long AFTER the Sn_CR = SEND write that T3 is
/// stamped from. T3 is early by this amount.
static const int32_t W5500_TX_STAMP_EARLY_US = 57;
#endif

/// Encodes an NTPTimestamp into the 8-byte big-endian wire format used for every timestamp
/// field in an NTP packet. Shared so the post-write T3 patch (design B) writes byte-for-byte
/// the same encoding build_ntp_response_ uses for the transmit timestamp -- see
/// NTPServer::build_patch_t3_().
static void encode_ntp_timestamp_(const NTPTimestamp &ts, uint8_t out[8]) {
  out[0] = (ts.seconds >> 24) & 0xFF;
  out[1] = (ts.seconds >> 16) & 0xFF;
  out[2] = (ts.seconds >> 8) & 0xFF;
  out[3] = ts.seconds & 0xFF;
  out[4] = (ts.fraction >> 24) & 0xFF;
  out[5] = (ts.fraction >> 16) & 0xFF;
  out[6] = (ts.fraction >> 8) & 0xFF;
  out[7] = ts.fraction & 0xFF;
}

// ---- Platform-specific setup / loop ----

#ifdef USE_ESP_IDF

void NTPServer::setup() {
  ESP_LOGI(TAG, "Setting up NTP server on port %u...", this->port_);

  this->socket_fd_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (this->socket_fd_ < 0) {
    ESP_LOGE(TAG, "Failed to create UDP socket: %d", errno);
    this->mark_failed();
    return;
  }

  // Blocking socket, on purpose: recv_task_() parks in recvfrom() so T2 is
  // stamped the instant a packet arrives, not on the next poll of the shared
  // loop. No fcntl(O_NONBLOCK) here.

  struct sockaddr_in server_addr {};
  server_addr.sin_family = AF_INET;
  server_addr.sin_port = htons(this->port_);
  server_addr.sin_addr.s_addr = htonl(INADDR_ANY);

  if (bind(this->socket_fd_, (struct sockaddr *) &server_addr, sizeof(server_addr)) < 0) {
    ESP_LOGE(TAG, "Failed to bind UDP socket to port %u: %d", this->port_, errno);
    close(this->socket_fd_);
    this->socket_fd_ = -1;
    this->mark_failed();
    return;
  }

  // Install the receive-timestamp input-path hook: replaces esp_eth's default
  // stack_input (which the netif glue set up when esp_eth_start() ran, per
  // EthernetComponent::get_setup_priority() == WIFI, higher than our own
  // AFTER_CONNECTION -- ethernet setup() has already completed by the time we get
  // here). eth_input_hook_() stamps T2 before lwIP and before recv_task_() wakes.
  // If the netif isn't available for any reason, skip installing it entirely --
  // serving must keep working without this, at the previous precision only.
  if (ethernet::global_eth_component != nullptr) {
    this->eth_netif_ = ethernet::global_eth_component->get_esp_netif();
  }
  if (this->eth_netif_ != nullptr) {
    esp_err_t err = esp_eth_update_input_path(ethernet::global_eth_component->get_eth_handle(),
                                               &NTPServer::eth_input_hook_, this);
    if (err == ESP_OK) {
      ESP_LOGI(TAG, "Installed NTP receive-timestamp input-path hook");
    } else {
      ESP_LOGE(TAG, "Failed to install NTP input-path hook: %d", err);
      this->eth_netif_ = nullptr;
    }
  } else {
    ESP_LOGE(TAG, "Ethernet netif unavailable; NTP receive-timestamp hook not installed");
  }

  // Post-write T3 is a shipped default, like strict RX admission and the T2 corrections,
  // so it is registered here rather than only when a YAML switch turns it on. Without
  // this a config that omits the switch would serve a T3 ~21 us early at per-sample
  // sigma 7.14 us instead of 2.83 us, silently and with nothing in the logs to say so.
  // The switch, where present, still turns it off for A/Bs.
  this->set_post_write_t3(true);

  // RFC 5905 11.1: precision is max(resolution, read cost). Smallest non-zero
  // delta over repeated reads, as chrony does.
  uint32_t best_us = UINT32_MAX;
  for (int i = 0; i < 100; i++) {
    struct timeval a, b;
    gettimeofday(&a, nullptr);
    gettimeofday(&b, nullptr);
    int32_t d = static_cast<int32_t>((b.tv_sec - a.tv_sec) * 1000000 + (b.tv_usec - a.tv_usec));
    if (d > 0 && static_cast<uint32_t>(d) < best_us)
      best_us = static_cast<uint32_t>(d);
  }
  if (best_us == UINT32_MAX)
    best_us = 1;
  int8_t p = -20;
  while (p < 0 && (1.0f / static_cast<float>(1u << -p)) < (best_us / 1000000.0f))
    p++;
  this->precision_ = p;

  // Same measurement for the PPS-anchor path. It reads esp_timer_get_time() -- IRAM,
  // lock-free -- instead of gettimeofday(), which takes s_time_lock. Measured separately
  // because the two paths have genuinely different resolution and RFC 5905 11.1 asks for
  // the cost of the clock we actually read.
  uint32_t best_anchor_us = UINT32_MAX;
  for (int i = 0; i < 100; i++) {
    const int64_t a2 = esp_timer_get_time();
    const int64_t b2 = esp_timer_get_time();
    const int32_t d = static_cast<int32_t>(b2 - a2);
    if (d > 0 && static_cast<uint32_t>(d) < best_anchor_us)
      best_anchor_us = static_cast<uint32_t>(d);
  }
  if (best_anchor_us == UINT32_MAX)
    best_anchor_us = 1;
  int8_t pa = -20;
  while (pa < 0 && (1.0f / static_cast<float>(1u << -pa)) < (best_anchor_us / 1000000.0f))
    pa++;
  this->precision_anchor_ = pa;

  ESP_LOGI(TAG, "NTP server listening on port %u (clock read %uus precision %d; anchor %uus precision %d)",
           this->port_, (unsigned) best_us, this->precision_, (unsigned) best_anchor_us, this->precision_anchor_);

  // Post-write T3 is on by default since 2026-09-11. Pre-registered A/B: per-sample offset sigma
  // 7.14 -> 2.83 us with no checksum errors at a client. A follow-up showed its +10 us offset
  // shift is the removal of the estimate path's ~21 us early T3. Registering it only sets the
  // fork's callback; until time is synchronized the callback declines and the estimate path's T3
  // is sent. The "NTP Post-Write T3" switch can still turn it off for A/Bs.
  this->set_post_write_t3(true);

  // Serving moves off the shared loop entirely: Application::loop() sleeps out a
  // 16ms loop_interval_ between component polls, so stamping T2 there adds a mean
  // ~4.4ms queueing delay to BOTH T2 and T3. That shifts the client's computed
  // offset by the full delay (not half -- see the plan's RFC 5905 s8 algebra) and
  // leaves round-trip delay untouched, so no client can detect or filter it.
  //
  // Core 1: ESPHome's main task is pinned to core 0 (CONFIG_ESP_MAIN_TASK_AFFINITY_CPU0),
  // so this task can never preempt gps_pps_time's apply_pps_correction_() between its
  // gettimeofday() and micros() reads -- preemption there would inflate
  // elapsed_since_edge_us and inject a spurious drift measurement, undoing the ISR fix.
  // Priority 7, below lwIP's task at 18 (CONFIG_LWIP_TCPIP_TASK_PRIO): Espressif's
  // guidance is that tasks doing socket I/O run below the TCP/IP task.
  xTaskCreatePinnedToCore(&NTPServer::recv_task_, "ntp_recv", 4096, this, 7, nullptr, 1);
}

void NTPServer::loop() {
  // Design A'' deferred boot-enable: the recovery path that replaced the 30-minute dead-man.
  // Every boot keeps the driver's own 0xFFFF for at least SHORT_INT_WAIT_BOOT_DELAY_MS,
  // guaranteeing an OTA window before the on-by-default policy can write 0x0FFF. Only applied
  // once the ESP-IDF driver has itself written INTLEVEL (w5500_driver_int_level() != 0), so
  // this can never race the driver's own init. Retried at most once per INT_LEVEL_RECHECK_MS,
  // sharing int_level_recheck_ms_ with the steady-state re-check below -- the two conditions
  // are mutually exclusive (this one only fires while not yet effective).
  if (this->short_int_wait_policy_ && !this->short_wait_effective_ &&
      millis() >= SHORT_INT_WAIT_BOOT_DELAY_MS && ethernet::w5500_driver_int_level() != 0 &&
      static_cast<int32_t>(millis() - this->int_level_recheck_ms_) >= 0) {
    this->int_level_recheck_ms_ = millis() + INT_LEVEL_RECHECK_MS;
    this->set_short_int_wait(true);  // logs its own INFO/WARN; see set_short_int_wait()
  }

  // Design A guard: the ESP-IDF driver can re-initialise the W5500 (e.g. after a link-recovery
  // event) and silently restore INTLEVEL to its own 0xFFFF default -- see .claude/CLAUDE.md risk
  // note. short_wait_effective_ was set once at the original write, so without this it would
  // keep gating rx_admission()'s fresh-burst relaxation on a re-assertion window that no longer
  // exists in hardware. Main task only; recv_task_() only reads the flag.
  if (this->short_wait_effective_ &&
      static_cast<int32_t>(millis() - this->int_level_recheck_ms_) >= 0) {
    this->int_level_recheck_ms_ = millis() + INT_LEVEL_RECHECK_MS;
    uint16_t readback = 0;
    const bool read_ok = ethernet::w5500_read_int_level(&readback);
    this->last_int_level_readback_ = read_ok ? readback : 0;
    if (!int_level_still_short(read_ok, readback)) {
      if (this->short_int_wait_policy_) {
        // The driver re-initialised the W5500 and silently restored its own 0xFFFF default --
        // re-apply the on-by-default policy instead of leaving it off until the next boot. At
        // most one attempt per re-check interval (this guard's own cadence), so a persistently
        // wedged register cannot busy-loop here.
        const bool rewrite_ok = ethernet::w5500_write_int_level(W5500_INT_LEVEL_SHORT);
        uint16_t reapplied = 0;
        const bool reapplied_ok = rewrite_ok && ethernet::w5500_read_int_level(&reapplied);
        this->last_int_level_readback_ = reapplied_ok ? reapplied : 0;
        if (reapplied_ok && reapplied == W5500_INT_LEVEL_SHORT) {
          this->short_wait_effective_ = true;
          ESP_LOGI(TAG, "INTLEVEL was reset to 0x%04X by the driver; re-applied the short wait (0x%04X)",
                   readback, reapplied);
        } else {
          this->short_wait_effective_ = false;
          ESP_LOGW(TAG, "INTLEVEL is 0x%04X, not the short wait: edge-aware admission disabled",
                   readback);
        }
      } else {
        this->short_wait_effective_ = false;
        ESP_LOGW(TAG, "INTLEVEL is 0x%04X, not the short wait: edge-aware admission disabled",
                 readback);
      }
    }
  }

  // Nothing to do on the request path itself: recv_task_() serves every request on
  // its own task, blocked in recvfrom(). Diagnostics are recorded there and in the driver
  // task, and published here -- publishing is an ESPHome API call, only safe from this
  // main-thread loop() -- once per TELEMETRY_INTERVAL_MS as the window's worst case.
  this->refresh_arp_entries_();
  this->diag_serve_();

  if (this->arp_primes_pending_) {
    this->arp_primes_pending_ = false;
    if (this->arp_primes_sensor_ != nullptr)
      this->arp_primes_sensor_->publish_state(this->arp_primes_);
  }

  const uint32_t now_ms = millis();
  if (now_ms - this->telemetry_last_ms_ < TELEMETRY_INTERVAL_MS)
    return;
  this->telemetry_last_ms_ = now_ms;

  int32_t v;
  if (this->t3_error_win_.take(v) && this->t3_error_sensor_ != nullptr)
    this->t3_error_sensor_->publish_state(v);
  if (this->int_lead_win_.take(v) && this->int_lead_sensor_ != nullptr)
    this->int_lead_sensor_->publish_state(v);
  if (this->rx_stamp_gap_win_.take(v) && this->rx_stamp_gap_sensor_ != nullptr)
    this->rx_stamp_gap_sensor_->publish_state(v);
  if (this->hook_latency_win_.take(v) && this->hook_latency_sensor_ != nullptr)
    this->hook_latency_sensor_->publish_state(v);
  if (this->refused_sensor_ != nullptr)
    this->refused_sensor_->publish_state(this->refused_.load(std::memory_order_relaxed));
  if (this->arp_waits_sensor_ != nullptr)
    this->arp_waits_sensor_->publish_state(this->arp_waits_.load(std::memory_order_relaxed));

  const ethernet::W5500CmdStats cmd = ethernet::w5500_take_cmd_stats();
  if (this->w5500_cmd_retries_sensor_ != nullptr)
    this->w5500_cmd_retries_sensor_->publish_state(cmd.retried);
  if (this->w5500_cmd_max_sensor_ != nullptr && cmd.commands > 0)
    this->w5500_cmd_max_sensor_->publish_state(cmd.max_us);
  if (cmd.overlaps > 0)
    ESP_LOGD(TAG, "W5500 Sn_CR: %u commands, %u retried, max %u us, %u overlapping", (unsigned) cmd.commands,
             (unsigned) cmd.retried, (unsigned) cmd.max_us, (unsigned) cmd.overlaps);
}

void NTPServer::recv_task_(void *param) {
  auto *self = static_cast<NTPServer *>(param);
  uint8_t buffer[NTP_PACKET_SIZE];
  uint8_t response[NTP_PACKET_SIZE];

  while (true) {
    struct sockaddr_in client_addr {};
    socklen_t client_len = sizeof(client_addr);

    int received = recvfrom(self->socket_fd_, buffer, sizeof(buffer), 0,
                            (struct sockaddr *) &client_addr, &client_len);
    // T2 fallback: stamped the instant recvfrom() returns -- this replaces the
    // shared-loop poll and is the entire reason this task exists. Overridden below
    // if the input-path hook already stamped this same request earlier.
    NTPTimestamp receive_ts = self->get_ntp_timestamp_();

    if (received < 0) {
      // Back off. If the socket goes permanently bad (EBADF) an unguarded
      // continue would spin this task forever and peg core 1.
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }
    if (received < NTP_PACKET_SIZE)
      continue;  // runt packet -- drop, keep serving

    // The client's own transmit timestamp (bytes 40-47) plus its source IP/port is exactly
    // what eth_input_hook_() keyed its ring entry on -- it saw this same request arrive,
    // before lwIP, before this task woke. Both fields are already network-order, matching the
    // raw bytes the hook copied out of the frame, so no ntohs()/ntohl() is needed here.
    HookInfo hook;
    const int64_t lookup_now_us = esp_timer_get_time();
    const bool hook_hit = self->hook_lookup_(&buffer[40], client_addr.sin_addr.s_addr,
                                             client_addr.sin_port, lookup_now_us, &hook);
    int32_t hook_latency_us = -1;
    if (hook_hit) {
      receive_ts = self->hook_to_ntp_timestamp_(hook.t);
      // Diagnostic only: how much later this task observed the same request vs. the hook.
      // Recorded here, published by loop() -- ESPHome's API is not task-safe from here.
      hook_latency_us = static_cast<int32_t>(esp_timer_get_time() - hook.t);
      self->hook_latency_win_.add(hook_latency_us);
    }

    // No ESP_LOGD/publish_state here: ESPHome's logger and API are not task-safe
    // from a non-main task. Drop silently rather than working around it.
    if (!self->is_time_synchronized_())
      continue;

    const bool diagnostics = self->diagnostics_;
    DiagRecord diag{};
    if (diagnostics) {
      diag.t2_us = hook_hit ? hook.t : esp_timer_get_time();
      memcpy(diag.client_tx, &buffer[40], sizeof(diag.client_tx));
      diag.flags = hook_hit ? DIAG_HOOK_HIT : 0;
      if (hook_hit && hook.t2_from_edge)
        diag.flags |= DIAG_INT_EDGE_T2;
      if (hook_hit && hook.t2_from_frame_start)
        diag.flags |= DIAG_T2_FRAME_START;
      if (hook_hit && hook.t2_chip_latency)
        diag.flags |= DIAG_CHIP_LATENCY_T2;
      diag.int_lead_us = hook_hit ? hook.int_lead_us : -1;
      diag.rx_gap_us = hook_hit ? hook.rx_gap_us : -1;
      diag.hook_latency_us = hook_latency_us;
      diag.rx_rsr = hook_hit ? hook.rx_rsr : -1;
      diag.frame_len = hook_hit ? hook.frame_len : -1;
      diag.send_us = -1;
      diag.sendto_us = -1;
      diag.lock_wait_us = -1;
      diag.estimate_us = self->send_estimator_.estimate();
      diag.arp_wait_us = -1;  // not evaluated yet
      diag.refuse_reason = REFUSE_NONE;
      diag.send_class = -1;
      diag.tx_write_start_us = -1;
      diag.tx_write_end_us = -1;
      diag.patched = 0;
      diag.patch_to_send_us = -1;
      diag.patch_pred_us = -1;
      diag.t3_calc_to_t0_us = -1;
      diag.sendok_interval_us = -1;
    }

    // ---- Admission: hook miss, or an INTn edge that is stale/missing (rx_admission.h) ----
    // A stale/missing edge means T2 is unverifiable or was late by up to ~100 ms; a hook miss
    // (only possible when the hook IS installed -- eth_netif_ != nullptr) means this exact
    // request never crossed the input-path hook, so its T2 fallback could be minutes old (a
    // repeated or all-zero client transmit field hitting a stale ring entry, or T2 stamped only
    // on this task's own recvfrom() return). No reply beats a wrong one; clients retry.
    uint8_t refuse_reason = REFUSE_NONE;
    if (self->eth_netif_ != nullptr && !hook_hit) {
      refuse_reason = REFUSE_HOOK_MISS;
    } else if (hook_hit) {
      const int32_t queued = queued_behind_bytes(hook.rx_rsr, hook.frame_len);
      const RxVerdict verdict = rx_admission(hook.capture_armed, hook.edge_usable, hook.lead_us,
                                             self->strict_rx_admission_, self->short_wait_effective_, queued,
                                             hook.rx_gap_us);
      if (verdict == RxVerdict::OLD_EDGE)
        refuse_reason = REFUSE_OLD_EDGE;
      else if (verdict == RxVerdict::NO_EDGE)
        refuse_reason = REFUSE_NO_EDGE;
    }
    if (refuse_reason != REFUSE_NONE) {
      self->refused_.fetch_add(1, std::memory_order_relaxed);
      if (diagnostics) {
        diag.flags |= DIAG_REFUSED;
        if (refuse_reason == REFUSE_OLD_EDGE || refuse_reason == REFUSE_NO_EDGE)
          diag.flags |= DIAG_RX_STALLED;
        diag.refuse_reason = refuse_reason;
        self->diag_record_(diag);
      }
      continue;
    }

    // Remember who asked, so loop() can keep their ARP entry warm. Plain store only --
    // no lwIP calls from this task beyond the socket API.
    self->note_arp_client_(client_addr.sin_addr.s_addr);

    // ---- ARP resolution ----
    // sendto() would otherwise queue the reply behind an ARP round trip (~1.5 ms) if lwIP has
    // no entry for the next hop, and the SEND stamp read afterwards could then belong to the
    // ARP request rather than our reply -- silently mislearning the T3 estimate (confirmed on
    // the live device 2026-09-11). Wait for it to resolve (or give up) BEFORE the reply is
    // built, so T3 is computed after any wait and pays no accuracy cost.
    int32_t arp_wait_us = -1;
    if (self->eth_netif_ != nullptr) {
      auto *netif = static_cast<struct netif *>(esp_netif_get_netif_impl(self->eth_netif_));
      if (netif != nullptr) {
        const uint32_t our_ip = netif_ip4_addr(netif)->addr;
        const uint32_t netmask = netif_ip4_netmask(netif)->addr;
        const uint32_t gateway = netif_ip4_gw(netif)->addr;
        const uint32_t hop = next_hop_ipv4(client_addr.sin_addr.s_addr, our_ip, netmask, gateway);
        // hop == 0: off-subnet client with no gateway configured -- nothing sensible to
        // resolve, and refusing every such request would be worse than the rare ARP stall.
        if (hop != 0) {
          ip4_addr_t hop_ip;
          hop_ip.addr = hop;
          auto lookup = [netif, &hop_ip]() {
            LOCK_TCPIP_CORE();
            struct eth_addr *eth_ret = nullptr;
            const ip4_addr_t *ip_ret = nullptr;
            const bool ok = etharp_find_addr(netif, &hop_ip, &eth_ret, &ip_ret) >= 0;
            UNLOCK_TCPIP_CORE();
            return ok;
          };
          auto query = [netif, &hop_ip]() {
            LOCK_TCPIP_CORE();
            etharp_query(netif, &hop_ip, nullptr);
            UNLOCK_TCPIP_CORE();
          };
          // Never sleeps with the core lock held: the tcpip thread needs it to process the
          // ARP reply. FREERTOS_HZ is 1000, so vTaskDelay(1) is exactly 1 ms.
          const ArpWaitResult res =
              wait_for_arp(lookup, query, []() { vTaskDelay(1); },
                           []() { return esp_timer_get_time(); }, ARP_WAIT_MAX_US);
          arp_wait_us = res.waited_us;
          if (res.missed)
            self->arp_waits_.fetch_add(1, std::memory_order_relaxed);
          if (!res.resolved) {
            self->refused_.fetch_add(1, std::memory_order_relaxed);
            if (diagnostics) {
              diag.flags |= DIAG_REFUSED | DIAG_ARP_MISS;
              diag.arp_wait_us = arp_wait_us;
              diag.refuse_reason = REFUSE_ARP_UNRESOLVED;
              self->diag_record_(diag);
            }
            continue;
          }
          if (res.missed && diagnostics)
            diag.flags |= DIAG_ARP_MISS;
        }
      }
    }
    if (diagnostics)
      diag.arp_wait_us = arp_wait_us;

    if (diagnostics) {
      // How contended lwIP's core lock is right now -- sendto() has to take it too. Probed
      // before the reply is built, so a wait here happens before T3 is computed and cannot leak
      // into the served timestamp. The lock is not recursive: it must not be held into sendto().
      const int64_t lock_start_us = esp_timer_get_time();
      LOCK_TCPIP_CORE();
      diag.lock_wait_us = static_cast<int32_t>(esp_timer_get_time() - lock_start_us);
      UNLOCK_TCPIP_CORE();
    }

    self->build_ntp_response_(buffer, response, receive_ts);

    ethernet::W5500SendStamp before = ethernet::w5500_send_stamp();
    int64_t t0 = esp_timer_get_time();
    // Design C ("T3-computation gap" diagnostic): how much earlier the estimate path's T3 read
    // its clock than this t0 -- see NTPServer::last_t3_clock_read_us_.
    if (diagnostics)
      diag.t3_calc_to_t0_us = static_cast<int32_t>(t0 - self->last_t3_clock_read_us_);
    sendto(self->socket_fd_, response, NTP_PACKET_SIZE, 0,
           (struct sockaddr *) &client_addr, client_len);
    int64_t t_after = esp_timer_get_time();
    int32_t dur = static_cast<int32_t>(t_after - t0);

    // T3 was written as build time + the send estimate, a prediction. The W5500 was actually
    // told to transmit when the driver wrote Sn_CR = SEND: measure how wrong it was and learn --
    // but only when that SEND is provably OUR reply (frame_class == NTP). A SEND for some other
    // frame (an ARP request queued behind ours, for instance) would mislearn the estimate in
    // either direction, and there is no way to retroactively tell how long ours actually took.
    ethernet::W5500SendStamp after = ethernet::w5500_send_stamp();
    SendEstimator::Result learned = SendEstimator::Result::IGNORED;
    int32_t actual_us = -1;
    bool send_not_ntp = false;
    int32_t patch_pred_used_us = -1;  // design B: the patch-delay estimate this reply's T3 used
    // Design H ("SEND->wire latency", measurement only): -1 unless this SEND is provably our own
    // reply AND its SEND_OK was actually observed (see W5500SendStamp::sendok_seq).
    int32_t sendok_interval_us = -1;
    if (after.seq != before.seq) {
      if (after.frame_class == ethernet::W5500_FC_NTP) {
        // Time from t0 to the Sn_CR = SEND write -- NOT how long sendto() took to return, which
        // is strictly later and made the estimate over-predict by ~180 us.
        actual_us = static_cast<int32_t>(after.send_cmd_us - static_cast<uint32_t>(t0));
        if (actual_us > 0 && actual_us < SendEstimator::US_MAX)
          self->t3_error_win_.add(actual_us - self->send_estimator_.estimate());
        learned = self->send_estimator_.learn(actual_us, t0);
        if (after.sendok_seq == after.seq)
          sendok_interval_us = static_cast<int32_t>(after.sendok_us - after.send_cmd_us);
        // Design B: learn the patch-callback-to-SEND delay from this SEND, but only when it was
        // actually patched -- an unpatched SEND (feature off, or this frame was not recognised
        // by plan_ntp_tx_patch()) says nothing about that interval.
        if (after.patched != 0 && after.patch_us != 0) {
          const int32_t patch_to_send_us = static_cast<int32_t>(after.send_cmd_us - after.patch_us);
          // Keep the estimate this reply's patched T3 actually used (before learning from it), so
          // the diagnostics measure the real prediction error rather than one shrunk by the update.
          patch_pred_used_us = self->patch_delay_.estimate();
          self->patch_delay_.learn(patch_to_send_us);
        }
      } else {
        send_not_ntp = true;
      }
    } else {
      // No SEND happened at all this round: fall back to learning from the sendto() duration,
      // under the same bounds. Deliberately NOT used when a SEND happened but for the wrong
      // frame, or was out of SendEstimator's accepted range -- either way it says nothing about
      // how long our own reply took to go out.
      self->send_estimator_.learn_fallback(dur);
    }

    if (diagnostics) {
      diag.send_us = actual_us;
      diag.sendto_us = dur;
      diag.sendok_interval_us = sendok_interval_us;
      diag.send_class = (after.seq != before.seq) ? static_cast<int8_t>(after.frame_class) : -1;
      // TX-buffer-write split: only meaningful when this SEND is provably our own reply and
      // the SPI callback actually measured it (both 0 means the recorder was off for that write).
      if (after.seq != before.seq && after.frame_class == ethernet::W5500_FC_NTP &&
          after.txbuf_start_us != 0 && after.txbuf_end_us != 0) {
        diag.tx_write_start_us = static_cast<int32_t>(after.txbuf_start_us - static_cast<uint32_t>(t0));
        diag.tx_write_end_us = static_cast<int32_t>(after.txbuf_end_us - static_cast<uint32_t>(t0));
      }
      // Design B fields: only meaningful for a SEND provably this reply's own.
      if (after.seq != before.seq && after.frame_class == ethernet::W5500_FC_NTP && after.patched != 0) {
        diag.patched = 1;
        diag.patch_to_send_us = (after.patch_us != 0) ? static_cast<int32_t>(after.send_cmd_us - after.patch_us) : -1;
        diag.patch_pred_us = patch_pred_used_us;
      }
      if (send_not_ntp)
        diag.flags |= DIAG_SEND_NOT_NTP;
      if (actual_us >= SendEstimator::US_MAX || dur >= SendEstimator::US_MAX)
        diag.flags |= DIAG_SEND_LONG;
      if (learned == SendEstimator::Result::RESEEDED)
        diag.flags |= DIAG_RESEEDED;
      if (learned == SendEstimator::Result::IGNORED && after.seq == before.seq)
        diag.flags |= DIAG_FALLBACK;
      self->diag_record_(diag);
    }
  }
}

esp_err_t NTPServer::eth_input_hook_(esp_eth_handle_t eth_handle, uint8_t *buffer, uint32_t length, void *priv) {
  // First line, nothing before it: this is as close to "frame arrived" as the W5500
  // driver gives us.
  int64_t t = esp_timer_get_time();

  auto *self = static_cast<NTPServer *>(priv);

  // Identify an NTP request without touching anything but `buffer`/`length`, and
  // bounds-check at every step -- this callback sits in the path of EVERY received
  // frame, NTP or not, and runs in the W5500 driver's own task: no ESP_LOGx, no
  // publish_state, no blocking, no allocation, no gettimeofday() here.
  //
  // Ethernet header (14B): dst MAC(6) src MAC(6) EtherType(2) @12.
  // IPv4 header starts @14; low nibble of the version/IHL byte @14 is the header
  // length in 32-bit words (min 5 = 20B); protocol @14+9 must be UDP (17).
  // UDP header (8B) starts @14+IHL*4; destination port @+2; payload @+8.
  // NTP transmit timestamp (the client's own, echoed back to us) is payload[40..47].
  static const uint32_t ETH_HDR_LEN = 14;
  static const uint32_t MIN_IPV4_HDR_LEN = 20;
  static const uint32_t UDP_HDR_LEN = 8;
  static const uint16_t ETHERTYPE_IPV4 = 0x0800;
  static const uint8_t IPV4_PROTOCOL_UDP = 17;

  if (length >= ETH_HDR_LEN + MIN_IPV4_HDR_LEN) {
    uint16_t ethertype = (static_cast<uint16_t>(buffer[12]) << 8) | buffer[13];
    if (ethertype == ETHERTYPE_IPV4) {
      uint8_t ihl = buffer[ETH_HDR_LEN] & 0x0F;
      uint32_t ip_hdr_len = static_cast<uint32_t>(ihl) * 4;
      uint32_t udp_offset = ETH_HDR_LEN + ip_hdr_len;
      if (ihl >= 5 && length >= udp_offset + UDP_HDR_LEN && buffer[ETH_HDR_LEN + 9] == IPV4_PROTOCOL_UDP) {
        uint16_t dst_port = (static_cast<uint16_t>(buffer[udp_offset + 2]) << 8) | buffer[udp_offset + 3];
        uint32_t ntp_offset = udp_offset + UDP_HDR_LEN;
        // The port the socket is actually bound to, not a hard-coded 123: recv_task_() refuses any
        // request the hook did not record, so a mismatch here would refuse every request.
        if (dst_port == self->port_ && length >= ntp_offset + NTP_PACKET_SIZE) {
          // Phase 3 Step 3: stamp T2 at the Sn_RX_RSR read rather than here, after the
          // frame has been clocked over SPI. Measured gap 287 +/- 16 us; a one-sided T2
          // shift costs half in client-visible offset, so this recovers ~144 us.
          //
          // micros() and esp_timer_get_time() share a timebase, so the difference is
          // valid; t - gap reconstructs the earlier instant in 64-bit without exposing
          // the 32-bit wrap. Only trusted when the stamp provably belongs to THIS frame
          // (exactly one payload read since that Sn_RX_RSR) and the gap is sane --
          // otherwise fall back to stamping here, which is never worse than before.
          int64_t t2 = t;
          ethernet::W5500RxStamps st = ethernet::w5500_rx_stamps();
          // The W5500 asserted INTn before any of this: hardware timestamp vs our stamp.
          // Normally 3-25 us (GPIO ISR plus driver task wake). When the receive path stalls,
          // the burst starts up to ~100 ms after the edge, T2 is that late, and rx_admission()
          // in recv_task_() refuses the request. capture_armed/edge_usable/lead_us are the raw
          // measurement; the admission verdict itself is computed later, against whatever
          // set_strict_rx_admission() is set to AT REQUEST TIME, not now.
          HookInfo info;
          ethernet::W5500IntStamp ist = ethernet::w5500_int_stamp();
          info.capture_armed = ist.seq != 0;
          const RxEdgeEval edge_eval = evaluate_rx_edge(ist.seq, ist.edge_us, st.burst_start_us);
          info.edge_usable = edge_eval.edge_usable;
          info.lead_us = edge_eval.lead_us;
          if (edge_eval.edge_usable) {
            self->int_lead_win_.add(edge_eval.lead_us);
            info.int_lead_us = edge_eval.lead_us;
          }

          if (st.size_read_us != 0 && st.payloads_since_size_read == 1) {
            // Diagnostic only: what Sn_RX_RSR reported at this frame's arrival, and our own
            // frame length -- rx_rsr > frame_len means another frame was already queued behind
            // ours in the W5500's RX buffer when it arrived.
            info.rx_rsr = static_cast<int32_t>(st.size_value);
            info.frame_len = static_cast<int32_t>(length);
            uint32_t stamp = st.size_read_us;
            // Earlier still: the interrupt-service transaction that opened this burst.
            // Requires a plausible lead, so a stale or misdetected burst start cannot
            // back-date T2 by an arbitrary amount.
            if (st.burst_start_us != 0) {
              int32_t lead = static_cast<int32_t>(st.size_read_us - st.burst_start_us);
              if (lead > 0 && lead < 1000)
                stamp = st.burst_start_us;
            }

            int32_t gap = static_cast<int32_t>(static_cast<uint32_t>(t) - stamp);
            if (gap > 0 && gap < 20000) {
              t2 = t - gap;
              self->rx_stamp_gap_win_.add(gap);
              info.rx_gap_us = gap;
            }
          }

          // Design E ("NTP INT Edge T2"), pre-registered 2026-09-17: prefer the INTn hardware
          // edge over whatever t2 is at this point (raw hook stamp or burst-start-refined).
          // Reconstructed the same wrap-safe way as the gap refinement just above -- directly
          // from `t` (this call's own 64-bit reading), never from the burst-start value -- so it
          // applies regardless of whether that refinement above fired. Guarded on:
          //   - edge_usable and a sane, tight lead (reuses RX_EDGE_LEAD_STRICT_US, the strict
          //     admission threshold -- not a new magic number);
          //   - the edge not already spent on an earlier frame in this same read burst
          //     (last_int_edge_seq_for_t2_ -- see its declaration for why this is mandatory).
          // last_int_edge_seq_for_t2_ is touched only here, only on the W5500 driver's own task,
          // once per frame, sequentially -- no synchronisation needed.
          if (self->int_edge_t2_ && edge_eval.edge_usable && edge_eval.lead_us > 0 &&
              edge_eval.lead_us < RX_EDGE_LEAD_STRICT_US && ist.seq != self->last_int_edge_seq_for_t2_) {
            int32_t edge_gap = static_cast<int32_t>(static_cast<uint32_t>(t) - ist.edge_us);
            if (edge_gap > 0 && edge_gap < RX_STALL_EDGE_MAX_AGE_US) {
              t2 = t - edge_gap;
              self->last_int_edge_seq_for_t2_ = ist.seq;
              info.t2_from_edge = true;
            }
          }

          // Design G ("NTP T2 Frame Start"), pre-registered 2026-09-21: applied AFTER design E,
          // never before. Design E's edge is the closest we have to "frame fully received"; only
          // once t2 sits there does subtracting the frame's own on-wire duration land on "frame
          // started" (the SFD). Subtracting from an earlier, jitterier stamp instead (burst-start
          // or the raw hook stamp) would still be directionally correct -- the duration is a
          // property of the frame, not of which stamp we started from -- but would double up part
          // of the same gap the INTn edge already accounts for whenever the edge substitution
          // above did NOT fire. There is no such double-count here because this always runs last.
          //
          // Composability: independent of int_edge_t2_. If design E is off (or did not apply to
          // this frame), this still subtracts the duration from whatever t2 currently is -- still
          // correct, since it is only ever a property of the frame's length, not of the specific
          // point t2 already marks (as long as that point means "frame received", which every
          // path above guarantees).
          //
          // `length` is this frame's Ethernet-header-through-payload size as delivered by esp_eth
          // (see FRAME_START_FCS_BYTES above for why the FCS is added back); already bounds-checked
          // sane on the low end by the `length >= ntp_offset + NTP_PACKET_SIZE` gate above this
          // whole block. The duration bound below is the only guard needed on the high end: it is
          // stricter than any plausible `length` ever reached by a legitimate Ethernet frame.
          if (self->t2_frame_start_) {
            uint32_t duration_ns = (length + FRAME_START_FCS_BYTES) * FRAME_START_NS_PER_BYTE;
            // Single division at the end, not accumulated per byte -- ns per byte (80) is a
            // sub-microsecond quantity, so dividing early and re-multiplying would lose precision
            // repeatedly. Truncates toward zero; T2 already lives at 1us native resolution
            // (esp_timer_get_time()), so this loses at most the same sub-us slop every other
            // integer-microsecond quantity in this function already carries.
            int32_t duration_us = static_cast<int32_t>(duration_ns / 1000u);
            if (duration_us > 0 && duration_us <= FRAME_START_MAX_CORRECTION_US) {
              t2 -= duration_us;
              info.t2_from_frame_start = true;
            }
            // Else: length must be corrupt for a real Ethernet frame this size -- fall back by
            // doing nothing, leaving t2 exactly where design E (or the stamps before it) left it.
          }

          // Design J ("NTP Chip Latency"), pre-registered 2026-09-21: applied AFTER design G,
          // for the same reason design G runs after design E -- each stamp in the chain corrects
          // a distinct, physically ordered gap, and this one (the W5500's own RX-stamp latency,
          // W5500_RX_STAMP_LATE_US) is a fixed hardware property of the chip itself, not of the
          // frame's length or of which earlier stamp t2 currently holds. Unlike design G's
          // duration correction, there is no additional validity guard beyond the switch itself:
          // by this point t2 is unconditionally a legitimate "frame received" stamp (every path
          // above already guarantees that, falling back rather than producing a bad value), so a
          // constant correction against it is always sane.
          if (self->chip_latency_) {
            t2 -= W5500_RX_STAMP_LATE_US;
            info.t2_chip_latency = true;
          }

          info.t = t2;
          // Raw copies, network byte order, straight off the wire -- these must compare equal
          // to sockaddr_in::sin_addr/sin_port in recv_task_(), which are also network order, so
          // no ntohs()/ntohl() here.
          uint32_t src_ip;
          memcpy(&src_ip, &buffer[ETH_HDR_LEN + 12], 4);
          uint16_t src_port;
          memcpy(&src_port, &buffer[udp_offset + 0], 2);
          self->hook_record_(&buffer[ntp_offset + 40], src_ip, src_port, info);
        }
      }
    }
  }

  // Unconditional on every path, NTP or not: failing to forward here takes down all
  // networking on the device. Buffer ownership passes to esp_netif_receive(); it is
  // not freed here.
  return esp_netif_receive(self->eth_netif_, buffer, length, NULL);
}

void NTPServer::set_short_int_wait(bool enable) {
  // The policy the caller asked for, independent of whether the register write below actually
  // succeeds -- load-bearing: without this, loop()'s deferred boot-enable would re-enable an
  // A/B "off" block on its own 60 s later.
  this->short_int_wait_policy_ = enable;

  const uint16_t driver_default =
      ethernet::w5500_driver_int_level() != 0 ? ethernet::w5500_driver_int_level() : W5500_INT_LEVEL_DEFAULT;
  const uint16_t target = enable ? W5500_INT_LEVEL_SHORT : driver_default;

  const bool write_ok = ethernet::w5500_write_int_level(target);
  uint16_t readback = 0;
  const bool read_ok = write_ok && ethernet::w5500_read_int_level(&readback);
  this->last_int_level_readback_ = read_ok ? readback : 0;

  // Design A': reflects hardware state, not just "was asked for" -- false on disable, and on
  // any failed write or a read-back that does not match what was requested.
  this->short_wait_effective_ = enable && write_ok && read_ok && readback == target;
  if (this->short_wait_effective_)
    this->int_level_recheck_ms_ = millis() + INT_LEVEL_RECHECK_MS;

  if (!write_ok || !read_ok) {
    if (!write_ok) {
      // The switch's boot-time action can run before the W5500 exists -- with restore_mode
      // ALWAYS_ON that is now true for "on" as well as "off". Not a fault, so no warning on
      // every boot; the deferred boot-enable in loop() retries once the driver is ready.
      ESP_LOGD(TAG, "W5500 short interrupt wait: %s requested before the W5500 is ready",
               enable ? "on" : "off");
      return;
    }
    ESP_LOGW(TAG, "W5500 short interrupt wait: register access failed (write %s, read %s)",
             write_ok ? "ok" : "failed", read_ok ? "ok" : "failed");
    return;
  }
  ESP_LOGI(TAG, "W5500 INTLEVEL set to 0x%04X (requested 0x%04X)", readback, target);
  if (readback != target)
    ESP_LOGW(TAG, "W5500 INTLEVEL read-back 0x%04X does not match requested 0x%04X", readback, target);
}

bool NTPServer::short_int_wait_active() const {
  return this->short_wait_effective_;
}

void NTPServer::set_post_write_t3(bool enable) {
  if (enable) {
    ethernet::w5500_set_tx_patch(&NTPServer::tx_patch_trampoline_, this, this->port_);
    ESP_LOGI(TAG, "NTP post-write T3 patch enabled");
  } else {
    ethernet::w5500_set_tx_patch(nullptr, nullptr, 0);
    ESP_LOGI(TAG, "NTP post-write T3 patch disabled");
  }
}

bool NTPServer::tx_patch_trampoline_(void *ctx, uint32_t now_us, uint8_t t3_out[8]) {
  return static_cast<NTPServer *>(ctx)->build_patch_t3_(now_us, t3_out);
}

bool NTPServer::build_patch_t3_(uint32_t now_us, uint8_t t3_out[8]) {
  // Runs in the transmitting task's context, inside sendto(), holding lwIP's core lock: no
  // gettimeofday(), no ESPHome API call, no blocking, no allocation, no taking that lock again.
  if (!this->is_time_synchronized_())
    return false;

  // `now_us` is a 32-bit micros() reading taken by the SPI driver a handful of instructions
  // ago. Reconstruct its 64-bit esp_timer instant the same wrap-safe way eth_input_hook_()
  // reconstructs T2 (a 32-bit delta against a fresh 64-bit read), then project forward by the
  // learned patch-to-SEND delay so T3 names roughly when Sn_CR = SEND will actually be written,
  // not the earlier instant this callback ran.
  //
  // That projection makes the argument to hook_to_ntp_timestamp_() a few tens of microseconds
  // in the FUTURE relative to esp_timer_get_time() right now. Both of its branches already
  // handle that correctly: anchor_epoch_us_() treats its input as "elapsed micros since the PPS
  // edge" with no sign assumption, and the system-clock fallback computes
  // `tv - (now - hook_us)`, where a hook_us in the future makes `(now - hook_us)` negative, so
  // subtracting it ADDS the future offset -- ordinary linear algebra, not a special case. No
  // code change was needed for the future instant; verified by inspection, not by a change.
  const int64_t esp_now_us = esp_timer_get_time();
  const int32_t elapsed_since_patch_us = static_cast<int32_t>(static_cast<uint32_t>(esp_now_us) - now_us);
  const int64_t patch_instant_us = esp_now_us - elapsed_since_patch_us;
  int64_t predicted_send_us = patch_instant_us + this->patch_delay_.estimate();
  // Design J ("NTP Chip Latency"), pre-registered 2026-09-21: predicted_send_us above names the
  // Sn_CR = SEND write; the reply's first bit actually leaves the wire W5500_TX_STAMP_EARLY_US
  // later. This is the post-write patch's T3 -- the estimate path's T3 gets the identical
  // correction in build_ntp_response_(), so every served reply is shifted by the same amount
  // regardless of which path's T3 the patch ends up overwriting.
  if (this->chip_latency_)
    predicted_send_us += W5500_TX_STAMP_EARLY_US;

  const NTPTimestamp ts = this->hook_to_ntp_timestamp_(predicted_send_us);
  encode_ntp_timestamp_(ts, t3_out);
  return true;
}

void NTPServer::set_diagnostics(bool enable) {
  if (enable && this->diag_ring_ == nullptr) {
    // ~53 KB, PSRAM first: leave the internal heap the network stack draws on alone.
    void *mem = heap_caps_calloc(DIAG_RING_SIZE, sizeof(DiagSlot), MALLOC_CAP_SPIRAM);
    if (mem == nullptr)
      mem = heap_caps_calloc(DIAG_RING_SIZE, sizeof(DiagSlot), MALLOC_CAP_8BIT);
    if (mem != nullptr) {
      auto *ring = static_cast<DiagSlot *>(mem);
      for (uint16_t i = 0; i < DIAG_RING_SIZE; i++)
        new (&ring[i]) DiagSlot();
      this->diag_ring_ = ring;
    }
    if (this->diag_ring_ == nullptr) {
      ESP_LOGW(TAG, "Diagnostics: cannot allocate the request ring");
      return;
    }
  }
  ethernet::w5500_set_net_recorder(enable);
  this->diagnostics_ = enable;
  ESP_LOGI(TAG, "Diagnostics %s", enable ? "on: request ring, network recorder, UDP 12301" : "off");
}

void NTPServer::diag_record_(const DiagRecord &rec) {
  DiagSlot *ring = this->diag_ring_;
  if (!this->diagnostics_ || ring == nullptr)
    return;
  DiagSlot &slot = ring[this->diag_next_];
  this->diag_next_ = static_cast<uint16_t>((this->diag_next_ + 1) % DIAG_RING_SIZE);
  // Seqlock write, as in hook_record_(): the dump in loop() may read concurrently.
  const uint32_t seq = slot.seq.load(std::memory_order_relaxed);
  slot.seq.store(seq + 1, std::memory_order_relaxed);
  std::atomic_thread_fence(std::memory_order_release);
  slot.rec = rec;
  std::atomic_thread_fence(std::memory_order_release);
  slot.seq.store(seq + 2, std::memory_order_relaxed);
}

void NTPServer::diag_serve_() {
  if (!this->diagnostics_) {
    if (this->diag_socket_ >= 0) {
      close(this->diag_socket_);
      this->diag_socket_ = -1;
    }
    return;
  }
  if (this->diag_socket_ < 0) {
    int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (fd < 0)
      return;
    struct sockaddr_in addr {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(DIAG_PORT);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(fd, (struct sockaddr *) &addr, sizeof(addr)) < 0) {
      close(fd);
      return;
    }
    this->diag_socket_ = fd;
  }

  char cmd[16];
  struct sockaddr_in peer {};
  socklen_t peer_len = sizeof(peer);
  const int received = recvfrom(this->diag_socket_, cmd, sizeof(cmd) - 1, MSG_DONTWAIT,
                                (struct sockaddr *) &peer, &peer_len);
  if (received <= 0)
    return;
  cmd[received] = '\0';

  // Dumps are pulled after a run, so a short block of the main loop here costs nothing measured.
  char batch[1400];
  size_t used = 0;
  const auto flush = [&]() {
    if (used > 0) {
      sendto(this->diag_socket_, batch, used, 0, (struct sockaddr *) &peer, peer_len);
      used = 0;
      vTaskDelay(pdMS_TO_TICKS(2));
    }
  };
  const auto emit = [&](const char *line, int len) {
    if (len <= 0 || static_cast<size_t>(len) >= sizeof(batch))
      return;
    if (used + len > sizeof(batch))
      flush();
    memcpy(batch + used, line, len);
    used += len;
  };
  char line[240];
  uint32_t lines = 0;

  if (strncmp(cmd, "CLK", 3) == 0) {
    struct timeval tv;
    gettimeofday(&tv, nullptr);
    emit(line, snprintf(line, sizeof(line), "CLK %lld %u %lld\n", (long long) esp_timer_get_time(),
                        (unsigned) micros(), (long long) tv.tv_sec * 1000000LL + tv.tv_usec));
    lines = 1;
  } else if (strncmp(cmd, "REQ", 3) == 0 && this->diag_ring_ != nullptr) {
    const uint16_t start = this->diag_next_;
    for (uint16_t i = 0; i < DIAG_RING_SIZE; i++) {
      DiagSlot &slot = this->diag_ring_[(start + i) % DIAG_RING_SIZE];
      DiagRecord rec{};
      bool consistent = false;
      for (int attempt = 0; attempt < 3 && !consistent; attempt++) {
        const uint32_t s1 = slot.seq.load(std::memory_order_relaxed);
        if (s1 & 1)
          continue;
        std::atomic_thread_fence(std::memory_order_acquire);
        rec = slot.rec;
        std::atomic_thread_fence(std::memory_order_acquire);
        consistent = slot.seq.load(std::memory_order_relaxed) == s1;
      }
      if (!consistent || rec.t2_us == 0)
        continue;
      char tx_hex[17];
      for (int b = 0; b < 8; b++)
        snprintf(tx_hex + 2 * b, 3, "%02x", rec.client_tx[b]);
      emit(line, snprintf(line, sizeof(line),
                          "R %lld %s %x %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d\n",
                          (long long) rec.t2_us, tx_hex, (unsigned) rec.flags, (int) rec.int_lead_us,
                          (int) rec.rx_gap_us, (int) rec.hook_latency_us, (int) rec.send_us, (int) rec.sendto_us,
                          (int) rec.lock_wait_us, (int) rec.estimate_us, (int) rec.arp_wait_us,
                          (int) rec.refuse_reason, (int) rec.send_class, (int) rec.tx_write_start_us,
                          (int) rec.tx_write_end_us, (int) rec.rx_rsr, (int) rec.frame_len, (int) rec.patched,
                          (int) rec.patch_to_send_us, (int) rec.patch_pred_us, (int) rec.t3_calc_to_t0_us,
                          (int) rec.sendok_interval_us));
      lines++;
    }
  } else if (strncmp(cmd, "NET", 3) == 0) {
    ethernet::W5500NetBin bin;
    for (uint16_t i = 0; i < ethernet::W5500_NET_BINS; i++) {
      if (!ethernet::w5500_net_bin(i, bin))
        continue;
      if (bin.tx_bytes == 0 && bin.rx_bytes == 0 && bin.lock_wait_max_us == 0 && bin.cr_retried == 0)
        continue;
      int len = snprintf(line, sizeof(line), "N %u", (unsigned) bin.start_us);
      for (int k = 0; k < ethernet::W5500_FC_COUNT; k++)
        len += snprintf(line + len, sizeof(line) - len, " %u", (unsigned) bin.tx[k]);
      len += snprintf(line + len, sizeof(line) - len, " %u", (unsigned) bin.tx_bytes);
      for (int k = 0; k < ethernet::W5500_FC_COUNT; k++)
        len += snprintf(line + len, sizeof(line) - len, " %u", (unsigned) bin.rx[k]);
      len += snprintf(line + len, sizeof(line) - len, " %u %u %u\n", (unsigned) bin.rx_bytes,
                      (unsigned) bin.lock_wait_max_us, (unsigned) bin.cr_retried);
      emit(line, len);
      lines++;
    }
  } else if (strncmp(cmd, "TLK", 3) == 0) {
    for (uint8_t i = 0; i < ethernet::W5500_TALKER_TABLE_SIZE; i++) {
      ethernet::W5500Talker t;
      if (!ethernet::w5500_talker(i, t))
        continue;
      char src[18];
      char dst[18];
      snprintf(src, sizeof(src), "%02x:%02x:%02x:%02x:%02x:%02x", t.src_mac[0], t.src_mac[1], t.src_mac[2],
               t.src_mac[3], t.src_mac[4], t.src_mac[5]);
      snprintf(dst, sizeof(dst), "%02x:%02x:%02x:%02x:%02x:%02x", t.first_dst_mac[0], t.first_dst_mac[1],
               t.first_dst_mac[2], t.first_dst_mac[3], t.first_dst_mac[4], t.first_dst_mac[5]);
      emit(line, snprintf(line, sizeof(line), "T %s %04x %s %u %u %u %u %u\n", src, (unsigned) t.ethertype, dst,
                          (unsigned) t.frames, (unsigned) t.burst_frames, (unsigned) t.bytes,
                          (unsigned) t.first_us, (unsigned) t.last_us));
      lines++;
    }
  } else if (strncmp(cmd, "INT", 3) == 0) {
    // Design A'': a fresh read-back (not the cached last_int_level_readback_, which only
    // updates on a write) alongside the verified hardware state and seconds until the next
    // scheduled INTLEVEL action (the deferred boot-enable or the steady-state re-check --
    // whichever applies right now), so a stale cache can never look identical to a live one
    // here.
    uint16_t readback = 0;
    ethernet::w5500_read_int_level(&readback);
    const int32_t remaining_ms = static_cast<int32_t>(this->int_level_recheck_ms_ - millis());
    const uint32_t remaining_s = remaining_ms > 0 ? static_cast<uint32_t>(remaining_ms) / 1000 : 0;
    emit(line, snprintf(line, sizeof(line), "INT %04x %d %u\n", (unsigned) readback,
                        this->short_int_wait_active() ? 1 : 0, (unsigned) remaining_s));
    lines = 1;
  } else {
    emit(line, snprintf(line, sizeof(line), "ERR usage: CLK | REQ | NET | TLK | INT\n"));
  }
  char kind[4] = {cmd[0], cmd[1], cmd[2], '\0'};
  emit(line, snprintf(line, sizeof(line), "END %s %u\n", kind, (unsigned) lines));
  flush();
}

void NTPServer::hook_record_(const uint8_t *tx, uint32_t src_ip, uint16_t src_port, const HookInfo &info) {
  this->hook_ring_.record(tx, src_ip, src_port, info);
}

bool NTPServer::hook_lookup_(const uint8_t *tx, uint32_t src_ip, uint16_t src_port, int64_t now_us,
                             HookInfo *out) {
  return this->hook_ring_.lookup(tx, src_ip, src_port, now_us, out);
}

NTPTimestamp NTPServer::micros_epoch_to_ntp_timestamp_(int64_t unix_us) {
  int64_t sec = unix_us / 1000000;
  int64_t usec = unix_us % 1000000;
  if (usec < 0) {
    usec += 1000000;
    sec -= 1;
  }
  NTPTimestamp ts;
  ts.seconds = static_cast<uint32_t>(sec) + NTP_UNIX_OFFSET;
  ts.fraction = static_cast<uint32_t>((static_cast<uint64_t>(usec) << 32) / 1000000ULL);
  return ts;
}

/// UTC microseconds at a given esp_timer value, derived from the PPS anchor rather than
/// the system clock.
///
/// The PPS edge IS the second boundary, so (epoch, micros) fixes the mapping exactly. This
/// avoids gettimeofday() entirely: no s_time_lock, ~1 us to read instead of ~15, and --
/// the real point -- the served time no longer rides the adjtime slew. adjtime() corrects
/// offset only at a bounded rate, which leaves a sawtooth in the system clock; anchoring
/// to PPS sidesteps that instead of halving it.
///
/// drift_us is the measured clock gain per second. esp_timer shares the crystal, so its
/// elapsed reading is long by that much per second; subtracting it removes the residual
/// between edges rather than letting it accumulate for a full second.
///
/// Returns false when there is no usable anchor -- unsynced, or the anchor is stale
/// because PPS stopped -- and the caller must fall back to the system clock.
bool NTPServer::anchor_epoch_us_(int64_t at_us, int64_t &out_us) {
  auto *src = static_cast<gps_pps_time::GPSPPSTime *>(this->time_source_);
  if (src == nullptr)
    return false;
  gps_pps_time::GPSPPSTime::PpsAnchor a;
  if (!src->get_pps_anchor(a))
    return false;

  // uint32 subtraction handles the micros() wrap (71.6 min) correctly for the sub-second
  // spans we care about. A larger span means PPS has stopped; refuse rather than
  // extrapolate a stale anchor into a confidently wrong timestamp.
  const uint32_t elapsed = static_cast<uint32_t>(at_us) - a.micros;
  if (elapsed > 2000000u)
    return false;

  // drift_ppb is a RATE (crystal error in parts per billion), so it scales with elapsed
  // time. Guard at +/-100 ppm; anything beyond that is a broken measurement, not a crystal.
  int64_t corrected = elapsed;
  if (a.drift_ppb > -100000 && a.drift_ppb < 100000)
    corrected -= (static_cast<int64_t>(elapsed) * a.drift_ppb) / 1000000000LL;
  out_us = static_cast<int64_t>(a.epoch) * 1000000LL + corrected;
  return true;
}

NTPTimestamp NTPServer::hook_to_ntp_timestamp_(int64_t hook_us) {
  // Reconstructs the wall-clock time at the hook's stamp the same way
  // GPSPPSTime::apply_pps_correction_() reconstructs the PPS edge's wall-clock time --
  // gettimeofday() is never called at the hook itself (driver task; must stay
  // non-blocking and allocation-free), so instead read gettimeofday() and
  // esp_timer_get_time() back-to-back here and subtract the elapsed delta since
  // hook_us. Valid on the same grounds documented there: adjtime()'s slew is bounded
  // and settimeofday() is rare, so adjusted_boot_time() is stable across this window.
  int64_t anchored_us;
  if (this->use_pps_anchor_ && this->anchor_epoch_us_(hook_us, anchored_us))
    return NTPServer::micros_epoch_to_ntp_timestamp_(anchored_us);

  struct timeval tv;
  gettimeofday(&tv, nullptr);
  const int64_t now_us = esp_timer_get_time();
  const int64_t elapsed_since_hook_us = now_us - hook_us;
  const int64_t system_us_at_hook =
      static_cast<int64_t>(tv.tv_sec) * 1000000LL + tv.tv_usec - elapsed_since_hook_us;
  return NTPServer::micros_epoch_to_ntp_timestamp_(system_us_at_hook);
}

#else  // Arduino platforms (RP2040, ESP32-Arduino, etc.)

void NTPServer::setup() {
  ESP_LOGI(TAG, "Setting up NTP server on port %u...", this->port_);

  if (!this->udp_.begin(this->port_)) {
    ESP_LOGE(TAG, "Failed to bind UDP to port %u", this->port_);
    this->mark_failed();
    return;
  }

  ESP_LOGI(TAG, "NTP server listening on port %u", this->port_);
}

void NTPServer::loop() {
  int packet_size = this->udp_.parsePacket();
  if (packet_size < NTP_PACKET_SIZE)
    return;

  uint8_t buffer[NTP_PACKET_SIZE];
  this->udp_.read(buffer, NTP_PACKET_SIZE);
  NTPTimestamp receive_ts = this->get_ntp_timestamp_();

  uint8_t response[NTP_PACKET_SIZE];
  this->build_ntp_response_(buffer, response, receive_ts);

  this->udp_.beginPacket(this->udp_.remoteIP(), this->udp_.remotePort());
  this->udp_.write(response, NTP_PACKET_SIZE);
  this->udp_.endPacket();

  ESP_LOGD(TAG, "NTP response sent");
}

#endif  // USE_ESP_IDF

// ---- Shared NTP logic ----

void NTPServer::build_ntp_response_(const uint8_t *request, uint8_t *response,
                                    const NTPTimestamp &receive_ts) {
  memset(response, 0, NTP_PACKET_SIZE);

  // Echo the client's version (RFC 5905 Fig 31: x.version <-- r.version).
  const uint8_t vn = (request[0] >> 3) & 0x07;
  bool synced = this->is_time_synchronized_();
  if (synced) {
    response[0] = static_cast<uint8_t>((vn << 3) | 4);  // LI=0, Mode=4
    response[1] = 1;                                    // stratum 1
  } else {
    response[0] = static_cast<uint8_t>((3 << 6) | (vn << 3) | 4);  // LI=3, Mode=4
    response[1] = 16;
  }
  // Poll interval (copy from request)
  response[2] = request[2];
  // Advertise the precision of the clock we actually read for this reply.
  response[3] = static_cast<uint8_t>(this->use_pps_anchor_ ? this->precision_anchor_ : this->precision_);

  // Reference ID: "GPS\0"
  response[12] = 'G';
  response[13] = 'P';
  response[14] = 'S';
  response[15] = 0;

  // Reference timestamp: when the clock was last corrected (RFC 5905 7.3), not
  // now. Also keeps reftime <= rec <= xmt, which chrony checks. PPS corrections
  // land on a second boundary, so fraction stays 0.
  uint32_t ref_seconds = 0;
  if (this->time_source_ != nullptr) {
    time_t last_sync = this->time_source_->get_last_sync_epoch();
    if (last_sync > 0)
      ref_seconds = static_cast<uint32_t>(last_sync) + NTP_UNIX_OFFSET;
  }
  response[16] = (ref_seconds >> 24) & 0xFF;
  response[17] = (ref_seconds >> 16) & 0xFF;
  response[18] = (ref_seconds >> 8) & 0xFF;
  response[19] = ref_seconds & 0xFF;

  // Root dispersion. Zero would claim a perfect clock, which shrinks the
  // client's correctness interval (RFC 5905 11.2.1) and gets honest peers
  // rejected in our favour. Root delay stays 0: stratum 1 has no upstream.
  float disp_s = this->use_pps_anchor_ ? ROOT_DISP_ANCHOR_S : ROOT_DISP_BASE_S;
  if (ref_seconds != 0)
    disp_s += static_cast<float>(receive_ts.seconds - ref_seconds) * ROOT_DISP_RATE_S_PER_S;
  uint32_t root_disp = static_cast<uint32_t>(disp_s * NTP_SHORT_SCALE);
  response[8] = (root_disp >> 24) & 0xFF;
  response[9] = (root_disp >> 16) & 0xFF;
  response[10] = (root_disp >> 8) & 0xFF;
  response[11] = root_disp & 0xFF;

  // Origin timestamp (copy client's transmit timestamp)
  memcpy(&response[24], &request[40], 8);

  // Receive timestamp
  response[32] = (receive_ts.seconds >> 24) & 0xFF;
  response[33] = (receive_ts.seconds >> 16) & 0xFF;
  response[34] = (receive_ts.seconds >> 8) & 0xFF;
  response[35] = receive_ts.seconds & 0xFF;
  response[36] = (receive_ts.fraction >> 24) & 0xFF;
  response[37] = (receive_ts.fraction >> 16) & 0xFF;
  response[38] = (receive_ts.fraction >> 8) & 0xFF;
  response[39] = receive_ts.fraction & 0xFF;

  // Transmit timestamp, advanced by the measured send duration so it names the
  // instant the packet actually leaves rather than when we built the response. May be
  // overwritten again in the TX buffer itself by the design-B post-write patch, closer still
  // to the instant the packet actually leaves -- see NTPServer::build_patch_t3_().
#ifdef USE_ESP_IDF
  int32_t t3_offset_us = this->send_estimator_.estimate();
  // Design J ("NTP Chip Latency"), pre-registered 2026-09-21: the estimate path's T3 also names
  // the (predicted) Sn_CR = SEND write; the reply's first bit actually leaves the wire
  // W5500_TX_STAMP_EARLY_US later. Same correction, same switch, as build_patch_t3_() applies to
  // the post-write patch's T3 -- see its comment for why both paths must agree.
  if (this->chip_latency_)
    t3_offset_us += W5500_TX_STAMP_EARLY_US;
  int64_t t3_clock_read_us = 0;
  NTPTimestamp transmit_ts = this->get_ntp_timestamp_(t3_offset_us, &t3_clock_read_us);
  // Design C ("T3-computation gap" diagnostic): recv_task_() reads this back against its own t0
  // right after this call returns.
  this->last_t3_clock_read_us_ = t3_clock_read_us;
#else
  NTPTimestamp transmit_ts = this->get_ntp_timestamp_(this->send_estimator_.estimate());
#endif
  encode_ntp_timestamp_(transmit_ts, &response[40]);
}

NTPTimestamp NTPServer::get_ntp_timestamp_(int32_t offset_us, int64_t *clock_read_us) {
#ifdef USE_ESP_IDF
  int64_t anchored_us;
  const int64_t clock_us = esp_timer_get_time();
  if (this->use_pps_anchor_ && this->anchor_epoch_us_(clock_us, anchored_us)) {
    if (clock_read_us != nullptr)
      *clock_read_us = clock_us;
    return NTPServer::micros_epoch_to_ntp_timestamp_(anchored_us + offset_us);
  }
#endif

  struct timeval tv;
  gettimeofday(&tv, nullptr);
#ifdef USE_ESP_IDF
  // Fallback path's T3 clock read: taken immediately next to gettimeofday() above, so the gap
  // this diagnostic measures is entirely the anchor branch's own math, not this fallback's.
  if (clock_read_us != nullptr)
    *clock_read_us = esp_timer_get_time();
#endif

  time_t sec = tv.tv_sec;
  int64_t usec = static_cast<int64_t>(tv.tv_usec) + offset_us;
  while (usec >= 1000000) {
    usec -= 1000000;
    sec++;
  }
  while (usec < 0) {
    usec += 1000000;
    sec--;
  }
  tv.tv_sec = sec;
  tv.tv_usec = static_cast<suseconds_t>(usec);

  NTPTimestamp ts;
  ts.seconds = static_cast<uint32_t>(tv.tv_sec) + NTP_UNIX_OFFSET;
  // Convert microseconds to NTP fraction: usec * 2^32 / 1000000
  ts.fraction = static_cast<uint32_t>((static_cast<uint64_t>(tv.tv_usec) << 32) / 1000000ULL);
  return ts;
}

bool NTPServer::is_time_synchronized_() {
  if (this->time_source_ == nullptr)
    return false;  // misconfiguration: refuse to serve rather than serve unverified time
  return this->time_source_->is_synchronized();
}

void NTPServer::dump_config() {
  ESP_LOGCONFIG(TAG, "NTP Server:");
  ESP_LOGCONFIG(TAG, "  Port: %u", this->port_);
  ESP_LOGCONFIG(TAG, "  Time source: %s", this->time_source_ != nullptr ? "configured" : "none");
}

void NTPServer::note_arp_client_(uint32_t addr) {
  if (addr == 0)
    return;
  for (uint8_t i = 0; i < ARP_CLIENT_SLOTS; i++) {
    if (this->arp_clients_[i] == addr)
      return;  // already tracked
  }
  this->arp_clients_[this->arp_client_next_] = addr;
  this->arp_client_next_ = (this->arp_client_next_ + 1) % ARP_CLIENT_SLOTS;
}

void NTPServer::refresh_arp_entries_() {
  const uint32_t now = millis();
  if (this->arp_last_refresh_ms_ != 0 && now - this->arp_last_refresh_ms_ < ARP_REFRESH_INTERVAL_MS)
    return;
  this->arp_last_refresh_ms_ = now;
  if (this->eth_netif_ == nullptr)
    return;

  auto *netif = static_cast<struct netif *>(esp_netif_get_netif_impl(this->eth_netif_));
  if (netif == nullptr)
    return;

  uint32_t primed = 0;
  for (uint8_t i = 0; i < ARP_CLIENT_SLOTS; i++) {
    uint32_t addr = this->arp_clients_[i];
    if (addr == 0)
      continue;
    // Only a client on our own subnet is reached by ARPing its address. An off-subnet
    // client goes via the default gateway, so that is the entry the reply actually needs
    // -- ARPing the client itself would never resolve and would broadcast forever.
    // (Caught by the arp_primes counter refusing to settle: the test client sits on a
    // different /24.)
    const uint32_t netmask = netif_ip4_netmask(netif)->addr;
    const uint32_t our_ip = netif_ip4_addr(netif)->addr;
    const uint32_t gateway = netif_ip4_gw(netif)->addr;
    const uint32_t hop = next_hop_ipv4(addr, our_ip, netmask, gateway);
    if (hop == 0)
      continue;  // off-subnet with no gateway configured; nothing sensible to resolve
    ip4_addr_t ip;
    ip.addr = hop;

    // etharp_* are not thread-safe; this runs on the ESPHome main task, not the tcpip
    // thread, so the core lock is required (CONFIG_LWIP_TCPIP_CORE_LOCKING=y).
    LOCK_TCPIP_CORE();
    struct eth_addr *eth_ret = nullptr;
    const ip4_addr_t *ip_ret = nullptr;
    bool cached = etharp_find_addr(netif, &ip, &eth_ret, &ip_ret) >= 0;
    if (!cached) {
      // q == nullptr: resolve only, queue nothing. Fires an ARP request now so the
      // entry is warm long before the next reply needs it.
      etharp_query(netif, &ip, nullptr);
      primed++;
    }
    UNLOCK_TCPIP_CORE();
  }

  if (primed > 0) {
    this->arp_primes_ += primed;
    this->arp_primes_pending_ = true;
    ESP_LOGD(TAG, "ARP priming: re-resolved %u cold client(s), %u total", (unsigned) primed,
             (unsigned) this->arp_primes_);
  }
}

}  // namespace ntp_server
}  // namespace esphome
