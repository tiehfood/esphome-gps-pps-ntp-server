# GitHub Issues (Oct 2026) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make the repo buildable by an outside user on current ESPHome, fix the per-signal GSV satellite counts (#9), and answer #14 / #7 / #1.

**Architecture:** Three independent tracks: (1) build hygiene — own-code warnings, a published config that builds from a clone, a stated ESPHome version; (2) ESPHome 2026.10 compatibility of the `ethernet` fork; (3) a dependency-free, host-tested GSV accumulator that replaces the `TinyGPSCustom(…, 3)` count.

**Tech Stack:** ESPHome 2026.8.2 (deployed) / 2026.10.0 (current upstream), ESP-IDF 5.5.5, C++17 host tests with clang++.

**Spec:** this document's "Triage" section (no separate spec — the issues are the spec).

## Global Constraints

- All `.claude/CLAUDE.md` non-negotiables apply (virtualenv, no Wi-Fi, ISR rules, no AI attestation).
- **Commit locally only. No push, no PR, no GitHub comment** unless the user says so — Task 6 drafts replies, the user posts or approves them.
- Only `pip` inside `virtenv/`; nothing else gets installed.
- "Done" means `esphome compile ntp_server.yaml` prints `Successfully compiled program` with **zero warnings in `components/`**.

---

## Triage (research done 2026-10-24)

### #14 "Ethernet component compilation" — NEW (log-ag, 2026-10-19)
- Reporter is on **our exact board** (Waveshare ESP32-S3-ETH, W5500). Original error text was deleted from the issue; the edited body says they built `docs/device/zeiss-esp32-s3-eth-poe-02-clean.yaml` with ESPHome 2026.8.2 / ESP-IDF 5.5.5 / Python 3.14.8 after changing `path: ./ntp` → `./components`.
- **Reproduced:** `docs/device/*.yaml` use `path: ./ntp` — the SMB-share layout, not the repo's. A fresh clone cannot build them as published. With the path set to `../../components`, a fresh clone of `main` **compiles on 2026.8.2** (exit 0).
- **But 13 warnings in our own code**, all in `gps_pps_time.cpp` (`-Wformat` at 123, 309, 321, 332, 358, 367; `-Wformat-truncation` at 781). Likely the "some warnings" trenchcoatjedi offered logs for on PR #1.
- **Likely original failure (unconfirmed):** ESPHome released 2026.9.0, 9.1 and **10.0 (2026-10-21)** since our 2026.8.2 migration. Upstream changed `ethernet/{__init__.py,ethernet_component.{h,cpp},ethernet_component_esp32.cpp,w5500_custom_spi.cpp}` plus `network`, `socket`, `uart`, `time`, `gps` in each. Our fork shadows upstream `ethernet`. Static check: the fork's Python imports still exist in 2026.10.0 and no other component calls a new `ethernet` symbol — so any break would be C++ against changed core headers. **Only a real compile settles it (Task 3).** The README states no ESPHome version, so a new user gets 2026.10.0.

### #7 "Ethernet Driver Problems" — waiting on reporter since 2026-09-26
No reply to our two questions (W5500? `ethernet:` block + boot log). #14's reporter has the same board as ours, so whether *their* build initialises the W5500 is evidence for #7.

### #9 per-signal GSV groups — open, ours, design already agreed in the issue
Count **distinct SV IDs per talker per GSV burst** instead of reading field 3. Not reproducible on the LEA-M8T; verify against the NEO-M10 capture in the issue body (expected GP 9, GL 10, GA 7).

### PR #1 (merged) — trenchcoatjedi offered compile-warning logs
Answered by Task 1; no logs needed.

### Device (via HA, 2026-10-24)
Healthy: uptime 16.3 d (power-on reset ~2026-10-08), clock offset +7 µs, 23 satellites, anchor prediction error 2.0 µs, ESPHome 2026.8.2, ESP-IDF 5.5.5. `esp.gwein.ch` did not resolve from this machine, so **the dashboard's current ESPHome version is unknown** — if the HA add-on auto-updated to 2026.10, the owner's next rebuild hits the same problem as users.

### Not from GitHub, still open in the tracker
- `pps_isr_latency` vs Clock Offset step correlation — four weeks of data now exist (one power-on reset ~10-08 inside it).
- Commit `9152321` has message `fix:` — rewrite needs a force-push to main; still the user's call.

---

## Decisions needed before execution

**D1 — ESPHome version strategy. DECIDED 2026-10-24: probe 2026.10.0 first** (Task 3). If the fork breaks, require 2026.8.2 in the README and plan the port separately.

**D2 — How the published config finds the components. DECIDED 2026-10-24: `github://` pinned to a tag.** A tag lives on the remote, so the user creates and pushes it (no remote actions by the agent). Until it exists, Task 2 uses `@main` in a local commit and swaps in the tag once it's pushed.

**Execution: Native** (inline, one whole-branch review at the end). Order: Task 1 → 3 → 2 (Task 2 needs Task 3's version answer) → 4 → 5 → 6.

---

## Review Focus

1. A GSV message with < 4 satellites has the **signalId in the next SV-ID slot** (`$GPGSV,3,3,09,24,87,199,36,1*50` → field 8 is `1`, not PRN 1). Slots per message = `min(4, sv_in_view − 4·(msg_num − 1))`. Pinned by `test_signal_id_not_counted` (Task 4).
2. Dual-band receivers repeat a PRN across signal groups → counted once. Pinned by `test_dual_band_dedup`.
3. GSV only every 30th fix on this device: counts must **persist** between bursts and reset only when a new burst starts. Pinned by `test_count_persists_between_bursts`.
4. Untracked satellites (signalId 0, empty C/N0) **are** counted — field 3 is "in view" too, so semantics don't change. Pinned by the capture test (GL = 10 includes the 4 untracked).
5. A user building from a fresh clone on the stated ESPHome version must succeed with no edits. Pinned by the fresh-clone compile in Task 2.

---

### Task 1: Zero warnings in our own code

**Files:** Modify `components/gps_pps_time/gps_pps_time.cpp` (lines 123, 309, 321, 332, 358, 367, 781 as of `9152321`)

- [ ] **Step 1:** Run `source virtenv/bin/activate && esphome compile ntp_server.yaml 2>&1 | grep -E 'components/(gps_pps_time|ntp_server|ethernet)/.*warning:'`. Expected: the 13 warnings listed above.
- [ ] **Step 2:** Use `PRIu32` / `PRId32` from `<cinttypes>` for `uint32_t` / `int32_t` arguments; no casts that hide sign. Line 781: size the buffer for the worst case of `%04d-%02d-%02d %02d:%02d:%02d` with `int` fields (say 32 bytes), so it can't truncate.
- [ ] **Step 3:** Re-run Step 1. Expected: no output, and `Successfully compiled program`.
- [ ] **Step 4:** Commit `fix(gps_pps_time): clean up -Wformat warnings on ESP-IDF`.

### Task 2: A published config that builds from a fresh clone (depends on D2)

**Files:** Modify `docs/device/zeiss-esp32-s3-eth-poe-02-clean.yaml:226-230`, `docs/device/zeiss-esp32-s3-eth-poe-02.yaml:283-287`, and `README.md` § Building.

- [ ] **Step 1:** Apply the D2 choice to the `external_components` block of both device configs. If (a): `source: github://tiehfood/esphome-gps-pps-ntp-server@<tag>` with `components: [ ntp_server, gps_pps_time, ethernet ]`. Add one header comment saying the share deployment overrides this with `type: local, path: ./ntp`.
- [ ] **Step 2:** In README § Building, state the required ESPHome version (from D1 / Task 3). Name the clean config as the starting point. Add the `external_components` snippet. Note that W5500 is required (already in the Components table — link to it).
- [ ] **Step 3:** Verify: in the scratchpad, `git clone` the local repo (`git clone /Users/fiffi/IdeaProjects/time_pps fresh`), then `esphome compile docs/device/zeiss-esp32-s3-eth-poe-02-clean.yaml` with no edits. Expected: exit 0, zero `components/` warnings. (A `github://` source fetches remote `main`, so for (a) verify against the local tree with a temporary `type: local` override, and re-verify after the user pushes.)
- [ ] **Step 4:** Commit `docs: make the published config build from a clone; state the ESPHome version`.

### Task 3: ESPHome 2026.10.0 compatibility (D1 = probe)

**Files:** none for the probe; `components/ethernet/**` only if a port is needed.

- [ ] **Step 1:** `virtenv/bin/pip install esphome==2026.10.0`. Run `esphome compile ntp_server.yaml > <scratchpad>/c2610.log 2>&1` and wait for it to finish.
- [ ] **Step 2:** Classify: compiles clean / fails in `components/ethernet` / fails in `gps_pps_time` or `ntp_server`. Record the first 3 distinct errors in the tracker.
- [ ] **Step 3a (compiles):** Flash to 192.168.34.131 via OTA. Pass criteria after 30 min: NTP answers with stratum 1, anchor prediction error within ±2 µs, `pps_interval_error` normal, no reset. Then set the README version to `>= 2026.8.2, tested 2026.10.0`.
- [ ] **Step 3b (fails in the fork):** Stop. Re-fork is a separate plan: per `.claude/CLAUDE.md` "Re-forking", copy upstream 2026.10.0 `ethernet/`, re-apply `w5500_custom_spi.{h,cpp}` and `ethernet_component_esp32.cpp`, add `w5500_talker_table.h`. That needs its own A/B soak, since T2/T3 taps live there. Pin 2026.8.2 in the README meanwhile and `pip install esphome==2026.8.2` back.
- [ ] **Step 4:** Commit whatever changed, as `build: ESPHome 2026.10.0 …` or `docs: pin ESPHome 2026.8.2 until the ethernet fork is ported`.

### Task 4: Distinct SV-ID counting per talker (#9)

**Files:**
- Create: `components/gps_pps_time/gsv_counter.h` — dependency-free, no ESPHome or TinyGPS includes
- Create: `tests/gsv_counter_test.cpp`
- Modify: `components/gps_pps_time/gps_pps_time.{h,cpp}` (replace the `*_gsv_sats_` field-3 reads at `.cpp:566-590`, publishers at `.cpp:737-750`)
- Modify: `.claude/CLAUDE.md` host-test loop (add `gsv_counter`, `-I components/gps_pps_time`)

**Interfaces (produces):**
- `int gsv_sv_slots(int msg_num, int sv_in_view)` → `min(4, max(0, sv_in_view − 4·(msg_num − 1)))`; 0 on bad input.
- `class GsvTalkerCounter { void begin_burst(); void add_message(int msg_num, int sv_in_view, const char *const sv_id_fields[4]); uint16_t count() const; bool has_count() const; }`
  - `begin_burst()` marks the next `add_message()` as starting fresh. The **old count stays readable until then**.
  - Fields beyond `gsv_sv_slots()` are ignored. Empty or non-numeric IDs are ignored. Dedup is by numeric ID (1–1023).

- [ ] **Step 1: failing tests** in `tests/gsv_counter_test.cpp`, feeding the epoch-1 capture from #9 line by line (fields split by hand into the call):
  - `test_capture_epoch1`: GP → 9, GL → 10, GA → 7.
  - `test_signal_id_not_counted`: `$GPGSV,3,3,09,24,87,199,36,1` alone after messages 1–2 → 9, not 10.
  - `test_dual_band_dedup`: the same PRNs 10,12 in a signalId-1 group and a signalId-7 group → 2.
  - `test_count_persists_between_bursts`: count after a burst, no `add_message` → unchanged. After `begin_burst()` plus one message with 3 IDs → 3.
- [ ] **Step 2:** `clang++ -std=c++17 -Wall -Wextra -Werror -I components/gps_pps_time tests/gsv_counter_test.cpp -o /tmp/gsv_counter_test && /tmp/gsv_counter_test` → fails (header missing).
- [ ] **Step 3:** Implement `gsv_counter.h`. Use a `std::bitset<1024>` per counter, plus a "fresh" flag set by `begin_burst()` and cleared on the first `add_message()`.
- [ ] **Step 4:** Re-run Step 2 → all pass, last line prints a pass summary like the other host tests.
- [ ] **Step 5: Integrate.** Per talker, register `TinyGPSCustom` for fields 2, 3, 4, 8, 12, 16 (GP, GL, GA, GB, BD — GB and BD feed the **same** Beidou counter). In `on_update()`, if any talker's field-2 custom `isUpdated()`, call `add_message()` on that talker's counter. If **no** GSV custom updated on this call, set `in_gsv_burst_ = false`. On the first GSV after that, call `begin_burst()` on every counter. Publish `count()` only when `has_count()`. The satellite guard in `apply_pps_correction_()` keeps using the sum.
- [ ] **Step 6:** `esphome compile ntp_server.yaml` → success, zero `components/` warnings. Flash. On the LEA-M8T (single band) the per-constellation numbers must equal what field 3 gave before: compare the HA values before and after, within ±1 over 10 min.
- [ ] **Step 7:** Commit `fix(gps_pps_time): count distinct satellites per constellation across GSV signal groups (#9)`.

### Task 5: Tracker and context upkeep

- [ ] Append a `## 2026-10-24` section to `.claude/tracker.md`: triage findings, Task 1–4 results, the D1/D2 decisions.
- [ ] Fix `.claude/CLAUDE.md` § Tech Stack ("ESPHome 2025.12.7" → the actual version) and add the `gsv_counter` host test.

### Task 6: GitHub replies (drafts only — the user posts)

Draft in the scratchpad, show the user, post only on an explicit OK:
- **#14:** Thanks. `./ntp` was the author's own deployment layout, fixed in <commit>. State the supported ESPHome version (Task 3). Ask whether their original failure was on 2026.9/2026.10 and whether the W5500 initialises at boot on their board.
- **#7:** Point at the README fix and the version requirement. Note that someone on the same board now builds cleanly. Propose closing in two weeks if there's no answer.
- **#9:** Link the fix commit. Ask @jsjhb to confirm on the NEO-M10.
- **PR #1:** Thank trenchcoatjedi. The warnings are fixed in <commit>, so no logs are needed.
