# Solutions: what to build, how to prove it, what it costs

Each solution answers the issue with the same ID in `02-ISSUES.md`. Format:
- **Change:** what to build.
- **Values:** starting values, to be measured on the AS2.
- **Proof:** the test and its pass criterion.
- **Cost:** in person-weeks (pw), an estimate.
- **Can wait:** what to leave out of build 1.

**Design principles** behind every fix:
1. **Never let a component be the only judge of itself.** Integrity checks must fail *differently* from what they check.
2. **Rules, not weighted scores.** A score can average a contradiction away; a rule says which check failed.
3. **One owner, one state, one position.** The integrity monitor owns "is the position right". Everyone reads its state and the one operative position.
4. **Thresholds are measured, not chosen.** Start at the 99.9th percentile of nominal recordings, then re-set from robot data.
5. **Test the actual stop path physically.** Do not infer it from the robot stopping normally.
6. **Simplest version that makes the guarantee hold.** Defer the rest.

---

## SOL-01: Independent integrity monitor → state on C-01
- **Change:** a small process, separate from R-2 (so a localizer bug cannot hide itself) and from R-8 (which stays small). It runs three checks:
  1. **Landmarks:** residual between predicted and observed marker positions, plus "expected but not seen".
  2. **Correction consistency:**
     - net correction over a 10 m window >0.3 m / 5° → untrusted;
     - sum of correction sizes >0.6 m → degraded.
  3. **Leg vs LiDAR odometry:** divergence over the window; plus **freshness**, where a stream not advancing for 300 ms is a failed check. Leg odometry is used *only* as a check, never fused, so it stays independent.
- **Output:** C-01 gains `state` = OK · degraded · untrusted · lost. R-8 reads the state and σ. `loc_quality` becomes one input to "degraded", never the only evidence.

  | State | Trigger | R-8 / R-4 action |
  |---|---|---|
  | OK | all pass | normal caps |
  | Degraded | any one check fails | slow, margin + integrity term, seek landmark |
  | Untrusted | two independent checks fail, or landmark contradiction | stop and hold |
  | Lost | localizer failure | stop, relocalization protocol |

- **Values:**
  - C-01 at **10 Hz**; one stale limit of **300 ms** for both R-8 and A-8.
  - The monitor uses **under 0.3 core**.
- **Deliberately not a check:** a second LiDAR scan matcher (e.g. Unitree's relocalization). It is fooled by the same geometry.
- **Operability targets:**

  | Target | Value |
  |---|---|
  | False stops, weeks 1–2 | ≤1 per patrol hour |
  | False stops, by month 3 | ≤0.25 per patrol hour |
  | Median automatic recovery from degraded | ≤30 s |
  | Human interventions | ≤1 per patrol day |

- **Proof:**
  - **Replay with injection:**
    - inject: map shifted one bay pitch; rotated map; moved marker; 1 cm/m creep; wrong saved start pose;
    - pass: **every** injected confident-wrong state reaches *untrusted* before the footprint enters any zone buffer (0 missed), and false alarms are within target.
  - **Field:** a deliberate one-bay-off start must refuse to walk. Then a chalk-lined boundary is compared against video.
- **Cost:** 3–5 pw. **Can wait:** continuous marker fusion, degeneracy-weighted fusion, place recognition.

## SOL-02: Localizer and prior map
1. **Prior map:** build 1 localizes **only on the signed robot map (C-24)**. L-4 stays offline for people (3D view, change layer). Map activation happens at the dock only.
2. **Jump rule:** keep 4a/4b; add net and sum accumulation (SOL-01).
3. **Disputed correction** (one position, no contract change):
   - C-01 publishes the **odometry position as operative**, with the disputed correction as a separate field.
   - R-3, R-8 and pins all use it.
   - How a dispute ends:

     | Disputed correction | Ends when |
     |---|---|
     | ≤1 m | consistency over ≥5 m within 0.1 m + leg check passes, or a landmark |
     | 1 m to half a pitch | landmark only |
     | > half a pitch | untrusted immediately |
     | any size, past the drift budget | untrusted |

   - The disputed position is logged and promoted with a correction event if confirmed.
4. **CPU:** odometry at 10 Hz, map localizer at 2–5 Hz. Gate the **reserved group as a whole** (4 cores), not localization alone.
5. **Reinstall safety:**
   - before wiping PC2: full image backup and a list of every topic, service and process with the robot walking;
   - after the reinstall: the same list must reappear (except Unitree mapping and navigation);
   - ask Unitree now for head-LiDAR and camera drivers for JetPack 6.2.
- **Proof:** keep A-1…A-9 and add to SP-02:
  - (a) cold starts in the most repetitive bays, judged against surveyed plates: 0 confident wrong starts;
  - (b) injected one-pitch offset and creep: 0 unannounced wrong fixes;
  - (c) CPU with perception at design temperature.
- **Cost:** 1–2 pw jump rules + 1 pw re-map mission + 1 pw kit benchmark + 2–3 days PC2 inventory. **Can wait:** L-4 as prior, global-search relocalizers, FAST-LIO2 licence work unless it clearly wins.

## SOL-03: Margin from measured parts
**Effective boundary = polygon + e_align + e_loc + d_stop(v)**

| Term | Definition |
|---|---|
| `e_align` | Map registration residual, ≤0.10 m (C-24 check) |
| `e_loc` | max(2σ, integrity floor). OK: measured p99 of check-marker residuals. Degraded: + disputed correction. Untrusted: stop |
| `d_stop(v)` | v × (loop 50 ms + intervention ≤100 ms + command-to-zero) + measured braking |
| PC2-crash case | near forbid zones, d_stop must also cover v × PC1 command-loss timeout + braking |
| Footprint | **walking envelope** incl. payload and cage, measured from trot video (not the 720 × 378 mm stand outline) |
| Ramps | + pitch × body height on zones next to ramps (one site-level value in build 1) |

- **Speed caps:**

  | Where | Cap |
  |---|---|
  | Open slab | 0.8 m/s |
  | Within 2 m of a forbid boundary | 0.5 m/s |
  | Near people | 0.3 m/s |

  The near-zone cap keeps d_stop small, so the 0.5 m buffer can stay: **the 2σ term was wrong, not the 0.5 m.** If braking from 0.8 m/s exceeds about 0.4 m, lower the cap rather than widen every zone.
- **Navigation consistency:**
  - R-3 plans against the **same** inflated margin R-8 enforces; if no path fits, it holds or goes to a landmark;
  - two R-8 stops at the same boundary in one mission → hold and alert.
- **Proof:**
  - **T1 / T6:** violations measured against **independent ground truth** (staked surveyed corners + overhead video), not the robot's pose.
  - **New T6b:** map shifted 0.5 m and one bay pitch → 0 boundary crossings in 20 runs; report the clearance distribution.
  - **Bench:** stop-to-zero at 0.3/0.5/0.8 m/s (20 runs each), then the same with PC2 off and with the cable unplugged (10 each). The worst PC2-failure stop at the near-zone cap must fit in the buffer.
- **Cost:** about 1 pw in R-8 + half a day of measurements. **Can wait:** per-zone ramp terms, continuous speed-dependent margins.

## SOL-04: Boot rule and start confirmation
- **Boot:**
  - until the position is confirmed, the robot may **stand and turn in place only**, and only on a painted 1.5 m circle or in the shelter;
  - the saved pose is a **seed, never confirmation**.
- **Confirmed** = scan-match hypothesis **plus** one independent confirmation this session:
  - a tag whose ID and surveyed position agree within 0.15 m, **or**
  - two markers of an island.

  This becomes one item in the A4 start checklist.
- **Coverage:** a tag or island in view of every home, park and swap spot. If nothing confirms after a full turn, hold and alert; the steward walks the robot to an island.
- **Dock:** if the tag is readable lying down (V-66), confirm before standing; otherwise stand on the pad first, then read.
- **Auto-resume after a degraded stop:** only if odometry continuity held (no fall, lift or motion) and the monitor is OK. A correction above the jump limit while stopped → untrusted.
- **Relocalizing walk:**
  - only while continuity holds **and** the uncertainty circle is < ½ bay pitch;
  - 0.3 m/s, ≤15 m, forward only, footprint inflated by the circle radius.
- **Level change:** only after traversing a mapped connector. A completed climb-gait segment is the logged trigger. Tag IDs are unique per site, so a tag also names the level.
- **Proof:** replay and sim cold starts with the saved pose one pitch off, and with none. Pass: 0 walks before confirmation, 0 wrong confirmed starts in 20.
- **Cost:** about 1 pw + 2–4 extra plates per floor. **Can wait:** the relocalizing walk itself (build 1 holds and asks), reflector confirmation.

## SOL-05: Wrong bay vs moved marker; drift detector
- **Rule (marker as evidence about the localizer, never judged alone):**

  | Observation | Meaning | Action |
  |---|---|---|
  | Several landmarks share one offset (esp. ≈ one bay pitch, or a tag ID from the neighbouring bay) | Localizer wrong | **Untrusted**, stop |
  | One marker off, rest of island agrees | Marker moved | **Suspect**; quarantine after 3 agreeing passes, never while another check disagrees |
  | Only one marker visible, disagrees | Ambiguous | **Degraded**, seek next landmark; never quarantine |

- **Placement:**
  - islands of ≥3 irregular markers, ≥2 unique islands per floor;
  - a unique tag every few bays per corridor, plus start, park and swap spots, connectors and the dock;
  - a drift budget expressed in **bay pitches**.
- **Map from structure only:** columns, walls, slab edges, roof structure (the Mid-360 sees −7° to +52°, so the roof is in every scan); crop the floor band.
- **Drift detector, per area:**
  - trigger: p95 check-marker residual >0.10 m on two consecutive patrols that crossed the area, with ≥3 markers sighted;
  - a common offset everywhere (dock included) goes to the surveyor, not to a re-map;
  - after a tile re-map: seam markers within 10 m agree to 0.10 m, plus a seam-crossing replay;
  - register via G3 and activate at the dock.
- **Proof:**
  - moving one plate 0.3 m → suspect, then quarantined after 3 passes, no position change;
  - shifting the map one bay → untrusted, no plate quarantined.
- **Cost:** about 1 pw for the rule + 1 pw for residual logging and the trigger. **Operating cost:** surveyor 1 day per floor initially; re-survey 15–30 min a few times a month; re-map roughly monthly or less (structure-only map).

## SOL-06: Pin timing, calibration and sources
- **Pose:**
  - a buffered high-rate pose (≥100 Hz), interpolated at **mid-exposure**;
  - the 3D position from the **global-shutter depth frame**;
  - if the bearing comes from rolling-shutter colour: `t_row = t_mid + (row − H/2)/H × t_readout`;
  - grow the box a few pixels and take the **median depth**.
- **Clocks:**
  - NTP from the site server;
  - Jetson as **PTP master** for the Mid-360;
  - camera global time mapped to the system clock;
  - budget **<10 ms**;
  - no head-camera pins if it carries no capture time.
- **Calibration:**
  - camera/LiDAR-to-body on the bench at commissioning;
  - repeat after a remount, fall or firmware change, plus a monthly dock-plate check;
  - `calibration_version` on every C-02.
- **C-02 new fields:**
  - `position_source`, `calibration_version`, `site_frame_version`, `map_version`;
  - σ including time offset and calibration error.
- **Degraded sources:** depth only ≤3 m with enough valid pixels; then Mid-360; then map ray-cast; ground plane last, marked approximate.
- **Accuracy goal:** p95 pin error < ½ merge radius (about 0.5–0.75 m) for static classes. Tighter is wasted.
- **Proof:**
  - LED (strip) sync test with all offsets <10 ms, which also measures `t_readout`;
  - surveyed cones and pins at 2/5/10 m while walking: p95 <0.5 m at 10 m, and ≥95% of pins inside their 2σ.
- **Cost:** about 2 pw. **Can wait:** map ray-cast source, head-camera pins, automating the dock calibration check.

## SOL-07: Merge rules and re-projection
- Cap M3 inflation at **≤2× the base radius**. Detections with σ > base radius go to review as "position uncertain" instead of merging.
- Apply M3 even when M5 (tracker ID) matches.
- Set `level_id` of a pin from its height against the site model.
- **Line hazards as segments:**
  - snap to the drawing edge;
  - represent as an interval along the edge;
  - error measured cross-track;
  - merge rule: cross-track ≤ max(0.3 m, 2σ), direction within 15°, overlapping or gap ≤0.3 m;
  - resolved only when ≥90% of the length is seen clear.
- **Frame change:**
  - re-project with the same G2 rigid transform used for zones, with a "re-projected" badge;
  - **never overwrite**: keep the original observation, its frame and map versions, and the transform history;
  - a local survey correction re-projects per area and sends affected pins to review.
- **Detected-surface zones:**
  - store observation-time uncertainty; add enforcement-time `e_loc` once (never double-count);
  - shrink a zone only after **two clean patrols** covering old extent + margin;
  - time alone never clears a zone.
- **Proof:** L6 replay with seeded cases (two hazards 1 m apart, a cross-level hazard, a parked vehicle, a degraded pose, a frame change). Pass: no seeded pair merged, no single split more than once, all pins re-projected.
- **Cost:** 1–2 pw + about 1 pw for lines. **Target:** duplicates <10% of queue items.

## SOL-08: Day-0 vendor verification and control-path hardening
Do all of this **before the robot walks on site**:
1. **Traffic:** passive capture of PC1 and PC2 with 4G off and no internet Wi-Fi. No outbound connection may succeed.
2. **Radios:** check whether the Wi-Fi AP and BLE can be disabled. If not, no phone pairing on site and a weekly BLE check.
3. **LAN isolation** (scan 192.168.123.0/24 and .124.0/24):
   - only PC1 and PC2 on .123; PC2 never forwards;
   - R-1 alone in the namespace that reaches PC1;
   - Unitree DDS on its own domain;
   - **plus controls that actually authenticate:**
     - a host firewall on PC2 allowing only R-1 ↔ PC1;
     - R-1 as an unprivileged user;
     - **SROS2** on our ROS 2 graph.
4. **Command loss and takeover:**
   - measure the stop time;
   - detect handheld takeover by commanded-vs-measured velocity mismatch → pause;
   - a **300 ms watchdog on PC1's state stream** → abort + alert.
5. **Clean handover:**
   1. wait until standing;
   2. release the default motion program;
   3. confirm the release;
   4. start sending commands;
   5. at the end, send zero speed and hand back.
   - After any DDS stall >100 ms: send zero speed and redo the handover.
6. **Firmware:**
   - record and freeze the PC1 version; check that OTA can be held off;
   - keep 4G off and the robot Wi-Fi without an internet route;
   - check the version at boot and before every mission;
   - after a planned update, run a 2 h requalification.
7. **E-stop:**
   - **open-pins bench test**: with nothing plugged in, can the robot walk? If yes, a cut wire disables the stop, so test it before every session and do not count it as fail-safe;
   - use only a plain switch across pins 1–2.
8. **SBUS stays unconnected** (damps on radio loss).
9. **Active tests** (robot on a stand):
   - a spoofed Move from a laptop;
   - a BLE provisioning probe without a payload;
   - malformed-input BLE tests only on a spare unit.
- **Pass:**
  - no unexpected outbound traffic;
  - no host but PC2 can command PC1 (or the LAN is PC2-only by rule);
  - takeover detected ≤200 ms in 10/10;
  - 0 shaking in 20 boots;
  - no lurch after a 0.5 s DDS block.
- **Cost:** about 1 pw (arrival week) + about 1 pw pre-arrival (firewall, user separation, SROS2) + about 0.5 pw e-stop procedure + about 0.5 pw handover.

## SOL-09: Localization replay before the robot exists
- **Harness:** L6 replay on the **Orin NX kit**.
- **Data:**
  - GrandTour CON-1…CON-4 + one tight indoor mission (ANYmal-D with Mid-360, total-station ground truth);
  - apply the sensor-to-prism transform before comparing trajectories;
  - confirm the commercial licence; fallback: ConSLAM.
- **Fault injection:**
  - map shifted one pitch, rotated map;
  - moved and removed markers;
  - dropped and delayed scans, time offsets, clipped IMU;
  - wrong start pose.
- **Metrics:** time to detect; false alarms per patrol hour; **missed unsafe states** (footprint in buffer while state = OK).
- **Simulation:** a Gazebo floor with repetitive bays from the drawing (the cheapest place for wrong-bay starts). Do not build a Mid-360 scan-pattern plugin.
- **Cart rig:**
  - **Mount:** Mid-360 level at robot height (about 0.55 m), with the Orin NX, the same depth camera model (ideally two cameras for camera-to-camera timing) and pneumatic wheels.
  - **Sessions:** two, a week apart, on the planned routes past the plates, at 0.8 / 0.5 / 0.3 m/s, including stops and turns in place.
  - **Recording:** rosbag2 → MCAP on NVMe.
- **What the cart can set vs what needs the robot:**

  | Set from cart + public data (provisional) | Must wait for robot recordings |
  |---|---|
  | Check-marker residuals / OK-state integrity floor | Leg-vs-LiDAR threshold (needs Unitree leg odometry) |
  | Per-area drift baseline | Every 99.9th-percentile threshold (tails = gait events) |
  | Correction-consistency start values | Final integrity floor |
  | Degenerate places, marker read range | Pitch rate, motion blur, pin error budget |
  | Localizer + odometry CPU; camera timing; floor depth per surface | Tag reading while walking; extrinsic stability under impacts |

- **Proof:** 0 missed unsafe states over all injections; false alarms within target; the whole reserved group fits in its CPU with perception load.
- **Cost:** 3–4 pw + one sensor + two half-day sessions.

## SOL-10: Forward-only motion rules (blind rear)

| Manoeuvre | Build-1 rule |
|---|---|
| Normal navigation | **Never** command negative forward speed |
| Turn in place | Only where the swept circle (about 1.5 m) was seen clear ≤30 s ago, or on a painted circle; live monitoring of the swept footprint, stop on any intrusion or sensor dropout |
| Undock / failed dock | Stand, **turn 180° inside the shelter** (≥1.5 m wide, locked, keep-clear), walk out forward; else back off at 0.2 m/s on a painted lane |
| Slip / sinking | **Keep reverse**: retrace ≤1 m of the track just walked, 0.2 m/s, within 30 s, monitor OK; else hold |
| Inside a new forbid zone | R-8 checks the swept footprint through the rotation, turns toward the shortest never-deeper exit, walks forward; publish planned zones about 2 min early |
| Outside the allowed area | Hold → relocalize → if really outside, turn inward and walk back forward |
| Remote driving | Reverse blocked; only accompanied, 0.2 m/s, hold-to-move |
| Dead-end aisles | Enter only if a 1.5 m turning spot exists; else inspect from the mouth |

- Feed the Mid-360's rear returns into collision monitoring; they see tall things and people behind.
- **Proof:** half-day arrival test: a low box (0.2 m), a 0.5 m object and a person at 0.5/1/2 m behind and at the rear corners, plus a board-edged opening. Record what each sensor sees.
- **Cost:** about 1.5 pw. **Can wait:** a rear depth camera (about 1–2 pw) unless narrow dead ends or a narrow shelter force it.

## SOL-11: Drop-off check ahead
- The front depth cameras confirm floor to **d_stop(v) + 0.3 m** in **0.2 × 0.2 m cells**. A cell is "seen" when ≥50% of its pixels are valid and fit the floor plane. Fit the plane per frame (a 1° pitch error = about 5 cm at 3 m).
- **States:**
  - **missing** (valid depth >0.10 m below the plane, or an edge, in consecutive frames) → stop and hold;
  - **not seen** → slow to a speed whose d_stop fits ground already seen;
  - **false floor** → tracked separately; covers over openings are an inventory and keep-out matter.
- **Ground memory** for the blind strip (nearest visible floor about 0.9 m):
  - placement error ≤0.10 m;
  - expires after ≤1.5 m travel or 10 s;
  - cleared on slip, jump or dispute;
  - relative motion from LIO.
- **Not-seen limits:** below about 0.1 m/s → hold; not-seen for >3 m or 15 s → hold + "floor not seen" alert with a photo. Log not-seen spots by place and time of day.
- **Mid-360 is not** a floor-confirmation sensor in the 3–5.5 m band unless tested. Do not plan speeds above 0.8 m/s until the measured confirmed-floor distance supports them.
- **Proof:**
  - walk toward a board-edged gap and a down-stair at 0.3/0.5 m/s, 10 runs each: always stops before the edge;
  - a surface matrix (water, wet slab, sheeting, plywood over a hole, rebar) at 1–4 m, indoors and in sun.
- **Cost:** about 1–1.5 pw + replay.

## SOL-12: Stairs as mapped connectors
- Climb only from a **marked, tag-confirmed start** at the foot or top of a flight:
  1. square up to the flight;
  2. select the climb gait there.
- The remote operator commands the climb **through R-8** (C-04a), never with the handheld.
- Accompanied; **up flights only** in build 1; the flight and run-out area kept clear.
- The first stop is the normal stop through our stack; the e-stop is the last resort.
- **Gate:** commanded stop at the bottom, middle and top step, 5 runs each. The robot must hold a stable stand, or no stairs in build 1.
- **Cost:** about 1–2 pw.

## SOL-13: Compute
- Measure the reserved group (odometry + localizer + monitor + R-8 + nav) on the Orin NX kit with recorded bags and perception load at design temperature, **before arrival**.
- Budget the drivers we host after the reinstall.
- Rates: localizer 2–5 Hz, odometry 10 Hz.

## SOL-14: Re-mapping a live floor
- Default: **re-map by recording** a patrol-type mission on the active map. It is accompanied, at mapping speed, with every R-8 condition on, and the map is built at the dock.
- Mapping mode only on unmapped floors, or after a guarded **map retirement** of an area that can no longer localize:
  - hazards physically marked;
  - a person walks ahead;
  - neighbours stay active;
  - landmark confirmation on re-entry;
  - the area stays out of patrols until registered and activated.
- **Cost:** about 1 pw.

## SOL-15: Operability
- **Site robot steward:** 2 general-contractor staff per site, about 1 day of training each. They handle inspections after critical stops, accompany mapping walks and walk unconfirmed starts to markers, guided by the command center.
- **Feedback loop:** a reviewer tags every `safety_intervention` true or false (2–5 min/day). This is the only honest way to tune thresholds.
- False-stop and recovery targets as in SOL-01; duplicates <10% of the queue.

---

## Remove from build 1

| Remove | Replace with |
|---|---|
| L-4 GLIM map as live prior + its bake-off | C-24 robot map only |
| Leg odometry fused into the localizer | Leg-vs-LiDAR divergence check |
| Head LiDAR as localization input | Mid-360 only; head LiDAR for near obstacles if readable |
| Reflector constellations, continuous marker fusion | Tags only |
| Unitree relocalization as cross-check | The three independent checks |
| Backward walking | Forward-only rules (SOL-10) |
| Head camera as pin source | Depth cameras + Mid-360 |
| Weighted `loc_quality` as safety signal | Rule-driven C-01 state |

## Build plan and team (first pilot, about 6 months)

**Team:** 2 in-house engineers + 2 part-time contractors.

| Role | Seniority | Type | Owns |
|---|---|---|---|
| **Hire 1:** Localization / SLAM lead | Senior | In-house, full time (hire first) | LIO, map localizer, integrity monitor, C-01 state |
| **Hire 2:** Robotics integration (ROS 2, C++, Jetson) | Mid–senior | In-house, full time | Recorder, marker reader, pins, R-8 integration, performance |
| Map-processing engineer | Senior | Contractor, 6–10 pw | Offline SLAM, registration, signed C-24 (hand over before the end) |
| Calibration and field-test engineer | Mid | Contractor, from about month 3 | Calibration rig, cart recordings, arrival tests |
| Independent safety reviewer | — | Few days per gate | Reviews R-8 integration |
| Site robot stewards | — | 2 per site | On-site handling |

**Programs:**

| Program | Reuse | Write in-house | Effort |
|---|---|---|---|
| LIO + map localizer + localization core | Open LIO with native Livox support | Scan-to-map localizer, core, C-01 state, jump and relocalization logic | 8–14 pw |
| Marker reader | AprilTag 3 + apriltag_ros + TF2 | Marker map, quarantine, wrong-bay vs moved | 3–5 pw |
| Sensor recorder | rosbag2 + MCAP | Profiles, health monitor, run manifest | 2–4 pw |
| Map-processing job | Open3D, ConSLAM (eval) | Pipeline to signed C-24 | 6–10 pw |
| Pin placement | TF2, camera SDK | Everything (small, frame-specific) | 2–4 pw |

**Totals:** 21–37 pw, plus about 40% for integration, so **29–52 pw**. The top of the range leaves no slack. The biggest schedule risk is **hiring**: if the senior localization engineer starts after month 2, cut scope before adding people.

| Months | Focus | Done when |
|---|---|---|
| 1–2 | Hires, bench rig, recorder, LIO on recorded data | Full cart session with no lost messages; LIO scored against surveyed points |
| 2–4 | Map localizer, markers, first signed floor map, integrity checks | 0 wrong-bay errors on replay; map ≤0.10 m at checkpoints |
| 4–5 | Robot arrives; pins; thresholds re-set from robot data | Arrival tests passed; pin error in budget at walking gait |
| 5–6 | Accompanied runs, then limited pilot | All gates passed before any unattended patrol |

## First-week arrival test list (condensed)
1. **PC2:** backup and inventory → reflash → SDK command check.
2. **Stop path:**
   - command-loss and braking distances (normal / PC2 off / cable unplugged);
   - takeover detection;
   - e-stop open-pins check;
   - handover and DDS-stall tests.
3. **Security:** traffic capture, LAN and DDS scan, spoofed Move, BLE probe, firmware recorded.
4. **Geometry:**
   - walking envelope from video;
   - rear blind-spot test;
   - drop-off approach test;
   - dock 20× turn test;
   - tag read range lying and standing (V-66).
5. **Localization:** SP-02 with cold starts in repetitive bays, injected offsets, CPU at temperature, and check-marker residuals against surveyed plates.
