# Robot workflow: Unitree AS2 construction-site patrol robot

**What this is:** the end-to-end operating workflow of the robot. It starts with the client's design (review pack + Addendum 1). The changes recommended in the review (Written review, Clarifications of Nov 11) are built in. Each step is marked:

- **[spec]**: as specified by the client
- **[fix]**: changed or added by the review; the reason is in `02-ISSUES.md`, the detail in `03-SOLUTIONS.md`
- **[open]**: depends on a fact still to be verified on the robot (V-## items)

All numbers are **starting values to measure on the AS2**, not field-proven settings.

---

## 1. The system at a glance

### 1.1 Mission
Robots patrol a construction site on a schedule. A camera detector finds hazards (missing guardrail, open shaft, worker without harness). Each finding becomes a **pin on the construction drawing**, reviewed by the site team in a web **command center**. The robot also does mapping runs and can park to watch an activity. A remote expert may drive it inside an allowed area. It must keep working with **no internet**.

### 1.2 Hardware split

| Part | PC1: Unitree (sealed) | PC2: ours |
|---|---|---|
| Computer | Unitree mainboard, 8-core | Jetson Orin NX 16 GB, reflashed to JetPack 6.2 / Ubuntu 22.04 / ROS 2 Humble |
| Owns | Walking, balance, stairs gait, getting up, head camera, head LiDAR (64–128 line) | Localization, navigation (Nav2), keep-outs, safety supervisor, perception, pins |
| Sensors on it | Head HD camera (135°), head LiDAR 360° × 189° | **Livox Mid-360** (main localization LiDAR, −7° to +52° FOV, 0.22 m above base ref.), **3× depth cameras** (front/left/right, assumed D435i), **no rear camera** |
| Interface | Accepts `SportClient.Move` (vx ±3.5, vy ±0.5 m/s, vyaw ±2.5 rad/s), `Damp`, `StandUp/Down`, recovery over DDS on 192.168.123.0/24 | Sends those commands through **one** adapter (R-1) |
| Other | Robot Wi-Fi/BT/4G, Unitree cloud (MQTT, OTA), handheld remote = top authority | Own Wi-Fi client to the site server; LoRa on an ESP32 board |

Body: about 18–20 kg, up to 3.7 m/s, 25 cm step, IP54, 648 Wh battery (about 2.5 h with 15 kg payload).

### 1.3 Software units on the robot

```mermaid
flowchart LR
  subgraph PC2["PC2: Jetson Orin NX (ours)"]
    R2["R-2 Localization<br/>RKO-LIO + map localizer"]
    IM["Integrity monitor [fix]<br/>markers · correction consistency · leg-vs-LiDAR"]
    R3["R-3 Navigation<br/>Nav2 + keep-outs"]
    R4["R-4 Mission executive<br/>behaviour trees"]
    R5["R-5 Perception<br/>detector + pins"]
    R7["R-7 Link agent<br/>outbox / flight recorder"]
    R8["R-8 Safety supervisor<br/>velocity gate · watchdog"]
    R1["R-1 Platform adapter<br/>sole access to PC1"]
  end
  PC1["PC1: Unitree locomotion (sealed)"]
  R2 --> IM --> C01(("C-01 pose<br/>+ state + σ"))
  C01 --> R3 & R8 & R5
  R4 -- "C-18 abstract ops" --> R3
  R3 -- "speed request" --> R8 -- "gated Move" --> R1 --> PC1
  R5 -- "C-02 detections" --> R7
  R8 -- "C-05 safety events" --> R7
```

**Who decides what:**
- **R-4** decides *what to do next*. It never drives motors.
- **R-3** decides *how to get there*.
- **R-8** decides *whether motion is allowed*. It can slow or stop the robot, **never move it** (invariant I12).
- **[fix]** The integrity monitor is the **single owner of "is the position right"**. Every other rule reads its state: start, resume, margins, relocalizing walk, pins.

### 1.4 Safety layers (strongest first)

| Layer | What | Note after review |
|---|---|---|
| L0 Physical | Hardware e-stop (GH1.25, zero torque) | **[open]** May not be fail-safe if a cut wire does not trigger it. Check with an open-pins bench test |
| L1 R-8 supervisor | Velocity gate + watchdogs + condition table | **[fix]** Now the *only* obstacle, drop-off and keep-out protection: Unitree's own obstacle stop and stair perception do **not** act under SDK control (Nov 5 facts) |
| L2 R-3 navigation | Keep-out map, speed zones, recovery | Plans against the **same inflated margin** R-8 enforces |
| L3 R-4 executive | Wait / skip / return policies | |
| L4 Cloud / command center | Risk-reducing commands only | Never relied on for immediate safety |

---

## 2. Lifecycle overview

```mermaid
flowchart TD
  A["0 · Site setup<br/>drawing, control points, plates, dock, zones"] --> B["1 · Commissioning (day 0)<br/>SP-01 reflash · security · stop tests"]
  B --> C["2 · Mapping walk<br/>accompanied, recorded"]
  C --> D["3 · Map processing<br/>offline SLAM → register ≤0.10 m → sign C-24"]
  D --> E["4 · Boot & position confirmation"]
  E --> F["5 · Start checklist (A4)"]
  F --> G["6 · Undock"]
  G --> H["7 · Patrol loop<br/>localize → check → plan → gate → move → detect → pin"]
  H -->|state not OK| I["8 · Degraded / recovery"]
  I --> H
  H --> J["9 · Return, dock & charge"]
  J -->|resume ≥90%| E
  H -->|stop event| K["10 · Stop & restart matrix"]
  K --> E
  H -->|drift trigger per area| L["11 · Area re-map"]
  L --> D
```

---

## 3. Phase by phase

### Phase 0: Site setup (once per site, updated as the site changes)
1. **[spec]** The site team uploads the drawing and marks control points (site frame).
2. **[spec]** The surveyor places marker plates (30 cm AprilTag + survey target + reflector ring) in **islands and corridors** (about 8–15 per floor). Deliverable: a DD-07 CSV (point, kind, coordinates, floor, CRS, σ), a control/check split, ≥3 drawing reference points, and a residual report.
3. **[fix]** Placement rules for repetitive column bays:
   - islands of ≥3 markers, irregular, ≥2 uniquely patterned islands per floor;
   - a unique tag every few bays along each corridor;
   - a tag at every start, park and battery-swap spot, at connectors (stairs/ramps) and at the dock.
4. **[spec]** Dock kit: Unitree pad + charger inside a **shelter** with a surveyed 15 cm docking marker.
5. **[fix]** Paint keep-clear areas:
   - a **1.5 m turning circle** at every home station, park spot, swap spot and pre-dock pose;
   - keep the shelter floor clear and the shelter locked while charging.
6. **[spec]** Keep-out zones (excavations, crane swing) are drawn, signed (C-03) and pushed to the robot. **[fix]** Every known floor opening is a keep-out whether covered or not.
7. **[fix]** First mapping walk also records every dead-end aisle and whether it has a 1.5 m turning spot.
8. **[fix]** Name and train a **site robot steward**: 2 people from the general contractor, about 1 day each.

### Phase 1: Commissioning, day 0 (before the robot walks on site)
1. **[spec]** SP-01: full PC2 image backup. **[fix]** Record **every topic, service and process** on PC2 with the robot walking, so nothing we need disappears silently.
2. **[spec]** Reflash PC2 to JetPack 6.2 / Humble, then confirm SDK commands to PC1 (stand, slow Move, damp, recovery).
3. **[fix]** Security and stop checks:
   - passive traffic capture with 4G off;
   - LAN and DDS scan of 192.168.123.0/24 and .124.0/24;
   - spoofed-Move test from a laptop with the robot on a stand;
   - BLE advertising check;
   - firmware version recorded and frozen.
4. **[fix]** Stop-path tests:
   - command-loss stop distance (PC2 off / cable unplugged) at 0.3, 0.5 and 0.8 m/s;
   - braking at the same speeds;
   - handheld-takeover detection;
   - e-stop open-pins check;
   - clean handover (20 boots, no shaking);
   - 0.5 s DDS block → no lurch.
5. **[fix]** Measure the walking envelope (footprint incl. payload and cage, from video) and behind-the-robot blind spots.
6. **[spec]** SP-02 localization trials (A-1…A-9). **[fix]** Add: cold starts in the most repetitive bays, injected one-pitch map offset and slow creep, and CPU at design temperature with perception load.

### Phase 2: Mapping walk
- **[spec]** On a floor with **no registered map**: Mapping mode, accompanied (it switches off `keepout_inside`, stale-version and localization-floor checks).
- **[fix]** On a floor that **already has a map and zones**: record the re-map as a **patrol-type mission on the active map**, accompanied, at mapping speed, with every R-8 condition on.
- **[fix]** If the old map can no longer localize an area:
  1. **retire** that area's map (a guarded, logged action like removing a zone);
  2. physically mark the hazards;
  3. map it in Mapping mode with a person walking ahead;
  4. keep the area out of patrols until the new tile is registered and activated.
- **[fix]** Recorder: rosbag2 → MCAP on a dedicated NVMe, no on-the-fly compression, a per-topic count and gap check at the end. Bad runs are marked unusable automatically.

### Phase 3: Map processing (offline, at the site server or cloud)
1. **[spec]** Offline SLAM with loop closure, then register to the drawing through surveyed control points. **Gate: ≤0.10 m at checkpoints.**
2. **[fix]** Build the localization map from **structure only**: columns, walls, slab edges, roof structure. Crop the floor-level band where stock and materials move.
3. **[spec]** Sign the robot map (C-24). **Activation only at the dock, never during a mission.**
4. **[fix]** The dense GLIM map (L-4) stays offline (3D view, change detection). It is *not* the live prior in build 1.
5. **[fix]** Per-area tile re-map: check seams. Check markers within about 10 m of a tile boundary must agree within 0.10 m in both tiles, and one seam crossing is replayed before activation.

### Phase 4: Boot and position confirmation

```mermaid
stateDiagram-v2
  [*] --> PowerOn
  PowerOn --> Seeded: saved pose = seed only (never confirmation)
  Seeded --> StandOnly: may stand + turn in place ONLY on painted circle / in shelter
  StandOnly --> Confirmed: scan-match hypothesis + independent confirmation (tag ID & surveyed position agree ≤0.15 m, or 2 markers of an island)
  StandOnly --> AskPerson: nothing confirms after a full turn
  AskPerson --> Confirmed: steward walks robot to nearest island
  Confirmed --> StartChecklist
```

- **[fix]** Until the position is confirmed, the robot may stand and turn in place, **nothing else**, and only on a painted circle or in the shelter.
- **[open]** In the dock: if the depth cameras can read the 15 cm tag while lying down (V-66), confirm before standing; otherwise stand first, then read.
- **[fix]** Wrong floor: `level_id` changes only after traversing a mapped connector (stairs/ramp). A fix on another level without that traversal = **lost**.
- **[fix]** Every e-stop or fall is a **cold start**. After a fall, auto-recovery is off with the payload: a person rights the robot, then a calibration self-check runs.

### Phase 5: Start checklist (A4) — all must pass

| Check | Rule |
|---|---|
| Battery | ≥ 60% **and** energy for route + return + reserve |
| Versions | Applied set = latest signed site manifest (zones, frame, settings, model, **map**) |
| **Position [fix]** | Integrity state OK **and position confirmed by an independent landmark this session** (`loc_quality` alone is not enough) |
| Health | Sensors fresh, no active critical stop, R-8 in Enforce |
| Firmware [fix] | PC1 version matches the frozen manifest; refuse mission on mismatch |
| Authority | Start is risk-increasing: primary channel + capability (or LoRa template when enabled) |

### Phase 6: Undock
- **[spec]** Stand up, back off to the pre-dock pose (about 1 m).
- **[fix]** Replace the back-off with:
  1. check both sides with the side depth cameras and the doorway with the Mid-360's rear returns;
  2. **turn 180° in place inside the shelter** (needs ≥1.5 m clear inner width);
  3. walk out **forward**.
- If the shelter is narrower than 1.5 m, keep the back-off as the one reverse: 0.2 m/s along a painted keep-clear lane.

### Phase 7: Patrol loop (the core runtime cycle)

```mermaid
flowchart LR
  S["Sensors<br/>Mid-360 10 Hz · IMU · leg odom (PC1) · 3× depth"] --> O["RKO-LIO odometry 10 Hz"]
  O --> L["Map localizer 2–5 Hz<br/>on signed C-24"]
  L --> J{"Jump / accumulation rules"}
  J --> M["Integrity monitor<br/>3 independent checks"]
  M --> P(("C-01 @10 Hz<br/>operative pose · σ · state · level"))
  P --> N["R-3 plans with<br/>inflated margin"]
  N --> G{"R-8 gate"}
  G -->|allowed| X["PC1 walks"]
  G -->|slow / stop| X
  P --> D["Perception: detect → pin<br/>(buffered pose @ mid-exposure)"]
  D --> Q["Merge M1–M6 → review queue"]
```

**7a. Localization [spec + fix]**
- RKO-LIO odometry at 10 Hz plus the `lidar_localization_ros2` map localizer at 2–5 Hz on the Mid-360, against the robot's own signed per-floor map. FAST-LIO2 is compared on arrival.
- Jump rule: a single correction >0.3 m or >5° is **untrusted** until resolved.
- **[fix] Accumulation:**
  - **net** correction over a 10 m window >0.3 m / 5° → untrusted (catches slow drift);
  - **sum** of correction sizes >0.6 m → degraded (localizer flipping between two fits).
- **[fix] While a correction is disputed,** C-01 publishes the **odometry position as the operative position**, with the disputed correction in a separate field. R-3, R-8 and pins all use that one position.
- How a dispute ends:

  | Disputed correction | Ends when |
  |---|---|
  | ≤1 m | consistency over ≥5 m within 0.1 m **and** the leg-vs-LiDAR check passes, **or** a landmark |
  | 1 m to half a bay pitch | landmark only (degraded, limp speed toward the next landmark) |
  | > half a bay pitch | straight to **untrusted** |
  | any size, unresolved past the drift budget | **untrusted** |

**7b. Integrity monitor [fix]**: separate from R-2 and R-8, under 0.3 core. Three checks, each independent of the scan match:
1. **Landmarks:** predicted vs observed marker positions, plus "expected but not seen".
2. **Correction consistency:** the accumulation rules above.
3. **Leg vs LiDAR odometry:** divergence over the window, plus **freshness**. A leg-odometry stream that stops advancing for 300 ms is a failed check (the signature of a hung motion side).

**Combination is a rule, not a weighted score:**

| State | Trigger | Robot does |
|---|---|---|
| **OK** | all checks pass | normal speed caps |
| **Degraded** | any one check fails, or sum-of-corrections limit exceeded | slow; margin gets the integrity term; seek the next landmark |
| **Untrusted** | two independent checks fail, a landmark contradiction (several markers share one offset), net-correction limit exceeded, or a dispute > half a pitch | **stop and hold**; needs landmark confirmation |
| **Lost** | localizer failure / fix on the wrong level | stop; relocalization protocol |

**7c. Navigation and the safety gate**
- **[fix]** Effective keep-out boundary = **polygon + e_align + e_loc + d_stop(v)**:
  - **e_align:** map registration residual (≤0.10 m).
  - **e_loc:** max(2σ, integrity floor). The floor is the measured p99 of check-marker residuals; in degraded, add the disputed correction.
  - **d_stop(v):** v × (loop 50 ms + intervention ≤100 ms + command-to-zero) + measured braking. It must also cover the **PC2-crash walk-on** (undisclosed PC1 timeout + braking).
- **[fix]** Footprint = **walking envelope** incl. payload and cage (not the 720 × 378 mm stand outline).
- **[fix]** Speed caps:

  | Where | Cap |
  |---|---|
  | Open slab | 0.8 m/s |
  | Within 2 m of a forbid zone | 0.5 m/s |
  | Near people | 0.3 m/s (2 m bubble + 3 m slow ring) |
  | Limp mode | 0.3 m/s |

- **[fix]** R-3 plans against the **same inflated margin** R-8 enforces. If R-8 stops the robot at the same boundary twice in one mission, the mission holds and alerts (no third attempt).
- **[fix]** Motion rules (no sensing of low obstacles behind the robot):
  - **no backward walking**;
  - turn in place only where the swept circle was seen clear within 30 s, or on a painted circle, with live monitoring during the turn.
- **[fix]** Drop-off check ahead: the front depth cameras confirm floor out to d_stop(v) + 0.3 m in cells of 0.2 × 0.2 m.

  | Cell state | Robot does |
  |---|---|
  | **Missing** (a drop seen) | stop and hold |
  | **Not seen** (too few valid pixels) | slow to a speed that fits ground already seen (memory ≤10 s / ≤1.5 m travel); hold if not-seen lasts >3 m or 15 s |
  | Never-seen cell | never stepped onto |

- **[fix]** Stairs: **mapped connectors only**, entered from a marked, tag-confirmed start. Remote operator drives through R-8 (not the handheld). Accompanied, **up flights only** in build 1.

**7d. Perception and pins**
1. **[spec]** The detector finds a hazard; the pin is placed in the site frame.
2. **[fix]** Pose = buffered high-rate pose (≥100 Hz), interpolated at **mid-exposure**.
   - Take the 3D position from the **global-shutter depth frame**.
   - If the bearing must come from rolling-shutter colour, time it at the box-centre row.
3. **[fix]** Clocks:
   - Jetson disciplined by NTP from the site server;
   - Jetson as PTP master for the Mid-360;
   - camera timestamps mapped to the system clock;
   - inter-sensor offsets under 10 ms.
4. **[fix]** Position source order:

   | Order | Source | Condition |
   |---|---|---|
   | 1 | Depth | ≤3 m, enough valid pixels |
   | 2 | Mid-360 points in the box | |
   | 3 | Map ray-cast | map error added to σ |
   | 4 | Ground plane | marked approximate; life-safety classes go to review |

5. **[fix]** C-02 carries:
   - `capture_time`, `calibration_version`, `position_source`, `site_frame_version`, `map_version`;
   - σ including time offset and calibration error.
6. **[fix]** Merge (M1–M6):
   - the σ inflation is capped at 2× the base radius, and high-σ detections go to review as "position uncertain";
   - **line hazards** (slab edges, guardrails) merge as intervals along an edge;
   - a line hazard resolves only after ≥90% of its length is seen clear.
7. **[spec]** The command center review queue. **[fix]** Every `safety_intervention` is tagged true/false by a reviewer (2–5 min/day), which is the threshold-tuning loop.

### Phase 8: Degraded operation and recovery
**[spec]** Relocalization protocol, degraded → lost:
1. stop and re-match the scan within the uncertainty circle;
2. turn in place;
3. walk slowly (at most 15 m) to the nearest landmark;
4. hold and ask a person.

**[fix] Limits:**
- the relocalizing walk only while odometry continuity holds **and** the uncertainty circle is smaller than half a bay pitch;
- limp speed 0.3 m/s, forward only, footprint inflated by the circle radius;
- turns only where the swept circle was seen clear;
- auto-resume after a degraded stop only if odometry continuity held during the stop **and** the monitor is OK.

**[spec] Degradation matrix:** each process restarts with backoff (3 attempts) and only its dependants are lost:

| Process that failed | Robot does |
|---|---|
| Perception | limp mode |
| Link agent | continues offline |
| Executive | holds |
| Navigation or localization | stops |
| R-8 | stops by design |

### Phase 9: Return, dock and charge
1. **[spec]** Return when energy < energy-to-dock + 15% reserve.
2. **[spec]** Docking:
   1. go to the pre-dock pose (about 1 m);
   2. detect the marker and fine-align;
   3. walk onto the pad and lie prone;
   4. confirm charging current.
   - On failure, retry ×2, then go to the home station and alert. Target ≥90%.
3. **[fix]** After a failed dock: turn in place at the painted pre-dock circle (no back-off), then retry.
4. **[spec]** Resume after reaching 90% if the run is still in its window.
5. **[spec]** Battery critical → **safe park**: flat, out of walkways and stairs; sit; P1 alert + LoRa beacon.

### Phase 10: Stops and restarts (B1a, condensed)

| Stop cause | Restart by |
|---|---|
| Person/obstacle in near zone | Automatic when clear N s |
| Localization degraded / stale sensor | Automatic **only if odometry continuity held + monitor OK [fix]**, else a person |
| Untrusted position [fix] | Landmark confirmation (automatic if seen), else a person |
| Inside keep-out / unsigned versions | Person (on site or remote, primary channel) |
| Fall without collision | Self-check + remote confirmation after video review |
| Collision, supervisor fault | Person on site, inspection checklist |
| Handheld used / paused | Person, full start checklist |
| PC1 state stream silent 300 ms [fix] | Mission aborted + alert |
| Both links lost ≥600 s | Finish the current station, return to dock, resume on reconnect |

### Phase 11: Keeping the map true (weekly change)
1. **[fix]** Check-marker and landmark residuals are logged on **every patrol, per area**.
2. **[fix]** Re-map trigger: p95 residual >0.10 m on two consecutive patrols that crossed the area, with ≥3 check markers sighted there.
3. **[fix]** A **common offset everywhere** (dock included) is a survey/frame problem. Send it to the surveyor, not to a re-map.
4. **[fix]** Moved marker vs wrong bay:

   | What the markers show | Meaning | Action |
   |---|---|---|
   | Several markers share one offset | localizer wrong | **untrusted** |
   | One marker off, rest of its island agrees | marker moved | **suspect**; quarantine only after 3 agreeing passes |
   | Single marker in view, disagrees | ambiguous | **degraded**; never quarantine on this evidence |

5. **[spec]** The site manager schedules the re-map, which goes back to Phase 2 for that tile only.
