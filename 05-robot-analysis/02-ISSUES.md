# Issues: where the robot's design breaks

**Scope:**
- how the robot knows where it is;
- how it notices when it is wrong;
- how a camera finding lands on the drawing;
- the vendor body and stop paths that all of this rests on.

**Severity** = consequence × cost to fix later:
- **Critical:** someone can be hurt, and the fix is expensive once code exists.
- **High:** a safety or operability failure that is cheap now and expensive later.
- **Medium:** quality or operability.

**Verdicts:** Broken · Cannot tell · Clear.

The fix for each ID is in `03-SOLUTIONS.md` under the same ID.

---

## 0. The root problem in one paragraph

Every keep-out guarantee on this robot reduces to one question: *is the pose right?* As specified, the only answer comes from the program that produced the pose: the localizer's own `loc_quality` and σ. On a building with **identical column bays**, a scan matcher can lock onto the neighbouring bay with a fit as good as the right one. Then:

1. Quality stays high and σ stays small.
2. The keep-out margin does not grow.
3. R-8 dutifully enforces every keep-out **in the wrong place** while every check reports OK.

Under SDK control, Unitree's own obstacle stop and stair perception are **off** (Nov 5 facts), so nothing sits behind our software except the hardware e-stop. Most issues below are variations of this: *a failure the system cannot see because it only asks the component that failed.*

```mermaid
flowchart LR
  A["Identical bays / slow drift / bad cold start"] --> B["Localizer converges on the wrong place<br/>high loc_quality, small σ"]
  B --> C["Margin = 0.5 m + 2σ stays small"]
  C --> D["R-8 checks footprint vs WRONG pose"]
  D --> E["Robot enters excavation / crane radius<br/>while every check says OK"]
  F["No Unitree obstacle stop under SDK"] --> E
  G["Acceptance counts violations vs robot's own pose"] --> H["Tests pass: 0 violations"]
  B --> H
```

---

## 1. Issue register

| ID | Issue | Verdict | Severity | Area |
|---|---|---|---|---|
| ISS-01 | Confident-but-wrong position is invisible | Broken | **Critical** | Localization integrity |
| ISS-02 | Live localizer and prior-map gating have holes | Cannot tell (direction sound) | High | Localization |
| ISS-03 | Keep-out margin trusts the localizer's own σ | Broken | **Critical** | Safety margin |
| ISS-04 | Position at power-on can be one bay off | Broken | **Critical** | Start / restart |
| ISS-05 | Markers on a changing floor: wrong bay vs moved marker | One rule missing | High | Landmarks |
| ISS-06 | Pin placement from a walking body | Cannot tell (fields undefined) | Medium | Perception → drawing |
| ISS-07 | Merge rules join separate hazards; pins not re-projected | Broken (2 places) | Medium | Semantic map |
| ISS-08 | Vendor body: command paths, stops, cloud, radios | Cannot tell | **Critical** | Platform trust |
| ISS-09 | Localization not in replay tests | Broken | High | Verification |
| ISS-10 | Blind behind the robot (low obstacles, openings) | Broken | High | Motion safety |
| ISS-11 | Drop-offs and down-stairs ahead not detected | Broken | **Critical** | Motion safety |
| ISS-12 | Stairs without terrain perception | Broken | High | Motion safety |
| ISS-13 | Compute budget may not fit on the Orin NX | Cannot tell | High | Platform |
| ISS-14 | Re-mapping a live floor in Mapping mode | Broken | High | Map lifecycle |
| ISS-15 | Operability: false stops, no on-site technician | Risk | High | Operations |

---

## 2. Issues in detail

### ISS-01: Confident-but-wrong position is invisible
- **Today:**
  - Failure is detected only through `loc_quality` and σ, both produced by the same scan match that is wrong.
  - Margins = 2σ.
  - Jump rule: a single correction >0.3 m / 5° is untrusted until confirmed over 5 scans.
- **Mechanism:**
  - **Wrong-bay match:** identical bays give two fits with equal scores, so quality stays high and σ stays small.
  - **Slow drift:** corrections under 0.3 m are never accumulated, so a localizer creeping 0.1 m per correction never trips the rule.
  - **Cold start:** there is no prior, so the jump rule cannot apply.
  - **After a stop:** auto-resume after 5 s "stable" also accepts a *stable wrong* match.
  - **Silent motion-side hang:** PC1 stops publishing odometry while the Jetson looks healthy. A published Go2 EDU case shows the only sign was a growing timestamp gap.
- **Consequence:** confident wrong position near people and zones.
- **Evidence from the field:** a published pole-landmark localizer was "confident about its wrong position" with a 2.47 m mean error, against 0.20 m elsewhere. ROLL's success fell from 98.9% to 0.7% without an odometry-consistency check.

### ISS-02: Live localizer and prior-map gating have holes
- **Today:** RKO-LIO + `lidar_localization_ros2` on the robot's own map; dense GLIM map (L-4) possibly as prior later; jump rule 0.3 m / 5° over 5 scans.
- **Holes:**
  1. A **real jump after a slip** is held as untrusted for 5 outputs while the robot keeps walking on drifting odometry. C-01 carries one position, but the spec asks R-8 to check against two.
  2. **Slow drift never triggers** (no accumulation).
  3. **Offline dense map as live reference:** a registration error becomes a confident live error, and it adds a second map lineage to sign and roll back.
  4. **Manufacturer relocalization as a cross-check:** another LiDAR scan matcher on the same geometry. It fails the same way in a wrong bay, and the PC2 reinstall removes it anyway.
  5. **PC2 reinstall** can silently remove topics we need (head LiDAR publisher, camera drivers).
- **Unknown:** no independent evaluation of `lidar_localization_ros2`; no legged result for RKO-LIO. On construction run CON-4, published errors are 1.84 cm (SR-LIO), 8.79 cm (FAST-LIO2) and 18.8 cm (GLIM). No method dominates.

### ISS-03: Keep-out margin trusts the localizer's own σ
- **Today:** zone + 0.5 m buffer (min 0.3) + 2σ; acceptance = "0 violations".
- **Mechanism:**
  - A wrong-bay or creeping pose has small σ, so the margin is 0.5 m against an error of **metres**.
  - The margin is missing several terms:
    - stopping distance at patrol speed (no patrol speed set);
    - latency;
    - body pitch on ramps;
    - a defined footprint.
  - **PC2 crash** (fact 2): none of our checks run. PC1 keeps the last speed for an undisclosed timeout, then brakes, with no Unitree obstacle stop in between.
  - Acceptance "0 violations" is judged against the **robot's own pose**, so a wrong pose produces zero violations by its own count.
- **Consequence:** keep-outs pass acceptance and fail on site.

### ISS-04: Position at power-on can be one bay off
- **Today:** start checklist = `loc_quality` above a floor + "map aligned". No marker sighting required. The saved pose may be wrong after a battery swap, safe park or fall.
- **Mechanism:** a plausible scan match in the wrong bay passes both checks. The jump rule does not apply at cold start.
- **Extra risks:**
  - **Turn in place at boot** swings the rear into ground nobody has checked (no rear sensing).
  - **Relocalizing walk "to the nearest landmark"** may walk toward the wrong one once the uncertainty exceeds half a bay pitch.
  - **Wrong floor:** a fix on another level with no stair or ramp traversal.
- **Consequence:** the robot starts a patrol one bay off, enforcing zones in the wrong place.

### ISS-05: Markers on a changing floor: wrong bay vs moved marker
- **Today:** DD-07 has 3 landmark classes, islands and corridors, quarantine of a marker seen >0.15 m off "while the localizer agrees with the map", and a re-map above 0.10 m drift.
- **Mechanism:** a localizer in the wrong bay *also* agrees with the map. The robot can therefore **quarantine a good marker** and remove the very check that would have caught the error.
- **Also undefined:** what measures the 0.10 m drift; whether it is evaluated per area; what a common offset means.
- **Site reality:** weekly change happens at floor level (stock, pallets, materials), so a map built from everything goes stale quickly.

### ISS-06: Pin placement from a walking body
- **Today:** "synchronised capture timestamps required". Source order: depth → Mid-360 → head LiDAR → map → ground plane.
- **Mechanism:**
  - **Timing:** at 20–30°/s pitch rate, a 50 ms timing error is about 1–1.5°, which moves a pin at 10 m by **17–26 cm**.
    - `pose_ref` points to a lossy 5–10 Hz C-01, so the nearest pose can be 100 ms away.
    - The D435 colour sensor is **rolling shutter**. Edge rows are exposed 7–15 ms from mid-frame, so mid-frame timing alone breaks the 10 ms budget.
  - **Calibration and head camera:**
    - calibration is not versioned on C-02, so a reseated camera shifts pins with no trace;
    - head-camera timestamps are unknown (compressed 720p).
- **Consequence:** pins land a bay off or merge wrongly, and reviewers stop trusting positions.

### ISS-07: Merge rules join separate hazards; pins not re-projected
| Rule | Failure |
|---|---|
| M1 | Two hazards of one class within the radius (two missing guardrail stretches 1 m apart) merge; one fix + one absence pass resolves both |
| M2 | A mezzanine-edge hazard seen from below gets the robot's level |
| M3 | **Radius inflated by σ with no cap**: a degraded pose (σ 1 m) swallows neighbours |
| M4 | A vehicle parked >300 s is counted twice (acceptable for 1-day groups) |
| M5 | A tracker ID switch merges two objects regardless of distance |
| Lines | Point radius fails on line hazards both ways: separate stretches merge, one long stretch splits |
| Frame change | Pins have no `site_frame_version` / `map_version` and are never re-projected, so old pins stay in the old frame |

### ISS-08: Vendor body: command paths, stops, cloud, radios
| Finding | Why it matters |
|---|---|
| PC1 accepts SDK/DDS commands from **any host** on 192.168.123.0/24, unauthenticated | A payload device or compromised process drives the legs without R-8 |
| **Handheld remote is top authority** | Any handheld driving bypasses R-8; takeover signal unverified (V-61) |
| Undisclosed **command-loss timeout** | After a PC2 crash, the robot walks on for an unmeasured distance |
| **No manufacturer obstacle stop under SDK control** (fact 1) | No backstop behind our margin |
| Hardware e-stop (GH1.25, zero torque): whether a **cut wire triggers or disables it** is contradictory | Cannot be counted as fail-safe until bench-checked |
| SBUS = radio receiver that **damps on signal loss** | A radio dropout in a steel building drops the robot, possibly on stairs |
| MQTT cloud link + **OTA over Wi-Fi when battery >30%** | "Frozen firmware" holds only while the robot never reaches the internet |
| Wi-Fi AP and BLE may stay on | Published Unitree BLE root exploits (UniPwn, CVE-2025-35027) on Go2/B2/G1/H1 show the risk class |
| Handover overlapping the default motion program **shakes the robot**; reliable keep-all DDS topics can **burst queued commands** after a stall | Lurch at start or after a network hiccup |
| Motion-side hang with dead handheld (published Go2 EDU, 1 in 80 runs) | The handheld is not a reliable stop either |

### ISS-09: Localization not in the replay tests
- **Today:** replay covers perception and merging only.
- **Mechanism:** the integrity monitor, jump rule, start rule and marker rule are first exercised **on the real robot near people**. Thresholds get set by guesswork and tuned by complaint. The CPU fit is unknown until PC2 is running.

### ISS-10: Blind behind the robot
- **Mechanism:** the Mid-360 is level with its lowest beam at −7°. At about 0.55 m height it first reaches the floor about 4.5 m away, so an object 1 m behind is seen only if taller than about 0.43 m.
  - Invisible behind the robot: pallets, rebar, cable drums and, above all, **floor openings and slab edges**.
  - There is no rear camera, and the payload or cage may mask the rear view.
- **Affected manoeuvres:** backward walking, turns in place, dock back-off, exits from a newly active zone, remote driving in reverse.

### ISS-11: Drop-offs and down-stairs ahead not detected
- **Mechanism:**
  - Under SDK control the robot uses **none of its own perception**.
  - Known slab edges are keep-outs, but an **opening not on the drawing** is caught by nothing.
  - The depth cameras have a blind strip ahead (nearest visible floor about 0.9 m).
  - The Mid-360 cannot see the floor inside 4.5 m.
- **Surface traps:**
  - water, glossy or wet concrete and clear sheeting give "not seen" or false holes;
  - **plywood or sheeting over an opening gives "false floor"**, which geometry can never clear.

### ISS-12: Stairs without terrain perception
- **Mechanism:** the climb gait is selected through the SDK, but stair terrain perception is not applied under SDK control.
  - A down-flight looks like missing floor to any drop-off check.
  - The handheld bypasses R-8.
  - Damping or e-stop on a stair drops the body where it stands.

### ISS-13: Compute budget may not fit on the Orin NX
- **Estimate:** localization 2–3 cores + navigation 1–2 + R-8 <0.5 = up to **5.5 cores against 4 reserved**. Drivers we must host after the reinstall add to that.
- **Effect:** at 50 °C, late or stale poses become **stops** (operability) or **late stops** (safety).

### ISS-14: Re-mapping a live floor in Mapping mode
- **Mechanism:** Mapping mode is meant for unmapped floors. It switches off `keepout_inside`, stale-version and localization-floor checks. Using it to re-map a floor with zones and people removes the robot's own keep-out enforcement.

### ISS-15: Operability: the pilot fails without anyone hurt
- **Likely chain:**
  1. false stops pile up;
  2. starts cannot confirm;
  3. there is no robot technician on site;
  4. every event becomes a call to the platform team;
  5. the site team shelves the robot in month 3.
- **Missing:** false-stop targets, a feedback loop on interventions, a named on-site steward.

---

## 3. Invariant verdicts (I1–I12)

| Invariant | Verdict | One-line reason |
|---|---|---|
| I1 Safety stop and keep-outs robot-local | **Broken in effect** | Enforced locally, but against a possibly confident-wrong pose; Mapping-mode re-map turns `keepout_inside` off |
| I2 Commands authenticated, time-limited | **Broken at vendor boundary** | PC1 accepts any LAN host; handheld is top authority |
| I3 Risk-reducing on any channel | Clear | Needs integrity rules for auto-resume and relocalizing walk |
| I4 Removing/shrinking a zone guarded | Clear | Map retirement must be treated the same way |
| I5 Only signed software runs | Clear for PC2; PC1 outside | OTA over Wi-Fi possible |
| I8 Critical messages encrypted | Cannot tell | Outside localization scope |
| I11 Keys in protected storage | Cannot tell | Depends on fTPM after reflash |
| I12 R-8 never originates motion; stop on supervisor death | **Broken until V-61 closes** | Handheld bypasses R-8; PC2 crash = walk-on for unknown time |
| I6, I7, I9, I10 | Not examined | Out of scope |

---

## 4. Five largest risks (ranked)

| # | Risk | First action |
|---|---|---|
| 1 | Confident wrong position (wrong bay at start or after a stop) | Add "position confirmed by independent landmark" to start and auto-resume; write the wrong-bay rule into DD-07 now |
| 2 | Margin trusts the localizer's σ; acceptance judged by the robot's own pose | Change acceptance tests T1/T6 to independent ground truth + confident-wrong injection, **before** writing R-8 |
| 3 | Compute does not fit 4 cores at 50 °C | Replay a legged bag on the Orin NX kit with perception load before arrival |
| 4 | Motion and stopping outside R-8 with no vendor backstop (handheld, open LAN, crash walk-on, blind rear, drop-offs) | Day-0 stop tests, LAN scan, e-stop open-pins check; forward-only rules, drop-off check, stair start positions in build 1 |
| 5 | Operability: false stops, live-floor re-maps, quarantines, no technicians | Set false-stop targets, tag every intervention, re-map-by-recording mission type, site steward |
