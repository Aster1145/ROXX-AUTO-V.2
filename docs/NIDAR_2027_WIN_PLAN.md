# NIDAR 2027 (January) — PS2 AirMouse Win Plan

> Based on **NIDAR-26-27 Rulebook Ver 2.1** (17 Aug 2026). Finals: **January 2027**
> (Design Review + Business Strategy + Pre-Flight Inspection + Final Mission, one event).
> This document maps every scoring item to our stack, and lists the gaps between
> the repo today and maximum points.

---

## 1. Where the 1000 points are

| Phase | Max | What it rewards |
|---|---|---|
| 4A Design Review Presentation | 200 | Architecture, GPS-denied nav, mapping, detection accuracy, safety |
| 4B Business Strategy Presentation | 200 | Startup pitch + cost sheet |
| 4C Pre-Flight Inspection | pass/fail | Safety & readiness — **one retry only** |
| **4D Final Mission (Flight)** | **600** | Survivor tagging, mapping accuracy, GCS, autonomous exit, speed, safety |
| **Total** | **1000** | Tie-breaks: higher mission score → lower completion time |

### Final Mission breakdown (600) — the ball game

| # | Criteria | Points | Our asset | Gap |
|---|---|---|---|---|
| 1 | Survivor detection + **correct 1 m × 1 m grid reference** on the map (max 6) | **240** (40 each) | Spatial-YOLO + SLAM-anchored pose; `gridRef` tagging in the GCS relay (done) | Verify tag accuracy in dry runs; GCS map markers |
| 2 | **2D grid mapping accuracy** — correctly mapped 1 m × 1 m cells (walls/openings/accessible directions) vs the organiser reference, 15 × 15 zone | **220** | slam_toolbox 0.05 m map + WFD full-coverage exploration + VIO/H-Flow dead-reckoning quality | Export a 15 × 15 per-cell wall/opening summary; tune coverage completeness |
| 3 | GCS displays generated 2D map + drone position + survivor tags + mission progress | 50 (yes/no) | ROXX GCS V.2: live map (`/map` UDP + WS patch), pose, statusText, mission state | GCS must render the **generated** map + live survivor markers (GCS-repo work) |
| 4 | **Autonomous exit** through the designated exit point (same as entry) | 50 (yes/no) | FSM `ASTAR_RTL` → A* home through the entry gap → LAND | Drill the entry-as-exit manoeuvre; home must be set on the pad |
| 5 | Fast completion bonus: finish within **15 min** (half of 30) | 25 (yes/no) | Tunable (v_max, inspect hold, coverage policy) | Tune mission to ≤ 15 min reliably |
| 6 | Safe completion (no crash / contact / intervention) | 15 (yes/no) | Ø132 mm ducted frame (rule: prop guards mandatory), 0.45 m inflation, conservative speeds | Keep speeds conservative in the final run |

### Penalties (capped at 150) — avoid at all costs

| Condition | Penalty | Our defence |
|---|---|---|
| Manual input / reset after start (anything except safety abort / emergency recall) | **−50 / instance** | Full autonomy; operator only presses START and (if needed) KILL |
| Crash / uncontrolled landing | −50 / crash | Ducts + slow speeds + inflation margin |
| Geofence / maze-boundary breach | −20 (+−20 repeat) | ArduPilot FENCE (max alt 2.2 m < 8 ft ceiling) + wall-aware planner |
| Landing outside the 2 ft × 2 ft zone | −10 | A* home = pad centre + LAND command |

**Note:** the operator must not use FPV goggles or any second screen — all viewing
through the ROXX GCS only. Everything (mapping, tagging, transfer) happens **during
flight**; no post-flight map fixing.

---

## 2. Why this stack wins (the thesis)

**460 of the 600 flight points (survivors 240 + mapping 220) come down to one
thing: localisation accuracy inside a 1 m grid.** A team that flies fast but
drifts loses both. Our stack is built around exactly that:

1. **LiDAR SLAM map anchor** (RPLIDAR C1 + slam_toolbox) keeps the map geometric
   correct — loop closures at junctions fix VIO drift, which is what mapping
   accuracy and grid tagging actually measure.
2. **VIO + H-Flow EKF3 failover** (Set 1 VIO → Set 2 flow+ToF in low-lux
   corridors) keeps the pose estimate alive when the camera sees nothing —
   the Drone V.6 ducted frame + belly ToF was designed for this.
3. **Full-coverage exploration** (WFD+A* on the live map) — mapping accuracy is
   scored per cell, so the planner explores every corridor and room, not
   just a survivor sweep.
4. **Conservative flight** (≤ 0.7 m/s, 0.45 m wall inflation, ducted props) —
   crash (−50) and contact (safety 15 pts) risks collapse the score faster
   than speed gains recover it. Speed is tuned last, reliability first.
5. **Everything the rules demand of the GCS already exists** in ROXX GCS V.2:
   map + position + status + telemetry + MJPEG on a fully offline Wi-Fi link.

## 3. Rule compliance checklist (hardware)

| Rule | Status |
|---|---|
| No RTF airframe (custom build required) | ✅ Drone V.6 custom CNC carbon frame |
| AUW ≤ 10 kg | ✅ ~1.05 kg |
| Prop guards fully covering prop area | ✅ Ø132 mm ducts + TPU bumpers |
| GPS/GNSS prohibited indoors | ✅ VIO + LiDAR + flow/ToF only |
| No external networks (GSM/LTE/5G/internet/cloud) | ✅ offline Archer C6 LAN |
| Tethered links prohibited | ✅ all wireless |
| Corridors ≥ 1 m, clearance 8 ft | ✅ frame envelope ≈ 0.32 m across ducts |
| 2 ft × 2 ft launch area | ✅ ducts protect ground ops |
| Failsafes: low battery, C2 loss, geofence, abort, recall | ⚠️ mostly — configure ArduPilot FENCE + verify each at pre-flight |
| Entry = exit, autonomous | ✅ by design (A* home) |

## 4. Gap list (priority order, ~5 weeks to finals)

### Mission score (4D)
1. **GCS live-map + survivor markers** (50 pts gate + presentation of 240/220):
   ROXX GCS V.2 must render the generated occupancy map (the relay already
   streams it) and drop survivor markers with `gridRef` labels on it.
2. **15 × 15 grid export** (220 pts): add a mission report that reduces the
   slam_toolbox map to per-cell wall/opening/accessible-direction symbols
   (N/E/S/W edges of every 1 m cell) — this is both the scoring artefact and
   the "usable 2D map for rescue teams" story.
3. **Grid origin alignment**: `grid_origin_x/y` relay params must be set during
   the 5-min setup so the arena spans columns A–O, rows 1–15.
4. **≤ 15 min mission tuning** (25 pts + tie-break): raise `v_max` carefully,
   shorten INSPECT hold (5 s → 3 s), skip redundant re-approaches, budget
   ≥ 2 min for exit + landing.
5. **Geofence** (−20/instance): ArduPilot FENCE cylinder + max altitude 2.2 m;
   add a fence-breach → HOLD/RTL behaviour to the mission manager.
6. **Sensor-staleness watchdog** (earlier gap): VIO/scan silence → HOLD → RTL,
   so degraded sensing never turns into a crash (−50).
7. **Exit drill**: verify home = pad, entry gap is on the map, A* home flies
   *out* before landing. Add a mission state `EXIT` for scorecard clarity.

### Pass/fail & presentation (4C / 4A / 4B)
8. **Pre-flight checklist + failsafe demo script** (4C, one retry!): prop
   guards, battery retention, arming, low-battery RTL, link-loss hold, fence,
   e-stop/kill, telemetry logging.
9. **Design Review deck (200 pts)**: architecture (this repo's README §2),
   Drone V.6 CAD + indigenisation narrative (custom CNC airframe, Trydan Tech
   Indian cells, Zerodrag FC), H-Flow EKF failover evidence, mapping/detection
   test results, failsafe matrix, test-flight videos.
10. **Business pitch (200 pts) + cost sheet**: rescue-services market story
    (the executive pitch in Drive is the seed), BOM from the Drive CAD spec,
    differentiation = crash-proof ducts + pitot cooling + indoor GPS-denied
    autonomy; go-to-market with disaster-response agencies.

## 5. Schedule to January

| Week | Focus |
|---|---|
| Dec 8–14 (now — Progress Review Round 2) | GCS map + survivor markers; grid export; demo full SITL mission in the review |
| Dec 15–21 | Flight-test: VIO+H-Flow tuning indoors; mapping accuracy vs tape reference grid; sensor watchdog + fence |
| Dec 22–28 | Timed full-mission dry runs (target ≤ 15 min); exit drills; pre-flight checklist rehearsal |
| Dec 29–Jan 4 | Design Review + Business decks finalised; cost sheet; mock jury Q&A |
| Jan (event week) | Spare day on site: arena-scale dress rehearsal with an unknown maze layout |

## 6. Score ceiling this stack can credibly target

* Flight (600): **540–590** — six tags (240) + high mapping accuracy (180–220)
  + all four yes/no items (140) if the GCS work lands, minus small deductions.
* Design Review (200): **160–180** with a strong deck — the technical story
  (GPS-denied failover architecture + custom airframe) is genuinely top-tier.
* Business (200): **150–170** with proper market work and the cost sheet.
* **Realistic total: 850–940 / 1000** — gold-silver territory. The decisive
  week of work is the GCS map rendering + grid export + timed dry runs.
