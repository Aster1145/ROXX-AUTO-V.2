# GCS Compatibility Report — ROXX-GCS-V.2 @ `31d92f8` vs ROXX-AUTO-V.2

**Checked:** 2026-12-13 · GCS commit `31d92f8` ("Add 3-step preflight home
lock, P_entry card, 3D Z-axis fix, and 2ftx2ft landing pad") against the
drone/workspace wire contract (relay `_build_patch` + `validate_preflight_home_lock`
+ mission_manager FSM, all suites green: `tests/fixture.py` 5/5,
`tests/sync.mjs` 12/12, `tests/gcs_compat_test.py`).

**Verdict: PARTIAL — UI flow ✓, wire parsing broken.** The 3-step card and
the start gating are the right shape and `tsc --noEmit`/`vite build` pass,
but **every preflight telemetry field is read under the wrong key**, so in
LIVE mode the card's Home Lock / H-Flow / P_entry indicators never update
from the drone and the H-Flow gate runs on simulated values. All issues are
fixable with one small patch: **`docs/patches/ROXX-GCS-V.2-compat-fixes.patch`**
(verified: `tsc --noEmit` + `vite build` clean after applying).

## What is compatible ✅

| Area | Status |
|---|---|
| 3-step UI (Lock Home → Entry Point → Start Autonomous Flight) | ✅ correct shape, correct gating (`homeLocked && entryConfirmed && hflowHealthy`) |
| Start message `sendCommand('START_MISSION', …)` | ✅ relay `_handle_gcs_command` forwards it to `/mission/start` |
| `preflight_home_lock` frame shape (`type`, `confirm_home`, `takeoff_alt_m`, `require_hflow_lock`) | ✅ accepted by `validate_preflight_home_lock` |
| One-shot entry projection `P_entry = P_home + d·(cos yaw0, sin yaw0)` (slider/confirm path) | ✅ matches drone math |
| `applyLivePatch` merge keys (`missionState`, `homeLocked`, `homePose`, `entryWaypoint`, `hflowHealthy`) | ✅ camelCase, matches the relay — only the parser feeding them is wrong |
| `applyLivePatch` already consumes `flowQuality/flowVx/flowVy/tofRangeM` | ✅ (but nothing ever fills them — see #2) |
| FSM interplay (mission starts only with lock + entry; drone-side gate) | ✅ drone rejects `START_MISSION` otherwise |
| TypeScript / Vite build | ✅ clean |

## Incompatibilities ❌ (all fixed by the compat patch)

| # | Severity | Issue | Effect in LIVE flight |
|---|---|---|---|
| 1 | **CRITICAL** | WS parser reads **snake_case** keys (`body.mission_state`, `body.home_locked`, `body.hflow_healthy`, `body.home_pose`, `body.entry_waypoint`) but the relay patch is **camelCase** (`missionState`, `homeLocked`, `hflowHealthy`, `homePose`, `entryWaypoint`, each `{x, y, yaw}`) | Preflight state never updates from the drone: card keeps local guesses; drone's authoritative `P_entry` never displayed |
| 2 | **HIGH** | `flowQuality` / `flowVx` / `flowVy` / `tofRangeM` / `statusText` are **not parsed** on the WS path (types + merge exist) | H-Flow Q/ToF readouts show stale **simulated** values (engine fakes Q≈210–251); event log drops relay `statusText` (rejections invisible) |
| 3 | **HIGH** | `effectivePreflight` gates Start in LIVE on `simulated quality >= 100` + `hflowHealthy` (which defaults **true** and never updates — see #1) | H-Flow gate is effectively **fake** in LIVE: Start enables even with no flow lock (drone-side gate still refuses — UX + rules flow broken) |
| 4 | **MEDIUM** | Entry slider `step 0.25` → values 1.25 / 1.75 are silently **snapped** by the relay to 1.0 / 1.5; displayed gate ≠ drone gate by up to 0.25 m | Drone enters at a different distance than the operator confirmed |
| 5 | **MEDIUM** | Map-pick sets the displayed gate at the **clicked point** but sends only a clamped distance; the drone always projects along **yaw0** | Off-axis clicks show a gate up to meters away from the gate the drone actually flies through |
| 6 | **LOW** | Step 1 ("Lock Home") sends the **one-shot** frame (entry included) instead of the stage-1 home-only frame | Works on the drone (stage-2 path preserves the locked home) but breaks the requested strict 1→2→3 semantics if the operator skips/changes step 2 |

## The fix patch

`docs/patches/ROXX-GCS-V.2-compat-fixes.patch` (205 lines, 3 files,
against `31d92f8`):

```bash
cd ROXX-GCS-V.2
git checkout main && git pull
git checkout -b fix/preflight-compat
git apply /path/to/ROXX-GCS-V.2-compat-fixes.patch
npm install && npx tsc --noEmit && npm run build   # verify
git add -A && git commit -m "Compat fixes: relay patch keys, staged frames, gate projection, live H-Flow"
git push -u origin fix/preflight-compat
```

What it changes:

1. **`liveBridge.ts`** — parser reads the relay's camelCase keys (snake_case
   kept as fallback), maps `homePose/entryWaypoint.yaw → yawRad`, parses
   `flowQuality/flowVx/flowVy/tofRangeM/statusText`; `sendPreflightHomeLock`
   `entry_forward_m` becomes optional (stage 1 omits it).
2. **`App.tsx`** — Step 1 sends the stage-1 frame and clears the entry;
   map-pick snaps the distance to {1.0, 1.5, 2.0} and **projects P_entry
   along yaw0** (toast when the click was off-axis); LIVE Start gate trusts
   the drone's `hflowHealthy`; `downwardTof.valid` updates from the live ToF
   range (≥ 0.08 m).
3. **`PreflightCard.tsx`** — slider `step 0.25 → 0.5` (exactly the selector
   values the drone accepts).

## Re-verification after applying (drone-side contract)

Run in `Aster1145/ROXX-AUTO-V.2` — all must be ALL PASS:

```bash
python3 tests/fixture.py                          # 5/5 incl. staged_flow
PYTHON=/tmp/venv/bin/python node tests/sync.mjs   # 12/12 WS loopback
python3 tests/gcs_compat_test.py                  # WS handshake + frames
```

Then a LIVE smoke: connect the bridge, confirm (a) the Home Lock row flips
to `LOCKED (x0, y0, yaw0)` after Step 1 with `entryWaypoint` staying
empty/preview until Step 2; (b) the H-Flow row follows the real flow Q and
ToF (dust the sensor / block the ToF → row goes red, Start disables);
(c) a rejection (e.g. try the flow with the vehicle armed) shows as a
`statusText` event in the log.
