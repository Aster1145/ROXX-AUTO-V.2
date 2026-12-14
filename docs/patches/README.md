# GCS-side patches (ROXX-GCS-V.2)

## `ROXX-GCS-V.2-preflight-home-lock.patch`

The **Preflight staged start & maze-entry gate** for `Aster1145/ROXX-GCS-V.2`
(branch `feat/preflight-home-lock`, based on `1f1f44e`), matching the relay /
mission_manager workflow in this repo (README §7a).

> The Arena sandbox credential only has write access to the session repo
> (`Aster1145/ROXX-AUTO-V.2`) — pushes to `ROXX-GCS-V.2` return 403
> ("Resource not accessible by integration"). Apply this patch from a
> machine with access, or add `ROXX-GCS-V.2` to the Arena GitHub connection
> so an agent can push the branch directly.

Validated with `npx tsc --noEmit` + `npm run build` before packaging.

Apply on a checkout of ROXX-GCS-V.2:

```bash
git clone https://github.com/Aster1145/ROXX-GCS-V.2.git
cd ROXX-GCS-V.2
git checkout -b feat/preflight-home-lock
git am < /path/to/ROXX-GCS-V.2-preflight-home-lock.patch
npm install && npm run build   # verify
git push -u origin feat/preflight-home-lock
```

Contents (three-step autonomous start, IDLE + disarmed, SIMULATION + LIVE):

- `src/components/PreflightPanel.tsx` — 1 · Lock Home Position, 2 · Entry
  Point (1.0/1.5/2.0 m selector + Set Entry Point), 3 · Start Autonomous
  Flight (enabled only after home lock + entry point + H-Flow lock);
  H-Flow status (optical-flow quality + rangefinder) throughout.
- `src/components/SlamMapCanvas.tsx` — `P_entry` entry-gate marker connected
  to `P_home` on the SLAM map.
- `src/engine/liveBridge.ts` — two-step `sendPreflightHomeLock()`
  (`entry_forward_m` optional), `sendStartMission()`; patch parsing for
  `missionState` / `homeLocked` / `homePose` / `entryWaypoint` /
  `hflowHealthy` (plus `flowQuality`/`flowVx`/`flowVy`/`statusText`).
- `src/types/gcs.ts` — `PreflightHomeLock` type.
- `src/App.tsx` — staged handlers (SIMULATION runs the flow locally; LIVE
  sends it over the bridge), preflight state from live patches, panel mount.
