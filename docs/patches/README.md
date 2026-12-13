# GCS-side patches (ROXX-GCS-V.2)

## `ROXX-GCS-V.2-preflight-home-lock.patch`

The **Preflight Home Lock & maze-entry gate** UI for `Aster1145/ROXX-GCS-V.2`
(`feat/preflight-home-lock`, based on `1f1f44e`), matching the relay /
mission_manager workflow in this repo (README §7a, commit `f6ed1c3`).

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

Contents:

- `src/components/PreflightPanel.tsx` — preflight panel (IDLE + disarmed):
  Confirm Home Position, entry distance selector (1.0/1.5/2.0 m), home-lock
  and H-Flow-lock status readouts, gated Start Mission button.
- `src/components/SlamMapCanvas.tsx` — `P_entry` entry-gate marker connected
  to `P_home` on the SLAM map.
- `src/engine/liveBridge.ts` — `sendPreflightHomeLock()` / `sendStartMission()`;
  patch parsing for `missionState` / `homeLocked` / `homePose` / `entryWaypoint`
  / `hflowHealthy` (plus `flowQuality`/`flowVx`/`flowVy`/`statusText` on the
  WS path).
- `src/types/gcs.ts` — `PreflightHomeLock` type.
- `src/App.tsx` — preflight state from live patches, handlers, panel mount.
