# GCS Change Handoff — Preflight Staged Start & Maze Entry (for ROXX-GCS-V.2)

> **For the implementing agent:** this is a complete, self-contained change
> spec for `https://github.com/Aster1145/ROXX-GCS-V.2` (base commit `1f1f44e`).
> The drone/workspace side (`Aster1145/ROXX-AUTO-V.2`) is **already implemented
> and tested** — the GCS must match the wire contract in §3 exactly.
>
> **Shortcut:** a complete reference patch lives at
> `docs/patches/ROXX-GCS-V.2-preflight-home-lock.patch` in ROXX-AUTO-V.2
> (apply with `git am`, verified with `tsc --noEmit` + `vite build`). The
> sections below describe the same change as a written spec so it can be
> re-implemented / reviewed independently.

---

## 1. What this is (operator flow)

NIDAR missions launch on a 2 ft pad **outside** the maze entrance; the drone
must enter, explore, and **exit through the same opening**. The GCS gains a
**three-step autonomous start** panel (visible only when the vehicle is
IDLE + disarmed, in both SIMULATION and LIVE data sources):

1. **Lock Home Position** → locks `P_home = (x0, y0, yaw0)`
2. **Entry Point** → operator picks 1.0 / 1.5 / 2.0 m forward along yaw0
   (default 1.5, takeoff 1.2 m AGL); projects `P_entry`
3. **Start Autonomous Flight** → enabled **only** after home lock + entry
   point + H-Flow lock are all green

On the drone this triggers `ARM_TAKEOFF → ENTER_MAZE → EXPLORE`; RTL exits
via `P_entry → P_home`.

---

## 2. Files to change (5)

| File | Change |
|---|---|
| `src/types/gcs.ts` | add `PreflightHomeLock` interface |
| `src/engine/liveBridge.ts` | extend `IncomingTelemetryPatch`, parse new patch fields, add `sendPreflightHomeLock()` / `sendStartMission()` |
| `src/components/PreflightPanel.tsx` | **new** — the 3-step panel |
| `src/components/SlamMapCanvas.tsx` | draw `P_entry` entry-gate marker connected to `P_home` |
| `src/App.tsx` | preflight state, 3 handlers (SIM + LIVE), panel mount, map props |

---

## 3. Wire contract (MUST match exactly)

Transport: WebSocket to the companion bridge `gcs_telemetry_relay.py`
(default `ws://<companion-ip>:8765`, raw JSON frames on the
`mavlink_ws_json` protocol path — same `sendRaw()` channel the GCS already
uses for `{"type": "MAV_CMD", ...}`).

### 3.1 GCS → drone

**Stage 1 — lock home only** (note: **no** `entry_forward_m` key):

```json
{"type": "preflight_home_lock", "confirm_home": true,
 "takeoff_alt_m": 1.2, "require_hflow_lock": true}
```

**Stage 2 — set the entry point** (same frame + `entry_forward_m`, one of
`1.0 | 1.5 | 2.0`):

```json
{"type": "preflight_home_lock", "confirm_home": true,
 "entry_forward_m": 1.5, "takeoff_alt_m": 1.2, "require_hflow_lock": true}
```

(A one-shot frame with `entry_forward_m` is also accepted — it locks home
and sets the entry in one step. `entry_forward_m: null` behaves like stage 1.)

**Stage 3 — start the mission:**

```json
{"type": "MAV_CMD", "command": "START_MISSION", "params": {}, "ts": <epoch-ms>}
```

(or via the rosbridge path: `publishCommand("START_MISSION", {})` → the
relay's `/airmouse/gcs_command` handler forwards it as `Bool` on
`/mission/start`).

**Rejections** (relay answers with a `statusText` broadcast like
`"PREFLIGHT HOME LOCK REJECTED: ..."` — surface it in the event log):
armed / in flight (mission state ≠ `IDLE`) / `confirm_home` missing /
`entry_forward_m` outside {1.0, 1.5, 2.0} / `takeoff_alt_m` outside
[0.5, 2.2] / H-Flow lock unhealthy when `require_hflow_lock: true`.

### 3.2 Drone → GCS (telemetry patch fields)

The relay's patch frame (same JSON object the GCS already merges for
`pose`, `mode`, `armed`, ...) **adds**:

| Field | Type | Meaning |
|---|---|---|
| `missionState` | string | FSM state: `IDLE`, `ARM_TAKEOFF`, `ENTER_MAZE`, `EXPLORE`, `INSPECT`, `ASTAR_RTL`, `LAND`, `DONE` |
| `homeLocked` | bool | stage 1 done |
| `homePose` | `{x, y, yaw}` or `null` | `P_home` in map frame |
| `entryWaypoint` | `{x, y, yaw}` or `null` | `P_entry` — **null until stage 2** |
| `hflowHealthy` | bool | optical-flow quality + rangefinder fresh |
| `flowQuality` | number | H-Flow optical-flow quality (0-255) |
| `flowVx`, `flowVy` | number | flow velocity (m/s) |
| `tofRangeM` | number | downward ToF range (m) |
| `statusText` | string | one-shot status/event line |

**Compatibility note:** the current `liveBridge.ts` WS `onmessage` already
*types* `flowQuality/flowVx/flowVy/tofRangeM` but does **not** parse them
on the WS path, and drops `statusText` there too — all of the above must be
copied from the parsed body into the patch (see §4.2).

---

## 4. Implementation detail

### 4.1 `src/types/gcs.ts`

```ts
export interface PreflightHomeLock {
  missionState: string;
  homeLocked: boolean;
  homePose: { x: number; y: number; yaw: number } | null;
  entryWaypoint: { x: number; y: number; yaw: number } | null;
  hflowHealthy: boolean;
  flowQuality: number;
  tofRangeM: number | null;
}
```

### 4.2 `src/engine/liveBridge.ts`

1. `IncomingTelemetryPatch` += `missionState?: string; homeLocked?: boolean;
   hflowHealthy?: boolean; homePose?: {x,y,yaw}; entryWaypoint?: {x,y,yaw};`
2. In the WS `onmessage` body→patch copy block, parse (currently missing):
   `flowQuality`, `flowVx`, `flowVy`, `statusText`, `missionState`,
   `homeLocked`, `hflowHealthy`, `homePose`, `entryWaypoint`
   (objects: only accept when `typeof body.homePose.x === 'number'`, then
   coerce with `Number(...)`).
3. New methods:

```ts
sendPreflightHomeLock(entryForwardM?: number, takeoffAltM = 1.2,
                      requireHflowLock = true): boolean {
  const frame: Record<string, unknown> = {
    type: 'preflight_home_lock', confirm_home: true,
    takeoff_alt_m: takeoffAltM, require_hflow_lock: requireHflowLock,
  };
  if (typeof entryForwardM === 'number') frame.entry_forward_m = entryForwardM;
  return this.sendRaw(frame);
}
sendStartMission(): boolean { return this.sendCommand('START_MISSION'); }
```

### 4.3 `src/components/PreflightPanel.tsx` (new)

Props: `{ preflight: PreflightHomeLock; onConfirmHome: () => void;
onSetEntry: (entryForwardM: number) => void; onStartMission: () => void; }`.

Layout (dark GCS styling, lucide icons):

- Header `PREFLIGHT — AUTONOMOUS START`
- **H-Flow Lock** row — `LOCKED/WAITING · Q<flowQuality> · <tofRangeM> m`
  (`Radio` icon; green when `hflowHealthy`)
- **1 · Home Lock** row — `UNLOCKED` / `LOCKED (x0, y0, yaw0)`; button
  **Lock Home Position** → `onConfirmHome()`
- **2 · Entry Point** row — selector buttons `1.0 m / 1.5 m / 2.0 m`
  (default **1.5**; disabled until home locked), button
  **Set Entry Point (forward, yaw₀)** → `onSetEntry(entryForwardM)`;
  shows `P_entry (x, y)` once set; row dims until home locked
- **3 · Autonomous Flight** row — sub-label `ARM_TAKEOFF → ENTER_MAZE →
  EXPLORE`; button **Start Autonomous Flight** → `onStartMission()`,
  **disabled unless `homeLocked && entryWaypoint !== null && hflowHealthy`**

### 4.4 `src/components/SlamMapCanvas.tsx`

- Props += `homePose?: {x,y,yaw} | null; entryWaypoint?: {x,y,yaw} | null;`
  (destructure with defaults `= null`).
- **Both** the `latestRef` initial value (`useRef({...})` — type the new
  fields as `null as {x,y,yaw} | null`) **and** the `latestRef.current = {...}`
  render assignment must include them (TS infers the ref type from the
  initial object).
- In the 2D draw, after the Launch pad block, draw when both are set:
  dashed line `P_home → P_entry` (sky blue), a **gate bar perpendicular** to
  the entry heading (half-length `max(9 px, 0.45*scale)`; heading angle is
  `-entryWaypoint.yaw` because canvas y is flipped), filled dot at `P_entry`,
  label `P_ENTRY (GATE)`. Use the existing `toSx/toSy` transforms.

### 4.5 `src/App.tsx`

- State: `const [preflight, setPreflight] = useState<PreflightHomeLock>({missionState:'IDLE', homeLocked:false, homePose:null, entryWaypoint:null, hflowHealthy:false, flowQuality:0, tofRangeM:null});`
- In `applyLivePatch`: when any of the §3.2 fields is `!== undefined`, merge
  into `preflight` with `?? prev` fallbacks (patch is partial).
- Handlers (branch on `dataSource === 'SIMULATION'`):
  - `handleConfirmHome()` — SIM: `homeLocked:true`, `homePose` from
    `worldRef.current.telemetry.pose` (`{x: t.pose.x, y: t.pose.y,
    yaw: t.pose.yawRad}`), `entryWaypoint:null`; LIVE:
    `bridgeClientRef.current?.sendPreflightHomeLock(undefined, 1.2, true)`.
  - `handleSetEntry(d)` — SIM: `entryWaypoint = homePose + d*(cos yaw,
    sin yaw)` (keep locked home!); LIVE: `sendPreflightHomeLock(d, 1.2, true)`.
  - `handleStartMission()` — SIM: set `missionState:'ARM_TAKEOFF'`
    (panel hides) + toast; LIVE: `sendStartMission()`.
  - Use a `worldRef` (`useRef<SimWorldState | null>` populated by an
    effect after `activeWorld` is computed) to avoid stale closures.
  - Toasts via the existing `showToast(text, 'ok' | 'warn')`.
- Mount (inside the SLAM map overlay, `pointer-events-none` wrapper +
  `pointer-events-auto` panel, top-right):

```tsx
{dataSource !== 'REPLAY' &&
  preflight.missionState === 'IDLE' &&
  activeWorld.telemetry.armState !== 'ARMED' && (
    <div className="pointer-events-none absolute top-3 right-3 z-20">
      <PreflightPanel preflight={preflight} onConfirmHome={handleConfirmHome}
        onSetEntry={handleSetEntry} onStartMission={handleStartMission} />
    </div>
)}
```

- Pass `homePose={preflight.homePose}` / `entryWaypoint={preflight.entryWaypoint}`
  to `<SlamMapCanvas ... />`.

---

## 5. Acceptance / compatibility checklist

**Build**

- [ ] `npm install && npx tsc --noEmit` — zero errors
- [ ] `npm run build` — succeeds

**Wire (drone side is the source of truth — verify against it)**

- [ ] Stage-1 frame (no `entry_forward_m`) accepted when IDLE + disarmed +
      H-Flow healthy → telemetry shows `homeLocked:true`, `entryWaypoint:null`
- [ ] Stage-2 frame accepted → `entryWaypoint` = `homePose + d·(cos yaw, sin yaw)`
      and stays keyed to the **locked** home even if the drone moved between steps
- [ ] Frames rejected when armed, when `missionState !== "IDLE"`, when
      `require_hflow_lock:true` and `hflowHealthy:false`; rejection surfaces
      in the event log (`statusText`)
- [ ] `START_MISSION` **does not start** the mission before both lock and
      entry exist (drone-side gate); the button is disabled in the UI too
- [ ] `missionState` drives panel visibility (panel disappears at
      `ARM_TAKEOFF` and beyond)

**UI**

- [ ] Panel only in IDLE + disarmed, hidden in REPLAY mode
- [ ] Selector defaults to 1.5 m; values 1.0/1.5/2.0 only
- [ ] Entry-gate marker + dashed `P_home → P_entry` leg render on the SLAM map
- [ ] All three step rows show status (UNLOCKED/LOCKED, not set/P_entry, gated Start)

**Drone-side regression (run in ROXX-AUTO-V.2 — must be ALL PASS)**

```bash
python3 tests/fixture.py            # 5/5 incl. staged_flow
PYTHON=/tmp/venv/bin/python node tests/sync.mjs   # 12/12 loopback
python3 tests/gcs_compat_test.py    # WS handshake + frame compat
```

`tests/sync.mjs` sends the exact §3.1 frames over a real WebSocket and
asserts the accept/reject + projection behaviour — treat it as the
executable wire contract.

---

## 6. Pitfalls (from the reference implementation)

- `SlamMapCanvas` — forgetting one of the two `latestRef` writes breaks TS
  or silently drops the marker; the canvas y-axis flips the yaw sign.
- The WS parser silently drops fields it doesn't copy — the patch fields in
  §3.2 are easy to miss (`flowQuality` etc. were typed but never parsed).
- `sendRaw` vs `publishCommand`: raw frames (`preflight_home_lock`) work on
  both bridge protocols; `START_MISSION` goes through `sendCommand` (it
  already routes `MAV_CMD`/rosbridge correctly).
- Keep `takeoff_alt_m` at **1.2** and `require_hflow_lock` at **true** for
  the competition flow (rulebook Z ∈ [0.5, 2.2], ToF needs ≥ 8 cm).
- Do not gate the panel on `hflowHealthy` — it must be visible with a
  WAITING state so the operator can see why Start stays disabled.
