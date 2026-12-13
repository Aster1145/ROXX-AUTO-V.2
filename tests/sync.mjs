#!/usr/bin/env node
/**
 * Loopback test for the Preflight Home Lock & ENTER_MAZE workflow.
 *
 * Spawns tests/fixture.py --server (the repo's real WebSocket bridge +
 * validate_preflight_home_lock), then drives it exactly like the ROXX GCS:
 *
 *   - sends {"type": "preflight_home_lock", "confirm_home": true,
 *            "entry_forward_m": 1.5, "takeoff_alt_m": 1.2,
 *            "require_hflow_lock": true} over WebSocket
 *   - asserts rejection when armed / mission state != IDLE / H-Flow unhealthy
 *   - asserts the ENTER_MAZE -> EXPLORE and ASTAR_RTL P_entry -> P_home
 *     scenario results computed in-process by the fixture
 *
 * Run: node tests/sync.mjs        (Node >= 21 for global WebSocket;
 *                                  PYTHON=/tmp/venv/bin/python to pick the
 *                                  interpreter with numpy available)
 */
import { spawn } from 'node:child_process';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';

const PORT = Number(process.env.SYNC_PORT || 18989);
const PY = process.env.PYTHON || 'python3';
const here = dirname(fileURLToPath(import.meta.url));

let failures = 0;
function check(name, cond, detail = '') {
  console.log(`${cond ? 'PASS' : 'FAIL'} ${name}${cond ? '' : ' — ' + detail}`);
  if (!cond) failures += 1;
}

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

function connect(url, tries = 40) {
  return new Promise((resolve, reject) => {
    const attempt = (left) => {
      let failed = false;
      const ws = new WebSocket(url);
      ws.onopen = () => resolve(ws);
      ws.onerror = () => {
        if (failed) return;
        failed = true;
        try {
          ws.close();
        } catch {
          /* ignore */
        }
        if (left <= 1) reject(new Error(`cannot reach ${url}`));
        else setTimeout(() => attempt(left - 1), 250);
      };
    };
    attempt(tries);
  });
}

function request(ws, frame, expectType, timeoutMs = 3000) {
  return new Promise((resolve, reject) => {
    const timer = setTimeout(
      () => reject(new Error(`timeout waiting for ${expectType}`)), timeoutMs);
    const handler = (evt) => {
      let msg;
      try {
        msg = JSON.parse(String(evt.data));
      } catch {
        return;
      }
      if (msg.type === expectType) {
        clearTimeout(timer);
        ws.removeEventListener('message', handler);
        resolve(msg);
      }
    };
    ws.addEventListener('message', handler);
    ws.send(JSON.stringify(frame));
  });
}

const server = spawn(PY, [join(here, 'fixture.py'), '--server', '--port', String(PORT)], {
  stdio: ['ignore', 'pipe', 'inherit'],
});
server.stdout.on('data', () => {}); // keep pipe flowing
process.on('exit', () => {
  try {
    server.kill('SIGTERM');
  } catch {
    /* ignore */
  }
});

try {
  const ws = await connect(`ws://127.0.0.1:${PORT}`);
  console.log(`-- loopback connected on ws://127.0.0.1:${PORT}`);

  // 1. staged flow: stage 1 locks the home only (no entry_forward_m)
  const homeLockFrame = {
    type: 'preflight_home_lock',
    confirm_home: true,
    takeoff_alt_m: 1.2,
    require_hflow_lock: true,
  };
  let ack = await request(ws, homeLockFrame, 'preflight_ack');
  check('stage 1: home lock accepted', ack.accepted === true, ack.reason);
  check(
    'stage 1: home locked, entry pending',
    ack.home_pose && ack.entry_waypoint === null,
    JSON.stringify({ home: ack.home_pose, entry: ack.entry_waypoint }),
  );

  // 2. stage 2: the entry point given as its own step -> P_entry = P_home + 1.5 m along yaw 0
  const specFrame = {
    type: 'preflight_home_lock',
    confirm_home: true,
    entry_forward_m: 1.5,
    takeoff_alt_m: 1.2,
    require_hflow_lock: true,
  };
  ack = await request(ws, specFrame, 'preflight_ack');
  check('preflight_home_lock accepted', ack.accepted === true, ack.reason);
  check(
    'entry waypoint projected (P_home + 1.5 m)',
    ack.entry_waypoint &&
      Math.abs(ack.entry_waypoint.x - 2.5) < 1e-6 &&
      Math.abs(ack.entry_waypoint.y - 2.0) < 1e-6,
    JSON.stringify(ack.entry_waypoint),
  );

  // 2. armed -> rejected
  await request(ws, { type: 'set_sim_flags', armed: true }, 'sim_flags');
  ack = await request(ws, specFrame, 'preflight_ack');
  check('rejected when armed', ack.accepted === false && /armed/i.test(ack.reason), ack.reason);

  // 3. mission state != IDLE -> rejected
  await request(ws, { type: 'set_sim_flags', armed: false, mission_state: 'EXPLORE' }, 'sim_flags');
  ack = await request(ws, specFrame, 'preflight_ack');
  check('rejected when mission state != IDLE', ack.accepted === false && /IDLE/.test(ack.reason), ack.reason);

  // 4. H-Flow unhealthy -> rejected when required
  await request(ws, { type: 'set_sim_flags', mission_state: 'IDLE', hflow_healthy: false }, 'sim_flags');
  ack = await request(ws, specFrame, 'preflight_ack');
  check('rejected when H-Flow lock unhealthy', ack.accepted === false && /H-Flow/i.test(ack.reason), ack.reason);
  ack = await request(ws, { ...specFrame, require_hflow_lock: false }, 'preflight_ack');
  check('accepted without H-Flow when not required', ack.accepted === true, ack.reason);

  // 5. in-process FSM scenario results
  const res = (await request(ws, { type: 'get_scenario_results' }, 'scenario_results')).results || {};
  check('scenario: ENTER_MAZE -> EXPLORE', res.enter_maze_to_explore === true, JSON.stringify(res));
  check('scenario: ASTAR_RTL routes P_entry -> P_home', res.astar_rtl_via_entry === true, JSON.stringify(res));
  check('scenario: preflight lock math + rejections', res.preflight_lock_math === true && res.validate_rejects === true, JSON.stringify(res));
  check('scenario: staged flow (lock -> entry -> start)', res.staged_flow === true, JSON.stringify(res));

  ws.close();
} catch (err) {
  check(`loopback run (${err.message})`, false);
} finally {
  server.kill('SIGTERM');
}

console.log(failures === 0 ? 'ALL PASS' : `FAILED: ${failures} check(s)`);
process.exit(failures === 0 ? 0 : 1);
