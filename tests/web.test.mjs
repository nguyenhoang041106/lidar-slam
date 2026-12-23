// Runs the compiled engine the way the web page does. Start with: node --test tests/web.test.mjs
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';

import { Engine } from '../web/engine.js';

const read = (path) => readFileSync(new URL(`../web/${path}`, import.meta.url));
const BUDGET = 0.03;  // seconds of computing per call, as in the page's worker

const distance = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);

function runToEnd(engine) {
  let frame, longest = 0;
  do {
    const start = performance.now();
    frame = engine.frame(engine.advance(1e9, BUDGET));
    longest = Math.max(longest, performance.now() - start);
  } while (!frame.finished);
  return { frame, longest };
}

test('the simulated robot maps the corridors', async () => {
  const engine = await Engine.load(read('slam.wasm'));
  engine.startSimulation({ world: 2 });
  const { frame, longest } = runToEnd(engine);
  assert.ok(frame.loopCount > 0, `${frame.loopCount} loops`);
  assert.ok(distance(frame.pose, frame.truth) < 0.3);
  assert.ok(distance(frame.uncorrectedPose, frame.truth) > 1);
  assert.ok(longest < 2000, `one call took ${longest.toFixed(0)} ms`);
  const map = engine.map();
  assert.equal(map.cells.length, map.width * map.height);
  assert.ok(engine.building().boxes.length > 0);
});

test('the robot drives to a chosen point', async () => {
  const engine = await Engine.load(read('slam.wasm'));
  engine.startSimulation({ world: 1 });
  engine.advance(60, 60);
  assert.ok(distance(engine.frame(60).pose, [0, 0]) > 5);
  engine.driveTo(0, 0);  // back to where it began, which it has seen
  engine.advance(70, 60);
  assert.ok(engine.frame(70).path.length > 0);
  engine.advance(120, 60);
  assert.ok(distance(engine.frame(120).pose, [0, 0]) < 0.6);
});

test('the museum recording closes its loops', async () => {
  const engine = await Engine.load(read('slam.wasm'));
  const seconds = engine.startRecording(new Uint8Array(read('data/museum-walk.scans')));
  assert.ok(seconds > 200);
  const { frame } = runToEnd(engine);
  assert.ok(frame.loopCount > 100, `${frame.loopCount} loops`);
});

test('a file that is not a recording is refused', async () => {
  const engine = await Engine.load(read('slam.wasm'));
  assert.throws(() => engine.startRecording(new Uint8Array(100)), /not a scan recording/);
});
