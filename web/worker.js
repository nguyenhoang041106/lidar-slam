// Runs the engine away from the page, so that the page stays responsive.
import { Engine } from './engine.js';

const TICK_MS = 33;
const BUDGET_SECONDS = 0.028;
const MAP_EVERY_MS = 150;

let engine = null;
let recording = null;    // bytes of the recorded walk
let running = false;
let speed = 5;           // simulated seconds per second; Infinity is as fast as possible
let time = 0;
let target = 0;
let last = 0;
let mapSentAt = -1e9, mapVersion = '';

function sendFrame(force) {
  const frame = engine.frame(time);
  const now = performance.now();
  const version = `${frame.nodes}/${frame.optimizations}`;
  if (version !== mapVersion && (force || frame.finished || now - mapSentAt > MAP_EVERY_MS)) {
    frame.map = engine.map();
    mapSentAt = now;
    mapVersion = version;
  }
  const transfers = [frame.trajectory.buffer, frame.uncorrected.buffer, frame.loops.buffer,
                     frame.scan.buffer, frame.path.buffer];
  if (frame.map) transfers.push(frame.map.cells.buffer);
  postMessage({ type: 'frame', frame }, transfers);
  return frame.finished;
}

function tick() {
  const now = performance.now();
  if (running && engine) {
    // When the computer cannot keep up, let the clock slip rather than fall behind.
    target = speed === Infinity ? Infinity
      : Math.min(target + speed * (now - last) / 1000, time + 2 * speed * TICK_MS / 1000);
    time = engine.advance(target, BUDGET_SECONDS);
    if (target === Infinity) target = time;
    if (sendFrame(false)) running = false;
  }
  last = now;
  setTimeout(tick, Math.max(0, TICK_MS - (performance.now() - now)));
}

const handlers = {
  async load({ wasm, walk }) {
    engine = await Engine.load(wasm);
    recording = walk;
    postMessage({ type: 'ready' });
    last = performance.now();
    tick();
  },
  start({ options }) {
    let seconds = 0;
    if (options.kind === 'recording') seconds = engine.startRecording(recording, options);
    else engine.startSimulation(options);
    time = target = engine.advance(0.1, 0.5);
    mapVersion = '';
    postMessage({ type: 'started', seconds, building: engine.building() });
    sendFrame(true);
    running = true;
  },
  run({ value }) { running = value; },
  speed({ value }) { speed = value; },
  wheelError({ value }) { engine.setWheelError(value); },
  driveTo({ x, y }) { engine.driveTo(x, y); running = true; },
  explore() { engine.explore(); running = true; },
};

onmessage = async ({ data }) => {
  try {
    await handlers[data.type](data);
  } catch (error) {
    postMessage({ type: 'error', message: error.message });
  }
};
