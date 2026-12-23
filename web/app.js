// The page: controls, numbers and the camera. The work happens in worker.js.
import { Chart, formatDistance, formatTime } from './chart.js';
import { COLORS, draw, fit, mapBounds, paintMap, toMap } from './view.js';

const $ = (id) => document.getElementById(id);

const TEXT = {
  simulation: {
    intro: 'A robot explores a building it has never seen. Its wheels slip, so it uses a laser scanner to work out where it is and to draw the map at the same time.',
    uncorrected: 'Wheels alone',
    showUncorrected: 'Show the track by the wheels alone',
    corrected: 'SLAM',
    chart: 'Distance from the true position',
    hint: 'Click on the map to send the robot there. Drag to move the view, scroll to zoom.',
  },
  recording: {
    intro: 'Four minutes of a real walk through the Deutsches Museum in Munich, recorded by a laser scanner in a backpack. Nothing here knows the true floor plan.',
    uncorrected: 'Scan matching alone',
    showUncorrected: 'Show the track without corrections',
    corrected: 'SLAM',
    chart: 'How far the corrections moved the present position',
    hint: 'Drag to move the view, scroll to zoom.',
  },
};

const state = {
  kind: 'simulation',
  seed: 1,
  running: true,
  duration: 0,
  frame: null, map: null, mapCanvas: null, building: null,
  camera: null,
  follow: true,     // keep the whole map in view
  loopsSeen: 0, newLoops: 0, newLoopsAt: 0,
  dirty: false,
};

const canvas = $('map');
const context = canvas.getContext('2d');
const chart = new Chart($('chart'));

function makeCanvas(width, height) {
  const c = document.createElement('canvas');
  c.width = width;
  c.height = height;
  return c;
}

// A page made by tools/bundle_web.py carries its files in EMBEDDED.
const embedded = globalThis.EMBEDDED;

async function bytesOf(path) {
  if (embedded) return Uint8Array.from(atob(embedded[path]), (c) => c.charCodeAt(0));
  const response = await fetch(path);
  if (!response.ok) throw new Error(`Could not load ${path}`);
  return new Uint8Array(await response.arrayBuffer());
}

function makeWorker() {
  if (!embedded) return new Worker('worker.js', { type: 'module' });
  return new Worker(URL.createObjectURL(new Blob([embedded.worker], { type: 'text/javascript' })));
}

const worker = makeWorker();
const send = (type, values = {}) => worker.postMessage({ type, ...values });

function fail(message) {
  $('message').textContent = `Something went wrong: ${message}`;
}

const receive = {
  ready: () => start(),
  started({ seconds, building }) {
    state.duration = seconds;
    state.building = building;
  },
  frame({ frame }) {
    if (frame.kind !== state.kind) return;  // left over from before a switch
    if (frame.map) {
      state.map = frame.map;
      state.mapCanvas = paintMap(frame.map, makeCanvas);
      delete frame.map;
    }
    if (frame.loopCount > state.loopsSeen) {
      state.newLoops = frame.loopCount - state.loopsSeen;
      state.newLoopsAt = performance.now();
      state.loopsSeen = frame.loopCount;
    }
    state.frame = frame;
    state.dirty = true;
    showNumbers(frame);
  },
  error: ({ message }) => fail(message),
};
worker.onmessage = ({ data }) => receive[data.type](data);
worker.onerror = (event) => fail(event.message ?? 'the engine did not start');

function start() {
  const simulation = state.kind === 'simulation';
  const text = TEXT[state.kind];
  Object.assign(state, {
    frame: null, map: null, mapCanvas: null, building: null, follow: true, camera: null,
    loopsSeen: 0, newLoops: 0, running: true,
  });
  $('fit').hidden = true;
  $('explore').hidden = true;
  $('intro').textContent = text.intro;
  $('hint').textContent = text.hint;
  $('chart-title').textContent = text.chart;
  $('show-uncorrected-label').textContent = text.showUncorrected;
  for (const kind of ['simulation', 'recording'])
    $(`tab-${kind}`).setAttribute('aria-pressed', String(kind === state.kind));
  for (const node of document.querySelectorAll('.simulation-only')) node.hidden = !simulation;
  const names = simulation
    ? [[text.uncorrected, COLORS.uncorrected], [text.corrected, COLORS.corrected]]
    : [['Correction', COLORS.corrected]];
  chart.reset(names.map(([name, color]) => ({ name, color })), text.chart);
  $('table').replaceChildren();
  $('message').textContent = 'Starting';
  showWheelError();
  showRunning();
  showLegend();
  send('speed', { value: Number($('speed').value) });
  send('start', {
    options: {
      kind: state.kind,
      world: Number($('world').value),
      seed: state.seed,
      wheelError: Number($('wheel-error').value),
      laser: $('laser').checked,
      loopClosure: $('loops').checked,
    },
  });
}

function showRunning() {
  $('run').textContent = state.running ? 'Pause' : 'Go on';
  $('run').disabled = Boolean(state.frame?.finished);
}

function showWheelError() {
  $('wheel-error-value').textContent = `${Number($('wheel-error').value)}×`;
}

function showLegend() {
  const text = TEXT[state.kind];
  const entries = [[text.corrected, COLORS.corrected]];
  if ($('show-uncorrected').checked) entries.push([text.uncorrected, COLORS.uncorrected]);
  if ($('show-loops').checked) entries.push(['Place recognised', COLORS.loop]);
  if (state.kind === 'simulation' && $('show-building').checked)
    entries.push(['Real walls', COLORS.building]);
  $('legend').replaceChildren(...entries.map(([name, color]) => {
    const span = document.createElement('span');
    span.textContent = name;
    span.style.setProperty('--key', color);
    return span;
  }));
}

function tiles(entries) {
  const root = $('tiles');
  if (root.childElementCount !== entries.length) {
    root.replaceChildren(...entries.map(() => {
      const tile = document.createElement('div');
      tile.className = 'tile';
      tile.append(document.createElement('b'), document.createElement('small'));
      return tile;
    }));
  }
  entries.forEach(([value, label, color], k) => {
    const [strong, small] = root.children[k].children;
    strong.textContent = value;
    small.replaceChildren();
    if (color) {
      const dot = document.createElement('i');
      dot.style.setProperty('--key', color);
      small.append(dot);
    }
    small.append(label);
  });
}

const gap = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);

function showNumbers(frame) {
  const simulation = frame.kind === 'simulation';
  const places = `${frame.loopCount - frame.outliers}`;
  if (simulation) {
    const wheels = gap(frame.uncorrectedPose, frame.truth), slam = gap(frame.pose, frame.truth);
    tiles([
      [formatDistance(wheels), 'error, wheels alone', COLORS.uncorrected],
      [formatDistance(slam), 'error, SLAM', COLORS.corrected],
      [`${frame.travelled.toFixed(0)} m`, `driven in ${formatTime(frame.time)}`],
      [places, 'places recognised'],
    ]);
    chart.add(frame.time, [wheels, slam]);
  } else {
    const moved = gap(frame.uncorrectedPose, frame.pose);
    tiles([
      [`${frame.travelled.toFixed(0)} m`, 'walked'],
      [`${formatTime(frame.time)} of ${formatTime(state.duration)}`, 'of the recording'],
      [places, 'places recognised'],
      [`${frame.optimizeMs.toFixed(0)} ms`, 'last correction of the whole track'],
    ]);
    chart.add(frame.time, [moved]);
  }
  chart.draw();
  if (frame.finished || $('table').childElementCount === 0) chart.fillTable($('table'));

  showRunning();

  const atEnd = !simulation && frame.time >= state.duration - 0.05;
  $('message').textContent = frame.finished
    ? (simulation ? 'Done. Nothing left to explore.' : 'Done. The walk is mapped.')
    : (atEnd ? 'Comparing the last places' : '');
}

function resize() {
  const ratio = window.devicePixelRatio || 1;
  const width = Math.round(canvas.clientWidth * ratio), height = Math.round(canvas.clientHeight * ratio);
  if (canvas.width === width && canvas.height === height) return;
  canvas.width = width;
  canvas.height = height;
  state.dirty = true;
}

function render() {
  resize();
  const fresh = performance.now() - state.newLoopsAt < 900 ? state.newLoops : 0;
  if (fresh !== state.shownFresh) state.dirty = true;
  if (state.dirty || state.moving) {
    state.dirty = false;
    state.shownFresh = fresh;
    const { width, height } = canvas;
    if (state.follow && state.map) {
      const ratio = window.devicePixelRatio || 1;
      const goal = fit(mapBounds(state.map), width, height, 36 * ratio);
      if (!state.camera) state.camera = goal;
      // Glide towards the goal rather than jump whenever the map grows.
      let left = 0;
      for (const key of ['x', 'y', 'scale']) {
        const step = goal[key] - state.camera[key];
        state.camera[key] += 0.15 * step;
        left += Math.abs(step) * (key === 'scale' ? 1 : state.camera.scale);
      }
      state.moving = left > 0.5;
    }
    draw(context, width, height, state.camera ?? { x: 0, y: 0, scale: 20 }, {
      frame: state.frame, map: state.map, mapCanvas: state.mapCanvas, building: state.building,
      newLoops: fresh,
      show: {
        building: $('show-building').checked,
        uncorrected: $('show-uncorrected').checked,
        loops: $('show-loops').checked,
      },
    });
  }
  requestAnimationFrame(render);
}

// Position of a pointer event in canvas pixels.
function pointer(event) {
  const box = canvas.getBoundingClientRect();
  return [(event.clientX - box.left) * (canvas.width / box.width),
          (event.clientY - box.top) * (canvas.height / box.height)];
}

function takeCamera() {
  state.follow = false;
  state.moving = false;
  state.dirty = true;
  $('fit').hidden = false;
}

let drag = null;
canvas.addEventListener('pointerdown', (event) => {
  if (!state.camera) return;
  canvas.setPointerCapture(event.pointerId);
  drag = { from: pointer(event), camera: { ...state.camera }, moved: false };
});
canvas.addEventListener('pointermove', (event) => {
  if (!drag) return;
  const [x, y] = pointer(event);
  const dx = x - drag.from[0], dy = y - drag.from[1];
  if (!drag.moved && Math.hypot(dx, dy) < 6) return;
  drag.moved = true;
  takeCamera();
  state.camera.x = drag.camera.x - dx / state.camera.scale;
  state.camera.y = drag.camera.y + dy / state.camera.scale;
});
canvas.addEventListener('pointerup', (event) => {
  if (drag && !drag.moved && state.kind === 'simulation' && state.frame) {
    const [x, y] = toMap(state.camera, canvas.width, canvas.height, ...pointer(event));
    send('driveTo', { x, y });
    state.running = true;
    showRunning();
    $('explore').hidden = false;
  }
  drag = null;
});
canvas.addEventListener('pointercancel', () => { drag = null; });
canvas.addEventListener('wheel', (event) => {
  if (!state.camera) return;
  event.preventDefault();
  const [px, py] = pointer(event);
  const [x, y] = toMap(state.camera, canvas.width, canvas.height, px, py);
  takeCamera();
  const scale = Math.min(400, Math.max(1, state.camera.scale * Math.exp(-0.0015 * event.deltaY)));
  // Keep the point under the pointer where it is.
  state.camera.x = x - (px - canvas.width / 2) / scale;
  state.camera.y = y + (py - canvas.height / 2) / scale;
  state.camera.scale = scale;
}, { passive: false });

$('fit').addEventListener('click', () => {
  state.follow = true;
  state.dirty = true;
  $('fit').hidden = true;
});
$('run').addEventListener('click', () => {
  state.running = !state.running;
  send('run', { value: state.running });
  showRunning();
});
$('restart').addEventListener('click', () => {
  state.seed += 1;  // new random errors, the same building
  start();
});
$('explore').addEventListener('click', () => {
  send('explore');
  state.running = true;
  showRunning();
  $('explore').hidden = true;
});
$('speed').addEventListener('change', () => send('speed', { value: Number($('speed').value) }));
$('wheel-error').addEventListener('input', () => {
  showWheelError();
  send('wheelError', { value: Number($('wheel-error').value) });
});
for (const id of ['world', 'laser', 'loops']) $(id).addEventListener('change', start);
for (const id of ['show-building', 'show-uncorrected', 'show-loops'])
  $(id).addEventListener('change', () => { state.dirty = true; showLegend(); });
for (const kind of ['simulation', 'recording'])
  $(`tab-${kind}`).addEventListener('click', () => {
    if (state.kind === kind) return;
    state.kind = kind;
    start();
  });

requestAnimationFrame(render);
Promise.all([bytesOf('slam.wasm'), bytesOf('data/museum-walk.scans')])
  .then(([wasm, walk]) => send('load', { wasm, walk }))
  .catch((error) => fail(error.message));
