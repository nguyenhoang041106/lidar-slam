// Draws the animation in the README with the same engine and drawing code as the page.
//
//     npm install --no-save @napi-rs/canvas
//     node tools/make_figures.mjs [simulation|recording]     (needs ffmpeg)
import { spawnSync } from 'node:child_process';
import { mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { createCanvas } from '@napi-rs/canvas';
import { Engine } from '../web/engine.js';
import { draw, fit, mapBounds, paintMap } from '../web/view.js';
import { formatDistance } from '../web/chart.js';

const ROOT = fileURLToPath(new URL('..', import.meta.url));
const WIDTH = 900, HEIGHT = 560, FPS = 12, FRAMES = 150;
const kind = process.argv[2] ?? 'simulation';
const engine = await Engine.load(readFileSync(join(ROOT, 'web/slam.wasm')));

function begin() {
  if (kind === 'recording')
    return engine.startRecording(readFileSync(join(ROOT, 'web/data/museum-walk.scans')));
  engine.startSimulation({ world: 0, seed: 1 });
  return Infinity;
}

// First run: find out how long it takes and how large the map gets, so that the
// picture can stay still.
begin();
let time = engine.advance(1, 60);
while (!engine.frame(time).finished) time = engine.advance(1e9, 1);
const length = time;
const bounds = mapBounds(engine.map());
const { uncorrected } = engine.frame(length);
for (let k = 0; k < uncorrected.length; k += 2) {
  bounds.x0 = Math.min(bounds.x0, uncorrected[k]);
  bounds.x1 = Math.max(bounds.x1, uncorrected[k]);
  bounds.y0 = Math.min(bounds.y0, uncorrected[k + 1]);
  bounds.y1 = Math.max(bounds.y1, uncorrected[k + 1]);
}
const camera = fit(bounds, WIDTH, HEIGHT - 40, 16);
camera.y -= 20 / camera.scale;

const folder = mkdtempSync(join(tmpdir(), 'frames-'));
const canvas = createCanvas(WIDTH, HEIGHT);
const context = canvas.getContext('2d');
begin();
let loopsBefore = 0;
for (let k = 0; k < FRAMES; ++k) {
  const until = Math.min(length, (length * (k + 1)) / (FRAMES - 18));
  time = engine.advance(until, 60);
  const frame = engine.frame(time);
  const map = engine.map();
  draw(context, WIDTH, HEIGHT, camera, {
    frame, map, mapCanvas: paintMap(map, createCanvas), building: null,
    newLoops: frame.loopCount - loopsBefore,
    show: { building: false, uncorrected: true, loops: true },
  });
  loopsBefore = frame.loopCount;
  const gap = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
  caption(kind === 'recording'
    ? [['#e76624', 'scan matching alone'], ['#338ced', 'SLAM'], ['#00a888', 'place recognised']]
    : [['#e76624', `wheels alone: off by ${formatDistance(gap(frame.uncorrectedPose, frame.truth))}`],
       ['#338ced', `SLAM: off by ${formatDistance(gap(frame.pose, frame.truth))}`],
       ['#00a888', 'place recognised']]);
  writeFileSync(join(folder, `${String(k).padStart(4, '0')}.png`), canvas.toBuffer('image/png'));
}

function caption(entries) {
  context.font = '17px sans-serif';
  let x = 20;
  for (const [color, text] of entries) {
    context.fillStyle = color;
    context.fillRect(x, HEIGHT - 27, 18, 4);
    context.fillStyle = '#efefef';
    context.fillText(text, x + 26, HEIGHT - 19);
    x += 290;
  }
}

const output = join(ROOT, 'docs/images', `${kind}.gif`);
const filter = '[0:v]split[a][b];[a]palettegen=max_colors=64:stats_mode=full[p];'
  + '[b][p]paletteuse=dither=none:diff_mode=rectangle';
const made = spawnSync('ffmpeg', ['-y', '-loglevel', 'error', '-framerate', String(FPS), '-i',
  join(folder, '%04d.png'), '-filter_complex', filter, output], { stdio: 'inherit' });
rmSync(folder, { recursive: true });
if (made.status !== 0) process.exit(1);
console.log(`${output}: ${Math.round(readFileSync(output).length / 1024)} KB`);
