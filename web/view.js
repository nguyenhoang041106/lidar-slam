// Draws the map, the tracks and the robot on a canvas. Knows nothing of the page, so
// the same code also draws the figures in the README (tools/make_figures.mjs).

export const COLORS = {
  ground: '#12161b',
  free: [38, 49, 62],
  wall: [188, 200, 214],
  corrected: '#338ced',
  uncorrected: '#e76624',
  loop: '#00a888',
  laser: '#ffffff',
  neutral: '#9c9c9c',
  building: '#5f6b79',
};

// Colour of a map cell, from its byte: 0 unknown, 1 surely free, 255 surely a wall.
const CELL_COLORS = (() => {
  const table = new Uint8ClampedArray(4 * 256);
  for (let v = 1; v < 256; ++v) {
    const odds = Math.min(1, Math.max(0, (v - 110) / 60));
    for (let c = 0; c < 3; ++c)
      table[4 * v + c] = COLORS.free[c] + odds * (COLORS.wall[c] - COLORS.free[c]);
    table[4 * v + 3] = 255;
  }
  return table;
})();

export function paintMap(map, makeCanvas) {
  const canvas = makeCanvas(Math.max(1, map.width), Math.max(1, map.height));
  const context = canvas.getContext('2d');
  const image = context.createImageData(canvas.width, canvas.height);
  for (let y = 0; y < map.height; ++y)
    for (let x = 0; x < map.width; ++x) {
      const v = 4 * map.cells[y * map.width + x];
      const at = 4 * ((map.height - 1 - y) * map.width + x);
      for (let c = 0; c < 4; ++c) image.data[at + c] = CELL_COLORS[v + c];
    }
  context.putImageData(image, 0, 0);
  return canvas;
}

// The part of the map that has been seen, in metres.
export function mapBounds(map) {
  let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
  for (let y = 0; y < map.height; ++y)
    for (let x = 0; x < map.width; ++x)
      if (map.cells[y * map.width + x] !== 0) {
        if (x < x0) x0 = x;
        if (x > x1) x1 = x;
        if (y < y0) y0 = y;
        if (y > y1) y1 = y;
      }
  if (x0 > x1) return { x0: -5, y0: -5, x1: 5, y1: 5 };
  const r = map.resolution;
  return {
    x0: (map.minX + x0) * r, y0: (map.minY + y0) * r,
    x1: (map.minX + x1 + 1) * r, y1: (map.minY + y1 + 1) * r,
  };
}

// Centre and scale (pixels per metre) that show all of `bounds`.
export function fit(bounds, width, height, margin = 24) {
  const w = Math.max(6, bounds.x1 - bounds.x0), h = Math.max(6, bounds.y1 - bounds.y0);
  return {
    x: (bounds.x0 + bounds.x1) / 2,
    y: (bounds.y0 + bounds.y1) / 2,
    scale: Math.min((width - 2 * margin) / w, (height - 2 * margin) / h),
  };
}

export const toScreen = (camera, width, height, x, y) =>
  [width / 2 + (x - camera.x) * camera.scale, height / 2 - (y - camera.y) * camera.scale];

export const toMap = (camera, width, height, px, py) =>
  [camera.x + (px - width / 2) / camera.scale, camera.y - (py - height / 2) / camera.scale];

// `scene`: { frame, map, mapCanvas, building, show: { building, uncorrected, loops } }.
export function draw(context, width, height, camera, scene) {
  const { frame, map, mapCanvas, building, show } = scene;
  const at = (x, y) => toScreen(camera, width, height, x, y);
  context.fillStyle = COLORS.ground;
  context.fillRect(0, 0, width, height);
  if (map && mapCanvas) {
    const r = map.resolution;
    const [left, top] = at(map.minX * r, (map.minY + map.height) * r);
    context.imageSmoothingEnabled = camera.scale * r < 1.5;
    context.drawImage(mapCanvas, left, top, map.width * r * camera.scale,
                      map.height * r * camera.scale);
  }
  if (building && show.building) drawBuilding(context, at, camera.scale, building);
  if (!frame) return;

  if (show.loops) drawLoops(context, at, frame.loops, scene.newLoops ?? 0);
  if (show.uncorrected) {
    line(context, at, frame.uncorrected, COLORS.uncorrected, 2);
    robot(context, at, camera.scale, frame.uncorrectedPose, COLORS.uncorrected, false);
  }
  line(context, at, frame.trajectory, COLORS.corrected, 2);
  if (!frame.finished) {
    line(context, at, frame.path, COLORS.neutral, 1.5, [4, 5]);
    laser(context, at, camera.scale, frame);
  }
  robot(context, at, camera.scale, frame.pose, COLORS.corrected, true);
}

function line(context, at, points, color, width, dash = []) {
  if (points.length < 4) return;
  context.beginPath();
  for (let k = 0; k < points.length; k += 2) {
    const [x, y] = at(points[k], points[k + 1]);
    if (k === 0) context.moveTo(x, y);
    else context.lineTo(x, y);
  }
  context.setLineDash(dash);
  context.lineJoin = 'round';
  context.strokeStyle = color;
  context.lineWidth = width;
  context.stroke();
  context.setLineDash([]);
}

function drawBuilding(context, at, scale, building) {
  context.strokeStyle = COLORS.building;
  context.lineWidth = 1;
  context.beginPath();
  const { boxes, pillars } = building;
  for (let k = 0; k < boxes.length; k += 8) {
    for (let c = 0; c < 8; c += 2) {
      const [x, y] = at(boxes[k + c], boxes[k + c + 1]);
      if (c === 0) context.moveTo(x, y);
      else context.lineTo(x, y);
    }
    context.closePath();
  }
  for (let k = 0; k < pillars.length; k += 3) {
    const [x, y] = at(pillars[k], pillars[k + 1]);
    context.moveTo(x + pillars[k + 2] * scale, y);
    context.arc(x, y, pillars[k + 2] * scale, 0, 2 * Math.PI);
  }
  context.stroke();
}

// Every loop as a thin line; the newest ones stand out.
function drawLoops(context, at, loops, fresh) {
  const count = loops.length / 5;
  context.strokeStyle = COLORS.loop;
  for (const [from, to, alpha, width] of [[0, count - fresh, 0.25, 1],
                                          [count - fresh, count, 0.95, 2]]) {
    context.globalAlpha = alpha;
    context.lineWidth = width;
    context.beginPath();
    for (let k = Math.max(0, from); k < to; ++k) {
      if (loops[5 * k + 4]) continue;
      context.moveTo(...at(loops[5 * k], loops[5 * k + 1]));
      context.lineTo(...at(loops[5 * k + 2], loops[5 * k + 3]));
    }
    context.stroke();
  }
  context.globalAlpha = 1;
}

function laser(context, at, scale, frame) {
  const [x, y, theta] = frame.pose;
  const c = Math.cos(theta), s = Math.sin(theta);
  const size = Math.max(1.5, Math.min(3, 0.08 * scale));
  context.fillStyle = COLORS.laser;
  for (let k = 0; k < frame.scan.length; k += 2) {
    const px = frame.scan[k], py = frame.scan[k + 1];
    const [u, v] = at(x + c * px - s * py, y + s * px + c * py);
    context.fillRect(u - size / 2, v - size / 2, size, size);
  }
}

function robot(context, at, scale, [x, y, theta], color, filled) {
  const [u, v] = at(x, y);
  const r = Math.max(6, 0.3 * scale);
  context.beginPath();
  context.arc(u, v, r, 0, 2 * Math.PI);
  context.fillStyle = filled ? color : COLORS.ground;
  context.fill();
  context.strokeStyle = filled ? '#ffffff' : color;
  context.lineWidth = 2;
  context.stroke();
  context.beginPath();
  context.moveTo(u, v);
  context.lineTo(u + r * Math.cos(theta), v - r * Math.sin(theta));
  context.stroke();
}
