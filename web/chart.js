// A small line chart with a logarithmic scale in metres.

const SVG = 'http://www.w3.org/2000/svg';
const WIDTH = 316, HEIGHT = 168, LEFT = 38, RIGHT = 8, TOP = 8, BOTTOM = 22;
const LOW = 0.01, HIGH = 100;

export function formatDistance(metres) {
  if (metres < 0.995) return `${(100 * metres).toFixed(metres < 0.0995 ? 1 : 0)} cm`;
  return `${metres.toFixed(metres < 9.95 ? 2 : 1)} m`;
}

export function formatTime(seconds) {
  const s = Math.round(seconds);
  return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, '0')}`;
}

const yOf = (v) => {
  const share = Math.log(Math.min(HIGH, Math.max(LOW, v)) / LOW) / Math.log(HIGH / LOW);
  return HEIGHT - BOTTOM - share * (HEIGHT - TOP - BOTTOM);
};

function element(document, name, attributes, text) {
  const node = document.createElementNS(SVG, name);
  for (const [key, value] of Object.entries(attributes)) node.setAttribute(key, value);
  if (name === 'text') {
    node.setAttribute('font-size', 11);
    node.setAttribute('fill', '#9c9c9c');
    node.textContent = text;
  }
  return node;
}

export class Chart {
  constructor(root) {
    this.root = root;
    this.samples = [];  // [time, value of each series...]
    this.series = [];   // { name, color }
    const { ownerDocument: document } = root;
    this.svg = element(document, 'svg', { viewBox: `0 0 ${WIDTH} ${HEIGHT}`, role: 'img' });
    this.tip = document.createElement('div');
    this.tip.className = 'tip';
    this.tip.hidden = true;
    root.append(this.svg, this.tip);
    root.addEventListener('pointermove', (event) => {
      const box = this.svg.getBoundingClientRect();
      this.hover = ((event.clientX - box.left) / box.width) * WIDTH;
      this.draw();
    });
    root.addEventListener('pointerleave', () => { this.hover = null; this.draw(); });
  }

  reset(series, label) {
    this.series = series;
    this.samples = [];
    this.svg.setAttribute('aria-label', label);
    this.draw();
  }

  add(time, values) {
    const last = this.samples.at(-1);
    if (last && time - last[0] < 0.5) return false;
    this.samples.push([time, ...values]);
    // Keep the chart light on long runs: past 600 points, drop every other one.
    if (this.samples.length > 600) this.samples = this.samples.filter((_, k) => k % 2 === 0);
    return true;
  }

  draw() {
    const { ownerDocument: document } = this.root;
    const parts = [];
    const add = (...args) => parts.push(element(document, ...args));
    const end = Math.max(30, this.samples.at(-1)?.[0] ?? 0);
    const xOf = (t) => LEFT + (t / end) * (WIDTH - LEFT - RIGHT);

    for (const [v, text] of [[0.01, '1 cm'], [0.1, '10 cm'], [1, '1 m'], [10, '10 m'], [100, '100 m']]) {
      add('line', { x1: LEFT, x2: WIDTH - RIGHT, y1: yOf(v), y2: yOf(v), stroke: '#333333' });
      add('text', { x: LEFT - 6, y: yOf(v) + 4, 'text-anchor': 'end' }, text);
    }
    add('text', { x: LEFT, y: HEIGHT - 6 }, '0:00');
    add('text', { x: WIDTH - RIGHT, y: HEIGHT - 6, 'text-anchor': 'end' }, formatTime(end));

    this.series.forEach(({ color }, k) => {
      const points = this.samples.map((s) => `${xOf(s[0]).toFixed(1)},${yOf(s[k + 1]).toFixed(1)}`);
      add('polyline', {
        points: points.join(' '), fill: 'none', stroke: color, 'stroke-width': 2,
        'stroke-linejoin': 'round',
      });
    });

    this.tip.hidden = true;
    if (this.hover != null && this.samples.length > 0) {
      const time = ((this.hover - LEFT) / (WIDTH - LEFT - RIGHT)) * end;
      const near = this.samples.reduce((a, b) =>
        (Math.abs(b[0] - time) < Math.abs(a[0] - time) ? b : a));
      const x = xOf(near[0]);
      add('line', { x1: x, x2: x, y1: TOP, y2: HEIGHT - BOTTOM, stroke: '#666666' });
      this.series.forEach(({ color }, k) => {
        add('circle', { cx: x, cy: yOf(near[k + 1]), r: 4, fill: color, stroke: '#191919', 'stroke-width': 2 });
      });
      this.tip.hidden = false;
      this.tip.textContent = [formatTime(near[0]),
        ...this.series.map(({ name }, k) => `${name} ${formatDistance(near[k + 1])}`)].join(', ');
      this.tip.style[x > WIDTH / 2 ? 'left' : 'right'] = '0';
      this.tip.style[x > WIDTH / 2 ? 'right' : 'left'] = 'auto';
    }
    this.svg.replaceChildren(...parts);
  }

  // Fills a table with about a dozen rows of the same numbers.
  fillTable(table) {
    const { ownerDocument: document } = this.root;
    const row = (cells, tag) => {
      const tr = document.createElement('tr');
      for (const text of cells) {
        const cell = document.createElement(tag);
        cell.textContent = text;
        tr.append(cell);
      }
      return tr;
    };
    const step = Math.max(1, Math.ceil(this.samples.length / 12));
    const kept = this.samples.filter((_, k) => k % step === 0 || k === this.samples.length - 1);
    table.replaceChildren(row(['Time', ...this.series.map((s) => s.name)], 'th'),
      ...kept.map(([time, ...values]) => row([formatTime(time), ...values.map(formatDistance)], 'td')));
  }
}
