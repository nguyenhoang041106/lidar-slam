// Opens the page in a real browser, lets it run to the end in both modes, and saves
// pictures. Needs Node 22 and Chrome, and no packages:
//
//     node tests/browser.test.mjs [FOLDER FOR PICTURES]
//
// CHROME sets the browser's path if it is not google-chrome.
import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { createServer } from 'node:http';
import { tmpdir } from 'node:os';
import { extname, join, normalize } from 'node:path';
import { fileURLToPath } from 'node:url';

const WEB = fileURLToPath(new URL('../web', import.meta.url));
const pictures = process.argv[2] ?? 'screenshots';
const TYPES = { '.html': 'text/html', '.js': 'text/javascript', '.css': 'text/css',
                '.wasm': 'application/wasm', '.scans': 'application/octet-stream' };
const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

const server = createServer((request, response) => {
  const path = normalize(new URL(request.url, 'http://x').pathname).replace(/\/$/, '/index.html');
  try {
    const body = readFileSync(join(WEB, path));
    response.writeHead(200, { 'content-type': TYPES[extname(path)] ?? 'text/plain' }).end(body);
  } catch {
    response.writeHead(404).end();
  }
});
await new Promise((resolve) => server.listen(0, '127.0.0.1', resolve));

const profile = mkdtempSync(join(tmpdir(), 'chrome-'));
const chrome = spawn(process.env.CHROME ?? 'google-chrome', [
  '--headless=new', '--no-sandbox', '--disable-gpu', '--no-first-run',
  '--remote-debugging-port=0', `--user-data-dir=${profile}`, '--window-size=1280,800',
  'about:blank'], { stdio: 'ignore' });

// Talks to the browser over the DevTools protocol.
async function connect() {
  let port;
  for (let k = 0; !port; ++k) {
    if (k > 150) throw new Error('the browser did not start');
    await sleep(200);
    try { port = readFileSync(join(profile, 'DevToolsActivePort'), 'utf8').split('\n')[0]; } catch { /* not yet */ }
  }
  const pages = await (await fetch(`http://127.0.0.1:${port}/json/list`)).json();
  const socket = new WebSocket(pages.find((p) => p.type === 'page').webSocketDebuggerUrl);
  await new Promise((resolve, reject) => { socket.onopen = resolve; socket.onerror = reject; });
  const waiting = new Map(), problems = [];
  let last = 0;
  socket.onmessage = ({ data }) => {
    const message = JSON.parse(data);
    if (message.id) {
      const { resolve, reject } = waiting.get(message.id);
      waiting.delete(message.id);
      if (message.error) reject(new Error(message.error.message));
      else resolve(message.result);
    } else if (message.method === 'Runtime.exceptionThrown') {
      problems.push(message.params.exceptionDetails.exception?.description
                    ?? message.params.exceptionDetails.text);
    } else if (message.method === 'Log.entryAdded' && message.params.entry.level === 'error') {
      problems.push(message.params.entry.text);
    }
  };
  const send = (method, params = {}) => new Promise((resolve, reject) => {
    waiting.set(++last, { resolve, reject });
    socket.send(JSON.stringify({ id: last, method, params }));
  });
  return { send, problems };
}

try {
  const { send, problems } = await connect();
  const evaluate = async (expression) => {
    const { result, exceptionDetails } =
        await send('Runtime.evaluate', { expression, returnByValue: true });
    if (exceptionDetails) throw new Error(exceptionDetails.exception?.description);
    return result.value;
  };
  const until = async (expression, seconds) => {
    for (let k = 0; k < seconds * 4; ++k) {
      assert.deepEqual(problems, []);
      if (await evaluate(expression)) return;
      await sleep(250);
    }
    throw new Error(`waited ${seconds} s for ${expression}, page says: ${
      await evaluate("document.getElementById('message').textContent")}`);
  };
  mkdirSync(pictures, { recursive: true });
  const picture = async (name) => {
    await sleep(1500);  // let the view settle
    const { data } = await send('Page.captureScreenshot', { format: 'png' });
    writeFileSync(join(pictures, `${name}.png`), Buffer.from(data, 'base64'));
  };
  const tiles = () => evaluate("[...document.querySelectorAll('.tile b')].map((b) => b.textContent)");
  const size = (width, height, mobile) => send('Emulation.setDeviceMetricsOverride',
                                              { width, height, deviceScaleFactor: 1, mobile });

  await send('Runtime.enable');
  await send('Log.enable');
  await send('Page.enable');
  await size(1280, 800, false);
  await send('Page.navigate', { url: `http://127.0.0.1:${server.address().port}/` });
  const done = "document.getElementById('message')?.textContent.startsWith('Done')";
  const hurry = `(() => { const s = document.getElementById('speed');
    s.value = 'Infinity'; s.dispatchEvent(new Event('change')); })()`;

  await until("document.querySelectorAll('.tile').length === 4", 30);
  await evaluate(hurry);
  await until(done, 240);
  const [wheels, slam, driven] = await tiles();
  console.log(`simulated robot: wheels ${wheels}, SLAM ${slam}, ${driven} driven`);
  assert.match(slam, /cm$|mm$/, 'the simulated robot should know its place to centimetres');
  await picture('simulation');

  await evaluate("document.getElementById('tab-recording').click()");
  await until(done, 240);
  const [walked, , places] = await tiles();
  console.log(`museum walk: ${walked} walked, ${places} places recognised`);
  assert.ok(Number(places) > 20);
  await picture('recording');
  await size(390, 844, true);
  await picture('phone');
  assert.equal(await evaluate('document.documentElement.scrollWidth <= innerWidth'), true,
               'the page should not scroll sideways on a phone');
  assert.deepEqual(problems, []);
  console.log('the page works in a real browser');
} finally {
  chrome.kill();
  server.close();
  await sleep(500);
  rmSync(profile, { recursive: true, force: true, maxRetries: 5 });
}
