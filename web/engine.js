// Wraps the compiled C++ engine: numbers in, plain JavaScript arrays out.

const CLOCK_SCALE = 1e6;  // milliseconds to nanoseconds

export class Engine {
  // `bytes` is the content of slam.wasm.
  static async load(bytes) {
    const engine = new Engine();
    const imports = {
      env: { emscripten_notify_memory_growth: () => {} },
      wasi_snapshot_preview1: {
        clock_time_get: (_clock, _precision, out) => {
          const time = BigInt(Math.round(performance.now() * CLOCK_SCALE));
          new DataView(engine.api.memory.buffer).setBigUint64(out, time, true);
          return 0;
        },
        proc_exit: (code) => { throw new Error(`The engine stopped with code ${code}`); },
      },
    };
    const { instance } = await WebAssembly.instantiate(bytes, imports);
    engine.api = instance.exports;
    engine.api._initialize();
    return engine;
  }

  startSimulation({ world = 0, seed = 1, wheelError = 1, loopClosure = true, laser = true }) {
    this.api.startSimulation(world, seed, wheelError, loopClosure ? 1 : 0, laser ? 1 : 0);
    this.kind = 'simulation';
  }

  // Returns the length of the recording in seconds.
  startRecording(bytes, { loopClosure = true } = {}) {
    const at = this.api.allocate(bytes.length);
    new Uint8Array(this.api.memory.buffer).set(bytes, at);
    const seconds = this.api.startRecording(at, bytes.length, loopClosure ? 1 : 0);
    this.api.release(at);
    if (seconds < 0) throw new Error('This is not a scan recording.');
    this.kind = 'recording';
    return seconds;
  }

  // Runs until `until` seconds, or for at most `budget` seconds of computing.
  advance(until, budget) { return this.api.advance(until, budget); }
  driveTo(x, y) { this.api.driveTo(x, y); }
  explore() { this.api.explore(); }
  setWheelError(factor) { this.api.setWheelError(factor); }

  // Copies `count` floats that the engine left at an address.
  floats(pointer, count) {
    return new Float32Array(this.api.memory.buffer, pointer, count).slice();
  }

  // Everything the page draws, except the map.
  frame(time) {
    const { api } = this;
    const s = this.floats(api.summary(), 16);
    const nodes = s[9], loops = s[11];
    return {
      kind: this.kind,
      time,
      finished: api.isFinished() !== 0,
      pose: s.slice(0, 3),
      truth: s.slice(3, 6),
      uncorrectedPose: s.slice(6, 9),
      nodes,
      submaps: s[10],
      loopCount: loops,
      outliers: s[12],
      optimizations: s[13],
      optimizeMs: s[14],
      travelled: s[15],
      trajectory: this.floats(api.trajectory(), 2 * nodes),
      uncorrected: this.floats(api.uncorrected(), 2 * nodes),
      loops: this.floats(api.loops(), 5 * loops),
      scan: this.floats(api.scanPoints(), 2 * api.scanSize()),
      path: this.floats(api.path(), 2 * api.pathSize()),
    };
  }

  map() {
    const { api } = this;
    const width = api.mapWidth(), height = api.mapHeight();
    return {
      width, height,
      minX: api.mapMinX(), minY: api.mapMinY(),
      resolution: api.mapResolution(),
      cells: new Uint8Array(api.memory.buffer, api.mapCells(), width * height).slice(),
    };
  }

  // The real building of a simulation, to compare the map with.
  building() {
    const { api } = this;
    return {
      boxes: this.floats(api.boxes(), 8 * api.boxCount()),
      pillars: this.floats(api.pillars(), 3 * api.pillarCount()),
    };
  }
}
