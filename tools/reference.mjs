// Run from the repository root with Node 22+ and trusted PolyTrack 0.6.3 files:
// node tools/reference.mjs /path/to/0.6.3 [output-directory] [--stress] [--validation]
// The files stay local. No server, browser, or npm packages are needed.
import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import vm from 'node:vm';

const [directory, output = 'target/reference'] = process.argv.slice(2).filter(arg => arg !== '--stress' && arg !== '--validation');
assert(directory, 'Supply the path to the 0.6.3 game files');
const sha256 = data => createHash('sha256').update(data).digest('hex');

// These module IDs and message types are specific to this version.
function gameFile(name, hash) {
    const bytes = readFileSync(join(directory, name));
    assert.equal(sha256(bytes), hash, `Unexpected 0.6.3 file: ${name}`);
    return bytes;
}

const main = gameFile('main.bundle.js', '636529e938040fa39d7f71edc8693d27276886dbfb42204bb7b7c03256e15cef').toString();
const worker = gameFile('simulation_worker.bundle.js', 'f9b0d88dd006e75d3dce7306487ed1db7f21ac252263d77fed50b10cbf5a90f2').toString();
const glue = gameFile('lib/polytrack_physics.js', '42815d83ab6929d7eafd7e98835905f40e147e031fc5f87dfb90c35f002df54a').toString();
const wasm = gameFile('polytrack_physics.wasm', 'd4ef02676973d41afc34b23b5248f6950b35dc4cc7e3047e3a9c6bd88e4c180e');
const summer = readFileSync('examples/summer1.txt', 'utf8').trim();
const sprint = readFileSync('examples/winter-sprint.txt', 'utf8').trim();
const desert = readFileSync('examples/desert-ridge.txt', 'utf8').trim();

// Supply the collision catalogue shipped with PolySim, in its original order.
function loadAssets() {
    const bytes = readFileSync(new URL('../runtime/simulation_assets.bin', import.meta.url));
    let p = 0;
    const u32 = () => { const n = bytes.readUInt32LE(p); p += 4; return n; };
    const f32 = () => { const n = bytes.readFloatLE(p); p += 4; return n; };
    const vec = () => [f32(), f32(), f32()];
    const vertices = () => Float32Array.from({ length: u32() }, f32);
    const carCollisionShapeVertices = vertices();
    const carMassOffset = f32();
    const trackParts = Array.from({ length: u32() }, () => ({
        id: u32(),
        vertices: vertices(),
        detector: bytes[p++] ? { type: u32() | 0, center: vec(), size: vec() } : null,
        startOffset: bytes[p++] ? vec() : null,
    }));
    assert.equal(p, bytes.length);
    return { carCollisionShapeVertices, carMassOffset, trackParts };
}

const assets = loadAssets();
const env = { console, atob, btoa, URL, TextDecoder, TextEncoder };

// Stop the main bundle after its module loader, before it starts the GUI.
// The main bundle and the worker use the same deterministic Math routines.
function createCar(math, code) {
    const context = vm.createContext({ ...env, Math: math });
    context.self = context;
    const stop = main.lastIndexOf(',(()=>{', main.indexOf('i.g.importScripts'));
    assert(stop > 0);
    const load = vm.runInContext(main.slice(0, stop) + ';return i})()', context);
    const track = load(9117).A.fromExportString(code).trackData;
    const terrain = load(6421).A.createMountainVertices(track.getBounds());
    return {
        trackData: track.toSaveString(),
        mountainVertices: terrain.vertices,
        mountainOffset: terrain.offset,
        carRecording: null,
    };
}

function save(name, data) {
    writeFileSync(join(output, name + '.bin'), data);
    console.log(sha256(data), name, data.length, 'bytes');
}

// Reproducible 125 ms input holds, with a single-tick reset pulse.
// Mirror the unsigned 32-bit arithmetic in tests/support/traces.rs.
function seededControls(bits = 0x05ee_da11) {
    return i => {
        if (i % 125 === 0) bits = (Math.imul(bits, 1_664_525) + 1_013_904_223) >>> 0;
        const pedal = bits >>> 29;
        const steering = (bits >>> 26) & 7;
        return {
            up: pedal >= 2,
            down: pedal === 1,
            right: steering === 0,
            left: steering === 1,
            reset: i % 125 === 0 && ((bits >>> 20) & 63) === 0,
        };
    };
}

// Held-out controls exercise fast steering reversals, handoffs between
// braking and throttle, simultaneous inputs, and short reset pulses.
function validationControls(run) {
    let bits = Math.imul(0x7f4a7c15, run + 1) >>> 0;
    let next = 0;
    return tick => {
        const change = tick === next;
        if (change) {
            bits = (Math.imul(bits, 22695477) + 1) >>> 0;
            next += 1 + ((bits >>> 12) & 511);
        }
        return {
            up: (bits >>> 29) >= 2,
            down: ((bits >>> 26) & 7) === 0,
            right: ((bits >>> 24) & 3) === 1,
            left: ((bits >>> 22) & 3) === 1,
            reset: change && ((bits >>> 6) & 63) === 0,
        };
    };
}

function benchmarkMixed(tick) {
    const t = tick % 6500;
    const mirror = tick % 13000 >= 6500;
    const right = t >= 1200 && t < 1600;
    const left = t >= 2500 && t < 3300;
    const down = t >= 3900 && t < 4500;
    return { up: !down, down, right: mirror ? left : right, left: mirror ? right : left, reset: t === 5100 };
}

async function simulate(name, frames, code = summer, seed = undefined, controls = null) {
    let now = 0;
    let tick;
    const states = [];
    const context = vm.createContext({
        ...env, location: new URL('file:///simulation_worker.bundle.js'),
        addEventListener() {}, onmessage: null,
        performance: { now: () => now },
        setInterval(fn) { tick = fn; },
        postMessage(msg) { states.push(...msg.carStateBuffers); },
        importScripts(path) {
            assert.equal(path, 'lib/polytrack_physics.js');
            const factory = vm.runInContext(glue + ';PolyTrackPhysics', context);
            context.PolyTrackPhysics = () => factory({ wasmBinary: wasm });
        },
    });
    context.self = context;
    vm.runInContext(worker, context);
    const startup = context.onmessage;
    for (let i = 0; i < 5000 && context.onmessage === startup; i++) {
        await new Promise(resolve => setTimeout(resolve, 1));
    }
    assert.notEqual(context.onmessage, startup, 'Worker startup timed out');

    const send = (messageType, fields) => context.onmessage({ data: { messageType, carId: 0, ...fields } });
    send(0, { version: '0.6.3', isRealtime: true, ...assets });
    const car = createCar(context.Math, code);
    if (name === 'forward') save('mountain', Buffer.from(Float32Array.from(car.mountainVertices).buffer));
    const spawn = (carId = 0) => {
        send(3, { ...car, carId });
        send(5, { carId, targetSimulationTimeFrames: null });
    };
    spawn();
    const seeded = controls || (name === 'seeded' || seed !== undefined ? seededControls(seed) : null);
    const mixed = name === 'mixed';
    const multi = name === 'multi';
    if (multi) {
        spawn(7);
        send(6, { carId: 7, up: true, right: true, down: false, left: false, reset: false });
    }
    for (let i = 0; i < frames; i++) {
        if (mixed && i === 6500) {
            send(4);
            spawn();
        }
        send(6, seeded ? seeded(i) : {
            up: !mixed || i < 3900 || i >= 4500,
            right: mixed && i >= 1200 && i < 1600,
            down: mixed && i >= 3900 && i < 4500,
            left: mixed && i >= 2500 && i < 3300,
            reset: (mixed && i === 5100) || (name === 'sprint' && i === 2300),
        });
        // The worker steps while elapsed time is strictly greater than 1 ms.
        now = i + 1.5;
        tick();
        assert.equal(states.length, (i + 1) * (multi ? 2 : 1));
    }
    const bytes = Buffer.concat(states.map(state => new Uint8Array(state)));
    assert.equal(bytes.length, states.length * 227);
    save(name, bytes);
}

mkdirSync(output, { recursive: true });
await simulate('forward', 1_000);
await simulate('mixed', 10_000);
await simulate('long', 14_500);
await simulate('multi', 3_000);
await simulate('seeded', 75_000);
await simulate('sprint', 7_000, sprint);
await simulate('desert', 14_000, desert);
await simulate('race', 3_623, sprint);
const bank = readFileSync('examples/high-bank.txt', 'utf8').trim();
const ramp = readFileSync('examples/ramp-gap.txt', 'utf8').trim();
await simulate('bank', 4_000, bank);
await simulate('ramp', 6_000, ramp);

// Four distinct starting seeds per course. Keep the extra 227 MB opt-in.
if (process.argv.includes('--stress')) {
    const courses = [summer, sprint, desert, bank, ramp];
    for (let i = 0; i < 20; i++) {
        await simulate('stress-' + i, 50_000, courses[i % courses.length], Math.imul(0x9e3779b9, i + 1) >>> 0);
    }
}

// Kept separate from the compiler's stress input set.
if (process.argv.includes('--validation')) {
    const tracks = [summer, sprint, desert, bank, ramp];
    await simulate('benchmark-mixed', 26_000, summer, undefined, benchmarkMixed);
    for (let i = 0; i < 20; i++) {
        await simulate('validation-' + i, 50_000, tracks[i % tracks.length], undefined, validationControls(i));
    }
}
