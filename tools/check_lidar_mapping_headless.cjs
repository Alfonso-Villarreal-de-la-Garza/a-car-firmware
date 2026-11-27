// Runs the actual GUI with a synthetic WebSerial transport. Never opens hardware.
const http = require('node:http');
const fs = require('node:fs');
const path = require('node:path');
const crypto = require('node:crypto');
const assert = require('node:assert/strict');
const { chromium } = require(process.env.ACAR_PLAYWRIGHT_MODULE || 'playwright');
const publicRoot = path.resolve(__dirname, '../telemetry_hub/public');
const output = process.env.ACAR_LIDAR_QA_OUTPUT
  ? path.resolve(process.env.ACAR_LIDAR_QA_OUTPUT)
  : path.resolve(__dirname, '../build/lidar-mapping-qa');
fs.mkdirSync(output, { recursive: true });
const report = { passed: false, hardware_access: false, external_network: false,
  data_source: 'Synthetic room, real GUI modules and fake WebSerial byte stream; no physical observation', checks: [], errors: [] };
const sourceHashes = () => Object.fromEntries(fs.readdirSync(publicRoot).filter(n => /\.(js|html)$/.test(n)).sort()
  .map(name => [name, crypto.createHash('sha256').update(fs.readFileSync(path.join(publicRoot, name))).digest('hex')]));
const startingHashes = sourceHashes();
const pass = (name, details = {}) => report.checks.push({ name, passed: true, ...details });
const save = () => fs.writeFileSync(path.join(output, 'results.json'), JSON.stringify(report, null, 2) + '\n');
function wire(body) {
  let crc = 0xffff;
  for (const byte of Buffer.from(body)) {
    crc ^= byte << 8;
    for (let bit = 0; bit < 8; bit++) crc = ((crc << 1) ^ (crc & 0x8000 ? 0x1021 : 0)) & 0xffff;
  }
  return `@${body}*${crc.toString(16).toUpperCase().padStart(4, '0')}`;
}
let boot = 71, frame = 1, seq = 0, time = 1000, scanSeq = 0, probe = 1;
let pose = { x: 1000, y: -2000, heading: 0 };
const ranges = Array.from({ length: 180 }, (_, bin) => {
  const radians = (2 * bin + 1) * Math.PI / 180;
  return Math.round(Math.min(1.5 / Math.abs(Math.cos(radians)), 1.5 / Math.abs(Math.sin(radians))) * 4000);
});
function sample({ withScan = true, withPose = true, corrupted = false, diagnostic = true, scanRanges = ranges } = {}) {
  time += 200; seq++;
  const lines = [
    `identity t=${time} profile=${diagnostic ? 'LIDAR_C1_DIAGNOSTIC' : '4DRV8874_MANUAL_IMU'} target=${diagnostic ? 'lidar-diagnostic' : 'manual-imu'} motor_mask=15 encoder_mask=15 output_enabled=0 driver_fault_mask=0 git_revision=qa git_dirty=1 source_sha256=${'a'.repeat(64)}`,
    `t=${time} LF=0 A/B=0/0 err=0 | RF=0 A/B=0/0 err=0 | LB=0 A/B=0/0 err=0 | RB=0 A/B=0/0 err=0`,
    'control state=0 faults=0 drivers=0 valid=15 rpm_milli=0,0,0,0 duty_milli=0,0,0,0 cpr_milli=1132100,1132100,1132100,1132100 sign=-1,1,-1,1',
    `pid t=${time} ref_milli=0,0,0,0 ramp_milli=0,0,0,0 kp_bits=981668463,981668463,981668463,981668463 ki_bits=0,0,0,0 kd_bits=0,0,0,0`,
  ];
  if (withPose) lines.push(wire(`P1,${boot},${frame},${seq},${time},1,${pose.x},${pose.y},${pose.heading},68000,200000`));
  if (withScan) {
    scanSeq++;
    for (let part = 0; part < 3; part++) lines.push(wire(`L1,${boot},${probe},${scanSeq},${time},${part},3,${part * 60},60,${scanRanges.slice(part * 60, part * 60 + 60).map(n => n.toString(16).toUpperCase().padStart(4, '0')).join('')}`));
    if (corrupted) lines[lines.length - 1] = lines.at(-1).slice(0, -1) + 'Z';
  }
  return lines;
}
function localizationFixture(kind = 'asymmetric') {
  const inside = (x, y, left, right, bottom, top) => x >= left && x <= right && y >= bottom && y <= top;
  return { schema: 'acar.lidar-map/v1', id: `qa-${kind}`, name: `Synthetic ${kind} global map`,
    origin: { boot_id: 901, frame_seq: 1, seq: 1, time_ms: 1000, valid: 1, x_mm: 9000, y_mm: -10000,
      heading_mdeg: -111000, wheel_diameter_um: 68000, track_um: 200000 },
    mount: { x_m: 0, y_m: 0, yaw_deg_ccw: 0, confirmed: true },
    frame: { id: 'map_local', x_positive: 'forward_at_creation', y_positive: 'left_at_creation', yaw_positive: 'counterclockwise' },
    grid: { width: 250, height: 250, resolution_m: .1, origin_m: [-12.5, -12.5], row_order: 'x_fastest_y_increasing', data: Array.from({ length: 62500 }, (_, i) => {
      const x = -12.5 + (i % 250 + .5) * .1, y = -12.5 + (Math.floor(i / 250) + .5) * .1;
      if (!inside(x, y, -3, 3, -2.5, 2.5)) return -1;
      let value = Math.abs(x + 3) < .1 || Math.abs(x - 3) < .1 || Math.abs(y + 2.5) < .1 || Math.abs(y - 2.5) < .1 ? 100 : 0;
      if (kind === 'asymmetric' && value === 0 && (inside(x, y, -1.9, -1.2, .4, 1.25) || inside(x, y, .75, .85, -2.4, -.6))) value = 100;
      return value;
    }) }, metadata: { created_ms: 0, scan_count: 3, first_scan: { boot_id: 901, probe: 1, seq: 1, time_ms: 1000 }, last_scan: { boot_id: 901, probe: 1, seq: 3, time_ms: 1400 } } };
}
function localizationRanges(map, location) {
  return Array.from({ length: 180 }, (_, bin) => {
    const angle = (location.yaw - (2 * bin + 1)) * Math.PI / 180, c = Math.cos(angle), s = Math.sin(angle);
    for (let d = .05; d < 12; d += .015) {
      const col = Math.floor((location.x + c * d + 12.5) * 10), row = Math.floor((location.y + s * d + 12.5) * 10);
      if (col < 0 || col >= 250 || row < 0 || row >= 250) return 0;
      if (map.grid.data[row * 250 + col] === 100) return Math.round(d * 4000);
    }
    return 0;
  });
}
const requests = [];
const server = http.createServer((req, res) => {
  const pathname = new URL(req.url, 'http://127.0.0.1').pathname;
  requests.push({ method: req.method, path: pathname });
  const target = path.resolve(publicRoot, pathname === '/' ? 'index.html' : pathname.slice(1));
  if (!target.startsWith(publicRoot + path.sep) || !fs.existsSync(target) || !fs.statSync(target).isFile()) { res.writeHead(404); res.end(); return; }
  res.writeHead(200, { 'Content-Type': target.endsWith('.js') ? 'text/javascript; charset=utf-8' : 'text/html; charset=utf-8',
    'Content-Security-Policy': "default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' data: blob:; connect-src 'self';" });
  res.end(fs.readFileSync(target));
});
let browser, page, heartbeat = null, heartbeatBusy = false, globalClock = null;
const feed = async (options = {}) => {
  // During global localization the synthetic MCU uptime follows elapsed host
  // time, including actual UI/Worker scheduling. Explicit replay arrays retain
  // their original timestamp and therefore cannot renew observation age.
  if (globalClock && !Array.isArray(options)) {
    const hostNow = await page.evaluate(() => performance.now());
    time = globalClock.source + Math.round(hostNow - globalClock.host) - 200;
  }
  const lines = Array.isArray(options) ? options : sample(options);
  await page.evaluate(lines => window.__mappingQA.feed(lines), lines);
  await page.waitForTimeout(80);
};
const downloadMap = async () => {
  const event = page.waitForEvent('download');
  await page.locator('#map-save').click();
  const download = await event;
  return JSON.parse(fs.readFileSync(await download.path(), 'utf8'));
};
const count = () => page.locator('#map-canvas').getAttribute('data-scan-count').then(Number);
const liveCount = () => page.locator('#map-canvas').getAttribute('data-live-point-count').then(Number);
const viewport = () => page.locator('#map-canvas').evaluate(canvas => {
  const bounds = canvas.getBoundingClientRect();
  return { x: Number(canvas.dataset.viewX), y: Number(canvas.dataset.viewY), radius: Number(canvas.dataset.radius),
    bounds: { x: bounds.x, y: bounds.y, width: bounds.width, height: bounds.height },
    scrollX, scrollY, browserScale: visualViewport?.scale || 1 };
});
const worldAtPixel = (camera, point) => {
  const side = Math.min(Math.max(60, camera.bounds.width - 62), Math.max(45, camera.bounds.height - 45));
  const scale = side / (2 * camera.radius);
  return { x: camera.x - (point.y - camera.bounds.height / 2) / scale,
    y: camera.y - (point.x - camera.bounds.width / 2) / scale };
};
const pixelForWorld = (camera, point) => {
  const side = Math.min(Math.max(60, camera.bounds.width - 62), Math.max(45, camera.bounds.height - 45));
  const scale = side / (2 * camera.radius);
  return { x: camera.bounds.width / 2 - (point.y - camera.y) * scale,
    y: camera.bounds.height / 2 - (point.x - camera.x) * scale };
};
const writes = () => page.evaluate(() => window.__mappingQA.writes);
function startHeartbeat() {
  if (heartbeat) return;
  heartbeat = setInterval(async () => {
    if (heartbeatBusy) return;
    heartbeatBusy = true;
    try { await feed(); } catch (error) { report.errors.push(`Synthetic telemetry heartbeat: ${error.message}`); }
    finally { heartbeatBusy = false; }
  }, 180);
}
async function stopHeartbeat() {
  if (heartbeat) clearInterval(heartbeat);
  heartbeat = null;
  while (heartbeatBusy) await new Promise(resolve => setTimeout(resolve, 20));
}
(async () => {
  save();
  await new Promise(resolve => server.listen(0, '127.0.0.1', resolve));
  browser = await chromium.launch(process.env.ACAR_CHROME_BINARY
    ? { executablePath: process.env.ACAR_CHROME_BINARY, headless: true }
    : { channel: 'chrome', headless: true });
  report.browser = await browser.version();
  const context = await browser.newContext({ viewport: { width: 1440, height: 900 }, acceptDownloads: true });
  page = await context.newPage();
  page.on('pageerror', error => report.errors.push(error.message));
  await page.route('**/*', route => {
    if (new URL(route.request().url()).hostname === '127.0.0.1') return route.continue();
    report.external_network = true; return route.abort();
  });
  await page.addInitScript(() => {
    let input = null;
    const writes = [];
    const makePort = () => ({
      readable: new ReadableStream({ start(controller) { input = controller; } }),
      writable: new WritableStream({ write(bytes) { writes.push(new TextDecoder().decode(bytes)); } }),
      async open() {}, async close() {}, getInfo() { return { usbVendorId: 0xffff, usbProductId: 0xffff }; },
    });
    Object.defineProperty(navigator, 'serial', { configurable: true, value: { requestPort: async () => makePort() } });
    const workerMessages = [];
    const NativeWorker = window.Worker;
    window.Worker = class extends NativeWorker {
      constructor(...args) {
        super(...args);
        this.addEventListener('message', ({ data }) => {
          workerMessages.push({ direction: 'in', type: data.type, generation: data.generation, jobId: data.jobId,
            result: data.result, state: data.snapshot?.state, quality: data.snapshot?.quality, reason: data.snapshot?.reason,
            scan: data.snapshot?.scan, ageMs: data.snapshot?.ageMs });
          if (workerMessages.length > 160) workerMessages.shift();
        });
      }
      postMessage(data, ...args) {
        workerMessages.push({ direction: 'out', type: data.type, generation: data.generation, jobId: data.jobId,
          seq: data.scan?.seq, now: data.now, ageMs: data.ageMs });
        if (workerMessages.length > 160) workerMessages.shift();
        return super.postMessage(data, ...args);
      }
    };
    window.__mappingQA = { writes, workerMessages,
      feed(lines) { if (!input) throw new Error('Fake serial port not connected'); input.enqueue(new TextEncoder().encode(lines.join('\n') + '\n')); },
      end() { input.close(); input = null; },
      deferImport: false, pendingImport: null,
      releaseImport() { if (!this.pendingImport) throw new Error('No deferred file read'); this.pendingImport(); this.pendingImport = null; },
    };
    const fileText = File.prototype.text;
    File.prototype.text = function () {
      if (!window.__mappingQA.deferImport) return fileText.call(this);
      window.__mappingQA.deferImport = false;
      return new Promise(resolve => { window.__mappingQA.pendingImport = () => resolve(fileText.call(this)); });
    };
  });
  await page.goto(`http://127.0.0.1:${server.address().port}/#lidar`);
  await page.waitForSelector('#map-canvas', { state: 'attached' });
  await page.waitForFunction(() => !document.querySelector('#lidar-view').hidden);
  assert.equal(await page.locator('#navigation-view #lf-rpm').count(), 1);
  assert.equal(await page.locator('#navigation-view #imu-heading-error').count(), 1);
  assert.equal(await page.locator('#lidar-view #lf-rpm, #lidar-view #imu-heading-error').count(), 0);
  assert.equal(await page.locator('#lidar-view #mapping-panel').count(), 1);
  assert.equal(await page.locator('#lidar-view #lidar-live-view').count(), 1);
  assert.equal(await page.locator('#navigation-view #mapping-panel').count(), 0);
  pass('Dedicated LiDAR pane owns map and live scan while encoders and IMU remain in Navigation');
  assert(await page.locator('#map-create').isEnabled());
  await page.locator('#map-create').click();
  assert(await page.locator('#map-setup-dialog').isVisible());
  assert(await page.locator('#map-setup-start').isDisabled());
  assert.match(await page.locator('#map-setup-note').textContent(), /confirma el montaje con la casilla/);
  assert.match(await page.locator('#map-setup-note').textContent(), /espera una posición de ruedas reciente/);
  assert.match(await page.locator('#map-setup-note').textContent(), /inicia Escanear 60 s y espera una nube reciente/);
  await page.locator('#map-mount-confirm').check();
  assert(await page.locator('#map-setup-start').isDisabled(), 'Confirming mount cannot bypass missing pose and scan');
  assert.equal(await count(), 0);
  assert.deepEqual(await writes(), []);
  await page.locator('#map-mount-confirm').uncheck();
  await page.locator('#map-setup-close').click();
  pass('Create opens setup without data and explains each missing prerequisite; final creation remains guarded without serial writes');
  assert(await page.locator('#map-compare').isDisabled());
  await page.locator('#connect').click();
  await feed();
  startHeartbeat();
  await page.waitForFunction(() => !document.querySelector('#map-reset-xy').disabled &&
    document.querySelector('#lidar-live-status').textContent.includes('180/180 sectores'));
  pass('Real app accepts only fresh validated pose and complete scan before creating a map');

  await page.locator('#map-create').click();
  await page.locator('#map-name').fill('QA synthetic room');
  await page.locator('#map-mount-x').fill('0');
  await page.locator('#map-mount-y').fill('0');
  await page.locator('#map-mount-yaw').fill('0');
  assert(await page.locator('#map-setup-start').isDisabled());
  await page.locator('#map-mount-confirm').check();
  await page.locator('#map-setup-start').click();
  for (let index = 0; index < 5; index++) await feed();
  assert(await count() >= 3);
  const orientationCamera = await viewport(), zeroPixel = pixelForWorld(orientationCamera, { x: 0, y: 0 });
  const markerPixels = await page.locator('#map-canvas').evaluate((canvas, origin) => {
    const bounds = canvas.getBoundingClientRect(), context = canvas.getContext('2d');
    const read = (x, y) => Array.from(context.getImageData(Math.round(x * canvas.width / bounds.width),
      Math.round(y * canvas.height / bounds.height), 1, 1).data).slice(0, 3);
    return { above: read(origin.x, origin.y - 5), right: read(origin.x + 8, origin.y) };
  }, zeroPixel);
  const isBlueMarker = color => color.every((value, index) => Math.abs(value - [35, 109, 145][index]) <= 4);
  assert(isBlueMarker(markerPixels.above), `Building wheel marker must point up: ${JSON.stringify(markerPixels)}`);
  assert(!isBlueMarker(markerPixels.right), `Building marker must not point right: ${JSON.stringify(markerPixels)}`);
  pass('During map creation the wheel marker points up at zero degrees without changing canonical coordinates', markerPixels);
  await page.locator('#map-finish').click();
  const frozenCount = await count();
  const baseline = await downloadMap();
  assert(baseline.grid.data.some(value => value === 100));
  assert(baseline.grid.data.some(value => value === 0));
  assert(baseline.grid.data.some(value => value === -1));
  assert.deepEqual(await writes(), []);
  pass('Create builds three-state occupancy; Finalize freezes; Save exports actual map without serial writes', { integrated_scans: frozenCount });

  assert.equal(await page.locator('#map-canvas').getAttribute('data-localized'), 'false');
  assert.equal(await page.locator('#map-global-x').textContent(), '—');
  assert.equal(await page.locator('#map-canvas').getAttribute('data-forward-axis'), 'up');
  assert.equal(await page.locator('#map-canvas').getAttribute('data-left-axis'), 'left');
  pass('Finalizing a symmetric reference cannot promote wheel pose to a trusted global LiDAR location');

  const positionBeforeZoom = { x: await page.locator('#map-x').textContent(), y: await page.locator('#map-y').textContent() };
  const originalViewport = await viewport();
  assert(Number.isFinite(originalViewport.radius) && originalViewport.radius > 0);
  await page.locator('#map-zoom-in').click();
  await page.waitForFunction(radius => Number(document.querySelector('#map-canvas').dataset.radius) < radius, originalViewport.radius);
  const zoomedIn = await viewport();
  await page.locator('#map-zoom-out').click();
  await page.waitForFunction(radius => Number(document.querySelector('#map-canvas').dataset.radius) > radius, zoomedIn.radius);
  pass('Map plus/minus controls change only viewport magnification');

  const beforeWheel = await viewport();
  const anchor = { x: beforeWheel.bounds.width * .62, y: beforeWheel.bounds.height * .42 };
  const worldBeforeWheel = worldAtPixel(beforeWheel, anchor);
  await page.mouse.move(beforeWheel.bounds.x + anchor.x, beforeWheel.bounds.y + anchor.y);
  await page.mouse.wheel(0, -200);
  await page.waitForFunction(radius => Number(document.querySelector('#map-canvas').dataset.radius) < radius, beforeWheel.radius);
  const afterWheel = await viewport(), worldAfterWheel = worldAtPixel(afterWheel, anchor);
  assert(Math.hypot(worldBeforeWheel.x - worldAfterWheel.x, worldBeforeWheel.y - worldAfterWheel.y) < .01,
    `Zoom must keep pointer's metric anchor: ${JSON.stringify({ worldBeforeWheel, worldAfterWheel })}`);
  assert.equal(afterWheel.scrollX, beforeWheel.scrollX); assert.equal(afterWheel.scrollY, beforeWheel.scrollY);
  assert.equal(afterWheel.browserScale, beforeWheel.browserScale);
  pass('Mouse wheel zoom anchors to the map cursor without scrolling or zooming the page', { worldBeforeWheel, worldAfterWheel });

  const beforeDrag = await viewport();
  const dragStart = { x: beforeDrag.bounds.x + beforeDrag.bounds.width * .44, y: beforeDrag.bounds.y + beforeDrag.bounds.height * .55 };
  await page.mouse.move(dragStart.x, dragStart.y); await page.mouse.down();
  await page.mouse.move(dragStart.x + 100, dragStart.y + 45, { steps: 8 }); await page.mouse.up();
  const afterDrag = await viewport();
  assert(afterDrag.x > beforeDrag.x && afterDrag.y > beforeDrag.y, JSON.stringify({ beforeDrag, afterDrag }));
  const dragSide = Math.min(Math.max(60, beforeDrag.bounds.width - 62), Math.max(45, beforeDrag.bounds.height - 45));
  const dragScale = dragSide / (2 * beforeDrag.radius);
  assert(Math.abs(afterDrag.x - beforeDrag.x - 45 / dragScale) < .01, 'Vertical drag must change forward-X camera coordinate');
  assert(Math.abs(afterDrag.y - beforeDrag.y - 100 / dragScale) < .01, 'Horizontal drag must change left-Y camera coordinate');
  assert.equal(afterDrag.radius, beforeDrag.radius);
  pass('Pointer drag pans the map in the image direction without changing scale');

  await page.locator('#map-fit').click();
  const fittedViewport = await viewport();
  const occupiedPoints = baseline.grid.data.flatMap((value, index) => value === 100 ? [{
    x: baseline.grid.origin_m[0] + ((index % baseline.grid.width) + .5) * baseline.grid.resolution_m,
    y: baseline.grid.origin_m[1] + (Math.floor(index / baseline.grid.width) + .5) * baseline.grid.resolution_m,
  }] : []);
  assert(occupiedPoints.length > 0);
  assert(occupiedPoints.every(point => Math.abs(point.x - fittedViewport.x) <= fittedViewport.radius &&
    Math.abs(point.y - fittedViewport.y) <= fittedViewport.radius), 'Fit must include all occupied reference cells');
  await page.locator('#map-center').click();
  const centeredViewport = await viewport();
  assert.equal(centeredViewport.x, 0); assert.equal(centeredViewport.y, 0);
  assert.equal(centeredViewport.radius, fittedViewport.radius);
  pass('Fit frames observed reference and Origin recenters without changing zoom or odometry');

  const limitBounds = centeredViewport.bounds;
  await page.mouse.move(limitBounds.x + limitBounds.width / 2, limitBounds.y + limitBounds.height / 2);
  for (let index = 0; index < 30; index++) await page.mouse.wheel(0, -10000);
  await page.waitForFunction(() => Number(document.querySelector('#map-canvas').dataset.radius) <= .250001);
  const minimumViewport = await viewport();
  await page.mouse.wheel(0, -10000); await page.waitForTimeout(40);
  const minimumAgain = await viewport();
  assert(Math.abs(minimumAgain.radius - .25) < 1e-6);
  assert(Math.hypot(minimumAgain.x - minimumViewport.x, minimumAgain.y - minimumViewport.y) < 1e-8);
  for (let index = 0; index < 30; index++) await page.mouse.wheel(0, 10000);
  await page.waitForFunction(() => Number(document.querySelector('#map-canvas').dataset.radius) >= 24.99999);
  const maximumViewport = await viewport();
  assert(Math.abs(maximumViewport.radius - 25) < 1e-6);
  assert([maximumViewport.x, maximumViewport.y, maximumViewport.radius].every(Number.isFinite));
  pass('Repeated wheel zoom respects 0.25–25 m bounds without drifting or producing invalid coordinates');

  await page.locator('#map-fit').click();
  const afterViewportChanges = await downloadMap();
  assert.deepEqual(afterViewportChanges, baseline);
  assert.equal(await count(), frozenCount);
  assert.deepEqual({ x: await page.locator('#map-x').textContent(), y: await page.locator('#map-y').textContent() }, positionBeforeZoom);
  assert.deepEqual(await writes(), []);
  pass('Zoom, pan, fit and recenter preserve saved map, origin, mounting, X/Y, scan count and serial output');
  await page.screenshot({ path: path.join(output, 'lidar-zoom-controls-1440x900.png') });

  await page.locator('#map-load').click();
  assert(await page.locator('#map-load-dialog').isVisible());
  await page.locator('#map-file').setInputFiles({ name: 'qa-map.json', mimeType: 'application/json', buffer: Buffer.from(JSON.stringify(baseline)) });
  await page.waitForTimeout(100);
  if (await page.locator('#map-load-dialog').isVisible()) await page.locator('#map-load-close').click();
  await feed();
  await page.waitForFunction(() => !document.querySelector('#map-compare').disabled);
  await page.locator('#map-compare').click();
  await feed();
  assert.equal(await count(), frozenCount);
  assert.match(await page.locator('#map-coverage').textContent(), /%/);
  assert.equal(await page.locator('#map-global-x').textContent(), '—');
  assert.deepEqual((await downloadMap()).grid, baseline.grid);
  await page.screenshot({ path: path.join(output, 'lidar-comparing-1440x900.png') });
  pass('Manual wheel comparison reports real coverage while the symmetric map cannot fabricate a global location');

  await page.locator('#map-file').setInputFiles({ name: 'invalid-map.json', mimeType: 'application/json', buffer: Buffer.from('{"schema":"wrong"}') });
  await page.waitForTimeout(100);
  if (await page.locator('#map-load-dialog').isVisible()) await page.locator('#map-load-close').click();
  assert.deepEqual((await downloadMap()).grid, baseline.grid);
  pass('Invalid imported JSON leaves the valid frozen map intact');

  await page.evaluate(() => { window.__mappingQA.deferImport = true; });
  await page.locator('#map-file').setInputFiles({ name: 'delayed-map.json', mimeType: 'application/json', buffer: Buffer.from(JSON.stringify({ ...baseline, name: 'Late overwrite must not win' })) });
  await page.waitForFunction(() => Boolean(window.__mappingQA.pendingImport));
  await page.locator('#map-reset-xy').click();
  await page.evaluate(() => window.__mappingQA.releaseImport());
  await page.waitForTimeout(100);
  assert.equal((await downloadMap()).name, baseline.name);
  pass('Reset invalidates an asynchronous older file load so late completion cannot overwrite the current map');

  const priorLiveCount = await liveCount();
  await feed({ corrupted: true });
  assert.equal(await count(), frozenCount);
  assert.equal(await liveCount(), priorLiveCount);
  pass('Corrupted partial scan cannot alter the map or valid comparison overlay');

  pose = { x: 2500, y: -1000, heading: 0 };
  await feed();
  assert.notEqual((await page.locator('#map-x').textContent()).trim(), '0.00 m');
  await page.locator('#map-reset-xy').click();
  await page.waitForFunction(() => Number(document.querySelector('#map-canvas').dataset.poseX) === 0 && Number(document.querySelector('#map-canvas').dataset.poseY) === 0);
  const afterReset = await downloadMap();
  assert.deepEqual(afterReset.grid, baseline.grid);
  assert.deepEqual(afterReset.origin, baseline.origin);
  assert.deepEqual(await writes(), []);
  pass('Cero ruedas works without IMU and retains canonical grid and saved map origin');

  await page.locator('#map-fit').click();
  const fittedAfterReset = await viewport();
  assert(occupiedPoints.every(point => Math.abs(point.x - fittedAfterReset.x) <= fittedAfterReset.radius &&
    Math.abs(point.y - fittedAfterReset.y) <= fittedAfterReset.radius), 'Fixed-map Fit must preserve canonical map coordinates after wheel reset');
  assert.equal(await page.locator('#map-x').textContent(), '0.00 m');
  assert.equal(await page.locator('#map-y').textContent(), '0.00 m');
  pass('Fixed-map Fit stays canonical after wheel reset while secondary wheel position remains zero');

  await stopHeartbeat();
  pose = { x: 3000, y: -1000, heading: 0 };
  await feed({ diagnostic: false, withScan: false });
  await page.waitForFunction(() => Number(document.querySelector('#map-canvas').dataset.poseX) === .5);
  assert.equal(Number(await page.locator('#map-canvas').getAttribute('data-pose-y')), 0);
  pose = { x: 3500, y: -1000, heading: 0 };
  await feed({ diagnostic: false, withScan: false });
  await page.waitForFunction(() => Number(document.querySelector('#map-canvas').dataset.poseX) === 1);
  assert.equal(Number(await page.locator('#map-canvas').getAttribute('data-pose-y')), 0);
  assert.equal(await count(), frozenCount);
  assert(await page.locator('#lidar-start').isDisabled());
  assert.deepEqual((await downloadMap()).grid, baseline.grid);
  pass('Recurring normal-firmware identities pause LiDAR only and preserve X/Y reset origin across later P1 positions');
  await feed();
  startHeartbeat();

  boot = 72; seq = 0; scanSeq = 0; time += 500;
  pose = { x: 0, y: 0, heading: 0 };
  await feed();
  assert(await page.locator('#map-compare').isDisabled());
  await page.locator('#map-align-start').click();
  await page.locator('#map-align-confirm').click();
  await feed();
  await page.waitForFunction(() => !document.querySelector('#map-compare').disabled);
  await page.locator('#map-fit').click();
  pass('New MCU boot invalidates map alignment until explicit physical-start re-anchoring');

  for (const [width, height] of [[1280, 720], [1440, 900]]) {
    await page.setViewportSize({ width, height });
    for (const tab of ['odometry', 'navigation', 'lidar', 'pid']) {
      await page.locator(`#${tab}-tab`).click();
      await feed();
      const metrics = await page.evaluate(() => {
        const main = document.querySelector('main > [role="tabpanel"]:not([hidden])');
        const bounds = main.getBoundingClientRect();
        const controls = [...main.querySelectorAll('button,select,input,canvas')].filter(element => element.getClientRects().length && !element.closest('dialog:not([open])'));
        return { w: innerWidth, h: innerHeight, sw: document.documentElement.scrollWidth, sh: document.documentElement.scrollHeight,
          panel: { x: bounds.x, y: bounds.y, right: bounds.right, bottom: bounds.bottom },
          clipped: controls.map(element => ({ id: element.id, bounds: element.getBoundingClientRect().toJSON() })).filter(({ bounds: r }) => r.left < 0 || r.right > innerWidth + 1 || r.top < 0 || r.bottom > innerHeight + 1),
          whiteSurface: getComputedStyle(document.documentElement).backgroundColor,
          mapSize: (() => { const r = document.querySelector('#map-canvas').getBoundingClientRect(); return { width: r.width, height: r.height }; })(),
          lidarSize: (() => { const r = document.querySelector('#lidar-live-view').getBoundingClientRect(); return { width: r.width, height: r.height }; })(),
          duplicateIds: [...document.querySelectorAll('[id]')].map(n => n.id).filter((v, i, values) => values.indexOf(v) !== i),
        };
      });
      assert(metrics.sw <= width + 1 && metrics.sh <= height + 1, JSON.stringify(metrics));
      assert(metrics.panel.right <= width + 1 && metrics.panel.bottom <= height + 1, JSON.stringify(metrics));
      assert.deepEqual(metrics.clipped, []);
      assert.deepEqual(metrics.duplicateIds, []);
      assert.equal(metrics.whiteSurface, 'rgb(255, 255, 255)');
      if (tab === 'lidar') {
        assert(metrics.mapSize.width >= 800 && metrics.mapSize.height >= 380, JSON.stringify(metrics));
        assert(metrics.lidarSize.width >= 180 && metrics.lidarSize.height >= 180, JSON.stringify(metrics));
        assert(await page.locator('#navigation-view').isHidden());
        assert(await page.locator('#lidar-view').isVisible());
      } else if (tab === 'navigation') {
        assert(await page.locator('#lf-rpm').isVisible());
        assert(await page.locator('#imu-heading-error').isVisible());
        assert(await page.locator('#mapping-panel').isHidden());
      }
      await page.screenshot({ path: path.join(output, `${tab}-${width}x${height}.png`) });
      pass(`White desktop without scrolling or clipped controls: ${tab} ${width}x${height}`, metrics);
      if (tab === 'lidar') {
        await page.locator('#waypoint-view-tab').click();
        assert(await page.locator('#waypoint-editor').isVisible());
        await page.screenshot({ path: path.join(output, `waypoints-${width}x${height}.png`) });
        await page.locator('#map-view-tab').click();
        assert(await page.locator('#mapping-panel').isVisible());
      }
    }
  }
  await page.locator('#lidar-tab').click();
  await feed();
  await page.locator('#map-compare').click();
  await feed();
  assert.match(await page.locator('#map-coverage').textContent(), /%/);
  await stopHeartbeat();
  await page.waitForTimeout(650);
  await feed({ withPose: false });
  assert.equal(await count(), frozenCount);
  await page.waitForTimeout(4600);
  assert.equal(await liveCount(), 0);
  pass('A stale pose blocks new comparison and five-second display expires without fake refresh');

  await feed();
  await page.evaluate(() => window.__mappingQA.end());
  await page.waitForFunction(() => document.querySelector('#connect').disabled === false);
  assert(await page.locator('#map-compare').isDisabled());
  assert.equal(await liveCount(), 0);
  assert.deepEqual((await downloadMap()).grid, baseline.grid);
  pass('Disconnect clears live data and permission but retains the frozen map for export');
  assert.deepEqual(await writes(), []);
  await page.locator('#connect').click();
  await feed();
  await page.waitForFunction(() => !document.querySelector('#lidar-start').disabled);
  await page.locator('#lidar-start').click();
  await page.waitForFunction(() => window.__mappingQA.writes.length === 1);
  await page.locator('#lidar-stop').click();
  await page.waitForFunction(() => window.__mappingQA.writes.length === 2);
  assert.deepEqual(await writes(), ['LIDAR LIVE\n', 'LIDAR STOP\n']);
  pass('Existing scan controls still serialize only exact LIDAR LIVE/STOP commands, never ARM or SET');

  // Exercise the actual module Worker and serial parser together. Global
  // search receives only raw scan geometry, not P1 or a manual start position.
  await stopHeartbeat();
  globalClock = { source: time + 200, host: await page.evaluate(() => performance.now()) };
  const globalMap = localizationFixture(), globalOriginal = JSON.stringify(globalMap);
  const importFixture = async map => {
    await page.locator('#map-load').click();
    await page.locator('#map-file').setInputFiles({ name: `${map.id}.json`, mimeType: 'application/json', buffer: Buffer.from(JSON.stringify(map)) });
    await page.waitForFunction(id => document.querySelector('#map-global-position').dataset.mapId === id, map.id);
    if (await page.locator('#map-load-dialog').isVisible()) await page.locator('#map-load-close').click();
  };
  const globalPose = () => page.locator('#map-global-position').evaluate(node => ({
    state: node.dataset.state, x: Number(node.dataset.x), y: Number(node.dataset.y), yaw: Number(node.dataset.yaw),
    source: node.dataset.source, mapId: node.dataset.mapId, frame: node.dataset.frame, fresh: node.dataset.fresh,
    ageMs: Number(node.dataset.ageMs), confirmations: Number(node.dataset.confirmations),
  }));
  const acquireGlobal = async (map, location) => {
    const scanRanges = localizationRanges(map, location);
    for (let index = 0; index < 8; index++) {
      await feed({ withPose: false, scanRanges });
      await page.waitForTimeout(220);
      (report.localization_attempts ||= []).push({ truth: location, attempt: index + 1,
        rawSequence: await page.locator('#lidar-live-view').getAttribute('data-scan-sequence'), ...await globalPose() });
      if (await page.locator('#map-canvas').getAttribute('data-localized') === 'true') break;
    }
    await page.waitForFunction(() => document.querySelector('#map-canvas').dataset.localized === 'true', null, { timeout: 6000 });
    return { pose: await globalPose(), scanRanges };
  };
  await importFixture(globalMap);
  assert.equal(await page.locator('#map-global-x').textContent(), '—');
  assert(await page.locator('#map-align-start').isVisible(), 'Global search must work while manual wheel alignment remains pending');
  const truth = { x: 1.4, y: .55, yaw: 37 };
  const acquired = await acquireGlobal(globalMap, truth);
  assert(Math.hypot(acquired.pose.x - truth.x, acquired.pose.y - truth.y) < .15, JSON.stringify(acquired.pose));
  assert(Math.abs(acquired.pose.yaw - truth.yaw) < 3, JSON.stringify(acquired.pose));
  assert.equal(acquired.pose.source, 'lidar-map'); assert.equal(acquired.pose.frame, 'sensor');
  assert(acquired.pose.confirmations >= 3);
  assert.equal(await liveCount(), 180);
  assert(requests.some(request => request.path === '/lidar-map-localization-worker.js'), 'The actual browser module Worker must be loaded');
  assert(requests.some(request => request.path === '/lidar-map-localization.js'));
  assert.match(await page.locator('#map-global-position').getAttribute('title'), /provisional hasta medirlo/);
  await page.screenshot({ path: path.join(output, 'lidar-global-localized-nonzero-1440x900.png') });
  pass('Actual module Worker localizes a nonzero unknown sensor pose from raw L1 scans without P1 or manual wheel alignment', acquired.pose);

  pose = { x: 12000, y: -8000, heading: 80000 };
  await feed({ withScan: false });
  const beforeZeros = await globalPose();
  await page.locator('#map-reset-xy').click();
  await feed({ withPose: false, scanRanges: acquired.scanRanges });
  const beforeDeltaZero = await globalPose();
  await page.locator('#map-lidar-reference').click();
  const afterZeros = await globalPose();
  assert(Math.hypot(afterZeros.x - beforeZeros.x, afterZeros.y - beforeZeros.y) < .02);
  assert(Math.abs(afterZeros.yaw - beforeDeltaZero.yaw) < .01);
  assert.equal(await page.locator('#map-x').textContent(), '0.00 m');
  await page.locator('#map-zoom-in').click(); await page.locator('#map-zoom-out').click(); await page.locator('#map-fit').click();
  const afterGlobalZoom = await globalPose();
  assert.equal(afterGlobalZoom.x, afterZeros.x); assert.equal(afterGlobalZoom.y, afterZeros.y); assert.equal(afterGlobalZoom.yaw, afterZeros.yaw);
  const savedGlobal = await downloadMap();
  assert.deepEqual(savedGlobal.grid, globalMap.grid); assert.deepEqual(savedGlobal.origin, globalMap.origin); assert.deepEqual(savedGlobal.mount, globalMap.mount);
  assert.equal(JSON.stringify(globalMap), globalOriginal);
  assert.deepEqual(await writes(), ['LIDAR LIVE\n', 'LIDAR STOP\n']);
  pass('Cero ruedas, Cero Δ and zoom cannot shift global LiDAR pose or modify the fixed map origin, mounting or grid');

  await page.locator('#map-relocalize').click();
  assert.equal(await page.locator('#map-global-x').textContent(), '—');
  assert.equal(await page.locator('#map-canvas').getAttribute('data-localized'), 'false');
  const north = { x: 1.4, y: .55, yaw: 0 };
  const northLock = await acquireGlobal(globalMap, north);
  assert(Math.hypot(northLock.pose.x - north.x, northLock.pose.y - north.y) < .15, JSON.stringify(northLock.pose));
  assert(Math.abs(northLock.pose.yaw) < 3, JSON.stringify(northLock.pose));
  await page.locator('#map-fit').click();
  const northCamera = await viewport(), northPixel = pixelForWorld(northCamera, northLock.pose);
  const purplePixels = await page.locator('#map-canvas').evaluate((canvas, center) => {
    const bounds = canvas.getBoundingClientRect(), context = canvas.getContext('2d');
    const read = (x, y) => Array.from(context.getImageData(Math.round(x * canvas.width / bounds.width), Math.round(y * canvas.height / bounds.height), 1, 1).data).slice(0, 3);
    return { above: read(center.x, center.y - 5), right: read(center.x + 8, center.y) };
  }, northPixel);
  const isPurple = color => color.every((value, index) => Math.abs(value - [124, 61, 184][index]) <= 4);
  assert(isPurple(purplePixels.above), `Globally located zero-degree LiDAR marker must point up: ${JSON.stringify(purplePixels)}`);
  assert(!isPurple(purplePixels.right), `Global zero-degree marker must not point right: ${JSON.stringify(purplePixels)}`);
  await page.screenshot({ path: path.join(output, 'lidar-global-localized-1440x900.png') });
  pass('Relocalizar clears old confidence, reacquires globally, and accepted zero-degree purple marker points up', { pose: northLock.pose, pixels: purplePixels });

  const repeatLines = sample({ withPose: false, scanRanges: northLock.scanRanges });
  await feed(repeatLines);
  await page.waitForTimeout(4300); await feed(repeatLines); await page.waitForTimeout(1100);
  assert.equal(await page.locator('#map-global-x').textContent(), '—');
  assert.equal(await page.locator('#map-canvas').getAttribute('data-localized'), 'false');
  assert.equal(await liveCount(), 0);
  pass('Five-second global hold expires and replayed raw L1 packets cannot revive the marker or accepted point cloud');

  const symmetricMap = localizationFixture('symmetric');
  await importFixture(symmetricMap);
  for (let index = 0; index < 4; index++) { await feed({ withPose: false, scanRanges: localizationRanges(symmetricMap, truth) }); await page.waitForTimeout(220); }
  const ambiguousState = await page.locator('#map-global-position').getAttribute('data-state');
  assert(['ambiguous', 'lost'].includes(ambiguousState), ambiguousState);
  assert.equal(await page.locator('#map-global-x').textContent(), '—');
  assert.equal(await page.locator('#map-canvas').getAttribute('data-localized'), 'false');
  assert.equal(await liveCount(), 0);
  pass('Symmetric loaded geometry remains ambiguous or insufficient instead of inventing a unique location', { state: ambiguousState });

  assert.equal(report.external_network, false);
  assert.deepEqual(report.errors, []);
  report.source_files_sha256 = sourceHashes();
  assert.deepEqual(report.source_files_sha256, startingHashes, 'Source changed while browser QA was running; repeat against a stable build');
  report.script_sha256 = crypto.createHash('sha256').update(fs.readFileSync(__filename)).digest('hex');
  report.worker_trace = await page.evaluate(() => window.__mappingQA.workerMessages);
  report.requests = requests;
  report.passed = true;
  save();
  console.log(JSON.stringify({ passed: true, checks: report.checks.length, errors: report.errors, output }, null, 2));
})().catch(async error => {
  if (page) report.worker_trace = await page.evaluate(() => window.__mappingQA?.workerMessages || []).catch(() => []);
  report.errors.push(error.stack || String(error)); save();
  if (page) await page.screenshot({ path: path.join(output, 'failure.png') }).catch(() => {});
  console.error(error.stack); process.exitCode = 1;
}).finally(async () => {
  await stopHeartbeat();
  await browser?.close();
  await new Promise(resolve => server.close(resolve));
});
