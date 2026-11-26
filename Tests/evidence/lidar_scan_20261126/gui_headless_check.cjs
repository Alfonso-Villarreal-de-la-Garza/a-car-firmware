const http = require('node:http');
const fs = require('node:fs');
const path = require('node:path');
const crypto = require('node:crypto');
const assert = require('node:assert/strict');
const { chromium } = require('C:/Users/alfon/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright');
const publicRoot = path.resolve(__dirname, '../../telemetry_hub/public');
const fixture = JSON.parse(fs.readFileSync(path.join(__dirname, 'replayed_scan.json'), 'utf8'));
const hashes = () => Object.fromEntries(fs.readdirSync(publicRoot).filter(n => /\.(html|js)$/.test(n)).sort().map(n => [n, crypto.createHash('sha256').update(fs.readFileSync(path.join(publicRoot, n))).digest('hex')]));
const beforeHashes = hashes();
const receipt = { passed: false, hardware_access: false, external_network: false,
  data_source: fixture.data_source, fixture_sha256: fixture.source_sha256,
  expected_points: fixture.nonzero_points, checks: [], errors: [] };
const save = () => fs.writeFileSync(path.join(__dirname, 'results.json'), JSON.stringify(receipt, null, 2) + '\n');
function crc(text) {
  let value = 0xffff;
  for (const byte of Buffer.from(text)) { value ^= byte << 8; for (let bit = 0; bit < 8; bit++) value = ((value << 1) ^ ((value & 0x8000) ? 0x1021 : 0)) & 0xffff; }
  return `@${text}*${value.toString(16).padStart(4, '0').toUpperCase()}`;
}
function scan(sequence, time) {
  return [0, 1, 2].map(part => crc(`L1,91,1,${sequence},${time},${part},3,${part * 60},60,${fixture.distances_q2.slice(part * 60, part * 60 + 60).map(v => v.toString(16).padStart(4, '0').toUpperCase()).join('')}`));
}
const identity = (time, diagnostic = true) => `identity t=${time} profile=${diagnostic ? 'LIDAR_C1_DIAGNOSTIC' : '4DRV8874_MANUAL_IMU'} target=${diagnostic ? 'lidar-diagnostic' : 'manual-imu'} motor_mask=15 encoder_mask=15 output_enabled=0 driver_fault_mask=0 git_revision=qa git_dirty=1 source_sha256=${'a'.repeat(64)}`;
const readings = time => [
  `t=${time} LF=0 A/B=1/0 err=0 | RF=0 A/B=0/1 err=0 | LB=0 A/B=1/1 err=0 | RB=0 A/B=0/0 err=0`,
  'control state=0 faults=0 drivers=0 valid=15 rpm_milli=0,0,0,0 duty_milli=0,0,0,0 cpr_milli=1132100,1132100,1132100,1132100 sign=-1,1,-1,1',
  `pid t=${time} ref_milli=0,0,0,0 ramp_milli=0,0,0,0 kp_bits=981668463,981668463,981668463,981668463 ki_bits=0,0,0,0 kd_bits=0,0,0,0`,
  crc(`P1,91,1,${time / 100},${time},1,1500,-2000,90000,68000,200000`),
  crc(`I1,91,1,${time / 100},${time},0,31,2,0,45000,0`),
];
const server = http.createServer((req, res) => {
  const pathname = new URL(req.url, 'http://127.0.0.1').pathname;
  const target = path.resolve(publicRoot, pathname === '/' ? 'index.html' : pathname.slice(1));
  if (!target.startsWith(publicRoot + path.sep) || !fs.existsSync(target) || !fs.statSync(target).isFile()) { res.writeHead(404); res.end(); return; }
  res.writeHead(200, { 'Content-Type': target.endsWith('.js') ? 'text/javascript' : 'text/html',
    'Content-Security-Policy': "default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' data:; connect-src 'self'" });
  res.end(fs.readFileSync(target));
});
let browser, page;
const feed = lines => page.evaluate(lines => window.__lidarQA.feed(lines), lines);
const points = () => page.locator('#lidar-live-view').getAttribute('data-point-count').then(Number);
const addCheck = (name, extra = {}) => receipt.checks.push({ name, passed: true, ...extra });
(async () => {
  await new Promise(resolve => server.listen(0, '127.0.0.1', resolve));
  browser = await chromium.launch({ executablePath: 'C:/Program Files/Google/Chrome/Application/chrome.exe', headless: true });
  receipt.browser = await browser.version();
  page = await browser.newPage({ viewport: { width: 1366, height: 768 } });
  page.on('pageerror', e => receipt.errors.push(e.message));
  await page.route('**/*', route => new URL(route.request().url()).hostname === '127.0.0.1' ? route.continue() : route.abort());
  await page.addInitScript(() => {
    let input;
    const writes = [];
    const port = {
      readable: new ReadableStream({ start(controller) { input = controller; } }),
      writable: new WritableStream({ write(bytes) { writes.push(new TextDecoder().decode(bytes)); } }),
      async open() {}, async close() {}, getInfo() { return { usbVendorId: 0xffff, usbProductId: 0xffff }; },
    };
    Object.defineProperty(navigator, 'serial', { configurable: true, value: { requestPort: async () => port } });
    window.__lidarQA = { writes, feed(lines) { input.enqueue(new TextEncoder().encode(lines.join('\n') + '\n')); }, end() { input.close(); } };
  });
  await page.goto(`http://127.0.0.1:${server.address().port}/#navigation`);
  await page.waitForSelector('#lidar-points', { state: 'attached' });
  assert(await page.locator('#lidar-start').isDisabled());
  await page.getByRole('button', { name: 'Conectar', exact: true }).click();
  await feed([identity(1000, false), ...readings(1000)]);
  await page.waitForTimeout(100);
  assert(await page.locator('#lidar-start').isDisabled());
  assert.deepEqual(await page.evaluate(() => window.__lidarQA.writes), []);
  addCheck('normal-firmware-profile-cannot-send-scan-command');
  await feed([identity(2000), ...readings(2000)]);
  await page.waitForFunction(() => !document.querySelector('#lidar-start').disabled);
  await page.locator('#lidar-start').click();
  await page.waitForFunction(() => window.__lidarQA.writes.length === 1);
  assert.deepEqual(await page.evaluate(() => window.__lidarQA.writes), ['LIDAR LIVE\n']);
  addCheck('fresh-diagnostic-profile-only-sends-exact-live-command');
  const first = scan(1, 2000);
  await feed(first.slice(0, 2));
  await page.waitForTimeout(100);
  assert.equal(await points(), 0);
  await feed(first.slice(2));
  await page.waitForFunction(() => document.querySelector('#lidar-live-view').dataset.pointCount === '166');
  assert.equal(await page.locator('#lidar-points circle').count(), fixture.nonzero_points);
  addCheck('recorded-cloud-renders-atomically-after-three-valid-fragments', { rendered_points: fixture.nonzero_points });
  await feed([identity(2200), ...readings(2200)]);
  await page.waitForFunction(() => !document.querySelector('#lidar-stop').disabled);
  await page.locator('#lidar-stop').click();
  await page.waitForFunction(() => window.__lidarQA.writes.length === 2);
  assert.deepEqual(await page.evaluate(() => window.__lidarQA.writes), ['LIDAR LIVE\n', 'LIDAR STOP\n']);
  addCheck('stop-command-is-serialized-and-lidar-only');
  await page.locator('#lidar-range').selectOption('4');
  assert((await points()) < fixture.nonzero_points);
  assert.match(await page.locator('#lidar-live-status').textContent(), /fuera de radio/);
  await page.locator('#lidar-range').selectOption('12');
  assert.equal(await points(), fixture.nonzero_points);
  addCheck('range-selection-reports-clipped-points-and-preserves-observation');
  let sequence = 2, time = 2400;
  for (const [width, height] of [[1280, 720], [1366, 768], [1920, 1080]]) {
    await page.setViewportSize({ width, height });
    for (const tab of ['Odometría', 'Navegación', 'PID']) {
      await feed([identity(time), ...readings(time), ...scan(sequence++, time)]); time += 200;
      await page.getByRole('tab', { name: tab, exact: true }).click();
      const layout = await page.evaluate(() => {
        const d = document.documentElement, b = document.body;
        const active = document.querySelector('[role="tabpanel"]:not([hidden])');
        const r = active.getBoundingClientRect();
        const plot = document.querySelector('#lidar-live-view').getBoundingClientRect();
        return { width: innerWidth, height: innerHeight, scrollWidth: Math.max(d.scrollWidth, b.scrollWidth), scrollHeight: Math.max(d.scrollHeight, b.scrollHeight), panel: { x: r.x, y: r.y, right: r.right, bottom: r.bottom }, lidarPlot: { width: plot.width, height: plot.height }, duplicateIds: [...document.querySelectorAll('[id]')].map(n => n.id).filter((v, i, a) => a.indexOf(v) !== i) };
      });
      assert(layout.scrollWidth <= width + 1, JSON.stringify(layout));
      assert(layout.scrollHeight <= height + 1, JSON.stringify(layout));
      assert(layout.panel.right <= width + 1 && layout.panel.bottom <= height + 1, JSON.stringify(layout));
      assert.deepEqual(layout.duplicateIds, []);
      if (tab === 'Navegación') assert(layout.lidarPlot.width >= 200 && layout.lidarPlot.height >= 80, JSON.stringify(layout));
      const name = `${tab.toLowerCase().replace('í', 'i').replace('ó', 'o')}-${width}x${height}.png`;
      await page.screenshot({ path: path.join(__dirname, name), fullPage: false });
      addCheck(`no-scroll-${tab}-${width}x${height}`, layout);
    }
  }
  await page.getByRole('tab', { name: 'Navegación', exact: true }).click();
  await feed([identity(time), ...readings(time), ...scan(sequence, time)]);
  await page.waitForFunction(() => document.querySelector('#lidar-live-view').dataset.pointCount === '166');
  const validCloudKey = await page.locator('#lidar-live-view').getAttribute('data-scan-sequence');
  await feed([scan(sequence + 1, time + 200)[0].replace(/.$/, 'Z')]);
  await page.waitForTimeout(100);
  assert.equal(await page.locator('#lidar-live-view').getAttribute('data-scan-sequence'), validCloudKey);
  assert.equal(await points(), fixture.nonzero_points);
  addCheck('corrupt-crc-does-not-clear-valid-cloud');
  await page.waitForTimeout(4350);
  assert.equal(await points(), fixture.nonzero_points);
  await feed(scan(sequence, time));
  await page.waitForTimeout(850);
  assert.equal(await points(), 0);
  addCheck('five-second-expiry-is-not-renewed-by-duplicate-fragments');
  await feed([identity(time + 400), ...readings(time + 400), ...scan(sequence + 2, time + 400)]);
  await page.waitForFunction(() => document.querySelector('#lidar-live-view').dataset.pointCount === '166');
  await page.evaluate(() => window.__lidarQA.end());
  await page.waitForFunction(() => document.querySelector('#lidar-live-view').dataset.pointCount === '0');
  assert(await page.locator('#lidar-start').isDisabled());
  assert(await page.locator('#lidar-stop').isDisabled());
  addCheck('disconnect-immediately-clears-cloud-and-command-permission');
  const actual = JSON.parse(fs.readFileSync(path.join(__dirname, 'actual_wire_replay.json'), 'utf8'));
  const actualLines = fs.readFileSync(path.resolve(__dirname, '../../', actual.source_log), 'utf8').split(/\r?\n/).filter(line => line.startsWith('@L1,'));
  assert.equal(actual.completed, 34); assert.equal(actual.invalid, 0);
  await page.reload();
  await page.waitForSelector('#lidar-points', { state: 'attached' });
  await page.getByRole('button', { name: 'Conectar', exact: true }).click();
  await feed([identity(8000), ...readings(8000), ...actualLines.slice(0, 3)]);
  await page.waitForFunction(count => document.querySelector('#lidar-live-view').dataset.pointCount === String(count), actual.first.points);
  await page.setViewportSize({ width: 1366, height: 768 });
  await page.evaluate(() => { document.querySelector('#status').textContent = 'QA · reproducción de captura real · sin hardware'; document.querySelector('#status').dataset.state = 'demo'; });
  await page.screenshot({ path: path.join(__dirname, 'actual-wire-replay-1366x768.png'), fullPage: false });
  addCheck('actual-USB-L1-wire-parses-and-renders-without-reencoding', { source_log: actual.source_log, input_lines: actual.lines, complete_frames: actual.completed, invalid_lines: actual.invalid, rendered_first_scan_points: actual.first.points });
  assert.deepEqual(receipt.errors, []);
  receipt.source_hashes = hashes();
  receipt.source_hashes_unchanged = JSON.stringify(beforeHashes) === JSON.stringify(receipt.source_hashes);
  assert(receipt.source_hashes_unchanged);
  receipt.passed = true;
  receipt.checked_utc = new Date().toISOString();
  save();
  console.log(JSON.stringify({ passed: true, checks: receipt.checks.length, source_hashes_unchanged: true, data_source: receipt.data_source }, null, 2));
})().catch(async error => {
  receipt.errors.push(error.stack); save();
  if (page) await page.screenshot({ path: path.join(__dirname, 'failure.png') }).catch(() => {});
  console.error(error.stack); process.exitCode = 1;
}).finally(async () => { await browser?.close(); await new Promise(resolve => server.close(resolve)); });
