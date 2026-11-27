// Offline browser checks for the route editor. Never connects to the vehicle.
const http = require('node:http');
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const crypto = require('node:crypto');
const { chromium } = require(process.env.ACAR_PLAYWRIGHT_MODULE || 'playwright');

const publicRoot = path.resolve(__dirname, '../telemetry_hub/public');
const output = path.resolve(__dirname, '../build/waypoint-qa');
fs.mkdirSync(output, { recursive: true });
const receiptPath = path.join(output, 'results.json');
const checks = [], requests = [], pageErrors = [];
const receipt = { passed: false, status: 'running', hardware_access: false,
  data_source: 'Isolated local browser and route files; no serial, radio association or actuator commands.',
  checks, page_errors: pageErrors, requests };
const saveReceipt = () => fs.writeFileSync(receiptPath, JSON.stringify(receipt, null, 2) + '\n');
saveReceipt();
const sha = bytes => crypto.createHash('sha256').update(bytes).digest('hex');
receipt.script_sha256 = sha(fs.readFileSync(__filename));
receipt.source_files_sha256 = Object.fromEntries(fs.readdirSync(publicRoot)
  .filter(name => /\.(?:html|js)$/.test(name)).map(name => [name, sha(fs.readFileSync(path.join(publicRoot, name)))]));
const securityHeaders = Object.fromEntries(fs.readFileSync(path.join(publicRoot, '_headers'), 'utf8').split(/\r?\n/)
  .map(line => /^\s+([^:]+):\s*(.+)$/.exec(line)).filter(Boolean).map(match => [match[1], match[2]]));
const server = http.createServer((request, response) => {
  const pathname = new URL(request.url, 'http://localhost').pathname;
  requests.push({ method: request.method, path: pathname });
  const name = pathname === '/' ? 'index.html' : pathname.slice(1);
  const target = path.resolve(publicRoot, name);
  if (request.method !== 'GET' || !target.startsWith(publicRoot + path.sep) ||
      !fs.existsSync(target) || !fs.statSync(target).isFile()) {
    response.writeHead(404, securityHeaders); response.end(); return;
  }
  response.writeHead(200, { ...securityHeaders,
    'Content-Type': name.endsWith('.html') ? 'text/html; charset=utf-8' :
      name.endsWith('.js') ? 'text/javascript; charset=utf-8' : 'application/octet-stream' });
  let bytes = fs.readFileSync(target);
  if (name === 'app.js') {
    // Test server only: expose the actual mounted editor for synthetic wire
    // injection. Production assets are untouched and never expose this hook.
    bytes = Buffer.from(bytes.toString('utf8').replace(
      /const waypointEditor = mountWaypointEditor\([^\n]+\);/,
      '$&\nglobalThis.__waypointEditorQA = waypointEditor;'));
  }
  response.end(bytes);
});

let browser, page;
async function showWaypoints(current) {
  await current.locator('#navigation-tab').click();
  await current.waitForFunction(() => !document.querySelector('#navigation-view').hidden);
  await current.locator('#waypoint-view-tab').click();
  await current.locator('#wp-map').waitFor({ state: 'visible' });
}
async function expectPointCount(current, expected) {
  await current.waitForFunction(count => document.querySelectorAll('#wp-map [data-index]').length === count, expected);
}
async function exportRoute(current, name) {
  const downloadPromise = current.waitForEvent('download');
  await current.locator('#wp-export').click();
  const download = await downloadPromise;
  const file = path.join(output, `${name}.json`);
  await download.saveAs(file);
  const route = JSON.parse(fs.readFileSync(file, 'utf8'));
  assert.equal(route.schema, 'acar-route');
  assert.equal(route.version, 1);
  assert.equal(route.frame.id, 'local-map');
  assert.equal(route.frame.units, 'm');
  assert.equal(route.frame.origin, 'start');
  return route;
}
async function addAt(current, positions) {
  await current.locator('#wp-mode-add').click();
  const rectangle = await current.locator('#wp-map').boundingBox();
  assert(rectangle && rectangle.width > 50 && rectangle.height > 40, 'Map must have usable geometry');
  for (const [x, y] of positions) {
    await current.mouse.click(rectangle.x + rectangle.width * x, rectangle.y + rectangle.height * y);
  }
}
async function assertNoScroll(current, width, height, view) {
  await current.setViewportSize({ width, height });
  const metrics = await current.evaluate(() => ({ width: innerWidth, height: innerHeight,
    scrollWidth: document.documentElement.scrollWidth, scrollHeight: document.documentElement.scrollHeight }));
  assert(metrics.scrollWidth <= width && metrics.scrollHeight <= height,
    `${view} must fit ${width}x${height}: ${JSON.stringify(metrics)}`);
  checks.push({ name: 'desktop-no-scroll', view, ...metrics });
}
function watchErrors(current, label) {
  current.on('pageerror', error => pageErrors.push({ page: label, message: error.message }));
}
function check(name, detail = {}) { checks.push({ name, passed: true, ...detail }); saveReceipt(); }
function navigationWire(fields) {
  const payload = fields.join(','); let crc = 0xffff;
  for (const byte of Buffer.from(payload, 'ascii')) {
    crc ^= byte << 8;
    for (let bit = 0; bit < 8; bit++) crc = ((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0)) & 0xffff;
  }
  return `@${payload}*${crc.toString(16).padStart(4, '0')}\n`;
}
function poseWire({ frame = 1, seq = 10, time = 1000, x = 1500, y = 500, heading = 0, valid = 1 } = {}) {
  return navigationWire(['P1', 91, frame, seq, time, valid, x, y, heading, 68000, 200000]);
}
function captureWire({ frame = 1, seq = 1, poseSeq = 10, poseTime = 1000, x = 1500, y = 500, accepted = 1, reason = 0 } = {}) {
  return navigationWire(['W1', 71, seq, 2000 + seq, accepted, reason, 91, frame, poseSeq, poseTime, x, y, 0, accepted ? 20 : 900]);
}

(async () => {
  await new Promise(resolve => server.listen(0, '127.0.0.1', resolve));
  const base = `http://127.0.0.1:${server.address().port}/`;
  browser = await chromium.launch({ headless: true,
    ...(process.env.ACAR_CHROME_BINARY ? { executablePath: process.env.ACAR_CHROME_BINARY } : {}) });
  receipt.browser = await browser.version();
  const context = await browser.newContext({ viewport: { width: 1440, height: 900 }, acceptDownloads: true });
  page = await context.newPage(); watchErrors(page, 'normal');
  await page.goto(base);
  await showWaypoints(page);
  assert.deepEqual(pageErrors, []);
  await page.locator('#wp-save').click();
  await page.waitForFunction(() => document.querySelector('#wp-status').dataset.state === 'error');
  assert.equal(await page.evaluate(() => localStorage.getItem('acar.routes.v1')), null);
  check('empty-route-cannot-be-saved-as-an-executable-path');

  for (const [width, height] of [[1366, 768], [1280, 720], [1440, 900], [1920, 1080]]) {
    await assertNoScroll(page, width, height, 'telemetry');
    const map = await page.locator('#wp-map').boundingBox();
    assert(map.height >= 70, `Map height must remain usable at ${width}x${height}`);
  }
  await page.setViewportSize({ width: 1440, height: 900 });
  await addAt(page, [[0.25, 0.70], [0.50, 0.30], [0.75, 0.65]]);
  await expectPointCount(page, 3);
  const initial = await exportRoute(page, 'initial-route');
  assert.equal(initial.points.length, 3);
  check('click-adds-numbered-metric-waypoints');

  await page.locator('#wp-mode-move').click();
  const firstNode = page.locator('#wp-map [data-index="0"]');
  const beforeDrag = await firstNode.boundingBox();
  await page.mouse.move(beforeDrag.x + beforeDrag.width / 2, beforeDrag.y + beforeDrag.height / 2);
  await page.mouse.down();
  await page.mouse.move(beforeDrag.x + beforeDrag.width / 2 + 30, beforeDrag.y + beforeDrag.height / 2 - 15, { steps: 6 });
  await page.mouse.up();
  const moved = await exportRoute(page, 'dragged-route');
  assert(moved.points[0].x > initial.points[0].x && moved.points[0].y > initial.points[0].y, 'Drag uses x-right/y-up metric frame');
  assert.deepEqual(moved.points.slice(1), initial.points.slice(1));
  check('drag-moves-only-selected-point');

  await page.locator('#wp-point').selectOption('1');
  await page.locator('#wp-x').fill('1.25');
  await page.locator('#wp-y').fill('-2.50');
  await page.locator('#wp-apply').click();
  const numeric = await exportRoute(page, 'numeric-route');
  assert.deepEqual(numeric.points[1], { x: 1.25, y: -2.5 });
  await page.locator('#wp-earlier').click();
  const reordered = await exportRoute(page, 'reordered-route');
  assert.deepEqual(reordered.points[0], numeric.points[1]);
  await page.locator('#wp-later').click();
  assert.deepEqual((await exportRoute(page, 'restored-order')).points, numeric.points);
  check('numeric-edit-and-explicit-point-order');

  await page.locator('#wp-mode-delete').click();
  await page.locator('#wp-map [data-index="2"]').click();
  await expectPointCount(page, 2);
  await page.locator('#wp-undo').click();
  await expectPointCount(page, 3);
  await page.locator('#wp-point').selectOption('2');
  await page.locator('#wp-remove').click();
  await expectPointCount(page, 2);
  await page.locator('#wp-undo').click();
  await expectPointCount(page, 3);
  check('delete-mode-remove-button-and-undo');

  const geometry = (await exportRoute(page, 'before-view-change')).points;
  for (const id of ['wp-zoom-in', 'wp-zoom-out', 'wp-fit', 'wp-center']) await page.locator('#' + id).click();
  assert.deepEqual((await exportRoute(page, 'after-view-change')).points, geometry);
  check('zoom-fit-and-center-preserve-route-coordinates');

  await page.locator('#wp-name').fill('Ruta QA');
  await page.locator('#wp-save').click();
  const saved = await exportRoute(page, 'saved-route');
  assert.equal(saved.name, 'Ruta QA');
  await page.locator('#wp-point').selectOption('0');
  await page.locator('#wp-x').fill('2.75');
  await page.locator('#wp-apply').click();
  const routeValue = await page.locator('#wp-routes option').evaluateAll(options => options.find(option => option.textContent.includes('Ruta QA'))?.value);
  assert(routeValue, 'Saved route must be available in the library');
  await page.locator('#wp-routes').selectOption(routeValue);
  await page.locator('#wp-load').click();
  assert.deepEqual(await exportRoute(page, 'loaded-library-route'), saved);
  check('named-route-save-and-load-restores-ordered-path');

  await page.locator('#wp-name').fill('Borrador QA');
  await page.locator('#wp-point').selectOption('1');
  await page.locator('#wp-y').fill('3.25');
  await page.locator('#wp-apply').click();
  const draft = await exportRoute(page, 'draft-before-reload');
  await page.reload(); await showWaypoints(page);
  assert.deepEqual(await exportRoute(page, 'draft-after-reload'), draft);
  assert((await page.locator('#wp-routes').textContent()).includes('Ruta QA'));
  check('browser-reload-retains-draft-and-saved-library');

  const imported = { schema: 'acar-route', version: 1, name: 'Ruta importada QA',
    frame: { id: 'local-map', units: 'm', origin: 'start' },
    points: [{ x: -4, y: 2 }, { x: 0.5, y: -1 }, { x: 3, y: 3 }] };
  await page.locator('#wp-file').setInputFiles({ name: 'route.json', mimeType: 'application/json', buffer: Buffer.from(JSON.stringify(imported)) });
  await page.waitForFunction(() => document.querySelector('#wp-name').value === 'Ruta importada QA');
  assert.deepEqual(await exportRoute(page, 'imported-route'), imported);
  for (const [name, bytes] of [['malformed.json', Buffer.from('{ broken')], ['oversized.json', Buffer.alloc(262145, ' ')]]) {
    await page.locator('#wp-file').setInputFiles({ name, mimeType: 'application/json', buffer: bytes });
    await page.waitForFunction(() => document.querySelector('#wp-status').dataset.state === 'error');
    assert.deepEqual(await exportRoute(page, name + '-unchanged'), imported);
  }
  check('valid-import-and-invalid-oversized-import-are-atomic');

  // A slow file read must not replace edits performed while that read is pending.
  await page.evaluate(() => {
    window.__waypointOriginalFileText = File.prototype.text;
    File.prototype.text = function () {
      const file = this;
      return new Promise(resolve => {
        window.__waypointResumeImport = async () => resolve(await window.__waypointOriginalFileText.call(file));
      });
    };
  });
  await page.locator('#wp-file').setInputFiles({ name: 'late-route.json', mimeType: 'application/json',
    buffer: Buffer.from(JSON.stringify({ ...imported, name: 'Must not replace active edit' })) });
  await page.waitForFunction(() => typeof window.__waypointResumeImport === 'function');
  await page.locator('#wp-mode-move').click();
  const activePoint = await page.locator('#wp-map [data-index="0"]').boundingBox();
  await page.mouse.move(activePoint.x + activePoint.width / 2, activePoint.y + activePoint.height / 2);
  await page.mouse.down();
  await page.mouse.move(activePoint.x + activePoint.width / 2 + 22, activePoint.y + activePoint.height / 2 - 8, { steps: 4 });
  await page.evaluate(() => window.__waypointResumeImport());
  await page.waitForFunction(() => document.querySelector('#wp-status').dataset.state === 'error');
  assert.match(await page.locator('#wp-status').textContent(), /cambió|mover|importar/i);
  await page.mouse.up();
  await page.evaluate(() => {
    File.prototype.text = window.__waypointOriginalFileText;
    delete window.__waypointOriginalFileText; delete window.__waypointResumeImport;
  });
  const afterDelayedImport = await exportRoute(page, 'edit-retained-after-delayed-import');
  assert.equal(afterDelayedImport.name, imported.name);
  assert.notDeepEqual(afterDelayedImport.points[0], imported.points[0]);
  assert.deepEqual(afterDelayedImport.points.slice(1), imported.points.slice(1));
  check('delayed-import-cannot-replace-an-active-point-drag');

  const maliciousName = '<img src=x onerror="window.__waypointXSS=1">';
  await page.locator('#wp-name').fill(maliciousName); await page.locator('#wp-save').click();
  assert.equal((await exportRoute(page, 'literal-name-route')).name, maliciousName);
  assert.equal(await page.evaluate(() => window.__waypointXSS), undefined);
  assert.equal(await page.locator('img[src="x"]').count(), 0);
  check('route-names-render-as-text');
  await page.locator('#wp-name').fill('Ruta de demostración');
  await page.locator('#wp-save').click();
  await page.locator('#wp-mode-move').click();
  await page.locator('#wp-point').selectOption('1');
  await page.screenshot({ path: path.join(output, 'waypoint-editor.png') });
  for (const [width, height] of [[1366, 768], [1280, 720], [1440, 900], [1920, 1080]]) {
    await assertNoScroll(page, width, height, 'telemetry-with-route');
  }
  await page.locator('#pid-tab').click();
  await page.waitForFunction(() => !document.querySelector('#pid-view').hidden);
  for (const [width, height] of [[1366, 768], [1280, 720], [1440, 900]]) await assertNoScroll(page, width, height, 'pid');
  await showWaypoints(page);

  for (const failure of ['quota', 'blocked-access']) {
    const storageContext = await browser.newContext({ viewport: { width: 1366, height: 768 }, acceptDownloads: true });
    await storageContext.addInitScript(mode => {
      if (mode === 'quota') Storage.prototype.setItem = function () { throw new DOMException('Storage full', 'QuotaExceededError'); };
      else Object.defineProperty(window, 'localStorage', { configurable: true, get() { throw new DOMException('Storage denied', 'SecurityError'); } });
    }, failure);
    const storagePage = await storageContext.newPage(); watchErrors(storagePage, failure);
    await storagePage.goto(base); await showWaypoints(storagePage);
    await addAt(storagePage, [[0.3, 0.6], [0.7, 0.4]]); await expectPointCount(storagePage, 2);
    await storagePage.locator('#wp-name').fill('Sin almacenamiento'); await storagePage.locator('#wp-save').click();
    assert.equal((await exportRoute(storagePage, 'fallback-' + failure)).points.length, 2);
    await storageContext.close();
    check('storage-failure-keeps-editor-and-file-export-usable', { failure });
  }

  const navigationContext = await browser.newContext({ viewport: { width: 1366, height: 768 }, acceptDownloads: true });
  const navigationPage = await navigationContext.newPage(); watchErrors(navigationPage, 'navigation');
  await navigationPage.goto(base); await showWaypoints(navigationPage);
  const injectPose = async (wire, source = 'usb') => navigationPage.evaluate(({ wire, source }) =>
    globalThis.__waypointEditorQA.acceptPose(wire, 0, { source }), { wire, source });
  const injectCapture = async wire => navigationPage.evaluate(wire => globalThis.__waypointEditorQA.acceptCapture(wire), wire);
  const currentRoute = async () => navigationPage.evaluate(() => globalThis.__waypointEditorQA.getRoute());
  assert.equal(await navigationPage.locator('#wp-record').isDisabled(), true);
  assert.equal(await navigationPage.locator('#wp-record').getAttribute('aria-pressed'), 'false');
  assert.equal(await navigationPage.locator('#wp-car').count(), 0);
  await injectPose(poseWire());
  await injectCapture(captureWire());
  await expectPointCount(navigationPage, 0);
  await navigationPage.locator('#wp-record').click();
  assert.match(await navigationPage.locator('#wp-status').textContent(), /siguiente muestra/);
  await injectPose(poseWire({ seq: 11, time: 1010, x: 9000, y: 9000 }));
  await injectCapture(captureWire({ seq: 2 }));
  await expectPointCount(navigationPage, 0);
  assert.match(await navigationPage.locator('#wp-status').textContent(), /muestra posterior/);
  await injectCapture(captureWire({ seq: 3, poseSeq: 11, poseTime: 1010 }));
  await expectPointCount(navigationPage, 1);
  assert.deepEqual((await currentRoute()).points, [{ x: 1.5, y: .5 }]);
  assert.deepEqual((await currentRoute()).frame.pose_origin, { boot_id: 91, frame_seq: 1 });
  await navigationPage.evaluate(({ pose, event }) => globalThis.__waypointEditorQA.acceptNavigation({
    pose, pose_age_ms: 0, events: [event], dropped: 0,
  }, { source: 'usb' }), { pose: poseWire({ seq: 12, time: 1020, x: 9000, y: 9000 }), event: captureWire({ seq: 3, poseSeq: 11, poseTime: 1010 }) });
  await expectPointCount(navigationPage, 1);
  await injectCapture(captureWire({ seq: 4, poseSeq: 11, poseTime: 1010 }));
  await expectPointCount(navigationPage, 1);
  assert.match(await navigationPage.locator('#wp-status').textContent(), /consecutivos|posición/i);
  await injectPose(poseWire({ seq: 13, time: 1030, x: 2500, y: 500 }));
  await injectCapture(captureWire({ seq: 5, poseSeq: 13, poseTime: 1030, x: 2500 }));
  await expectPointCount(navigationPage, 2);
  check('x-capture-uses-frozen-car-position-with-cross-transport-deduplication');

  await navigationPage.waitForFunction(() => document.querySelector('#wp-record').getAttribute('aria-pressed') === 'false');
  // Capturing pauses at 500 ms, while the last displayed position remains for
  // five seconds. A repeated P1 must not revive capture or extend that display.
  assert.equal(await navigationPage.locator('#wp-car').count(), 1);
  assert.equal(await navigationPage.locator('#wp-pose').getAttribute('data-state'), 'stale');
  await injectPose(poseWire({ seq: 13, time: 1030, x: 2500, y: 500 }));
  assert.equal(await navigationPage.locator('#wp-record').getAttribute('aria-pressed'), 'false');
  await navigationPage.waitForFunction(() => !document.querySelector('#wp-car'));
  await injectPose(poseWire({ seq: 13, time: 1030, x: 2500, y: 500 }));
  await navigationPage.waitForTimeout(150);
  assert.equal(await navigationPage.locator('#wp-car').count(), 0);
  await injectCapture(captureWire({ seq: 6, poseSeq: 13, poseTime: 1030, x: 3500 }));
  await expectPointCount(navigationPage, 2);
  await injectPose(poseWire({ seq: 20, time: 2000, x: 3500 }));
  assert.equal(await navigationPage.locator('#wp-record').getAttribute('aria-pressed'), 'false');
  await navigationPage.locator('#wp-record').click();
  await injectCapture(captureWire({ seq: 7, poseSeq: 12, poseTime: 1020, x: 3500 }));
  await expectPointCount(navigationPage, 2);
  await injectCapture(captureWire({ seq: 8, poseSeq: 20, poseTime: 2000, x: 3500 }));
  await expectPointCount(navigationPage, 2);
  await injectPose(poseWire({ seq: 21, time: 2010, x: 3500 }));
  await injectCapture(captureWire({ seq: 9, poseSeq: 21, poseTime: 2010, x: 3500 }));
  await expectPointCount(navigationPage, 3);
  check('stale-pose-pauses-x-recording-and-old-retained-events-are-not-backfilled');

  await injectPose(poseWire({ frame: 2, seq: 1, time: 10, x: 4500 }));
  assert.equal(await navigationPage.locator('#wp-record').getAttribute('aria-pressed'), 'false');
  assert.equal(await navigationPage.locator('#wp-car').count(), 0);
  await navigationPage.locator('#wp-record').click();
  assert.match(await navigationPage.locator('#wp-status').textContent(), /Alinear origen/);
  await navigationPage.locator('#wp-align').click();
  assert.equal((await currentRoute()).frame.pose_origin.frame_seq, 1);
  await navigationPage.locator('#wp-align').click();
  assert.equal((await currentRoute()).frame.pose_origin.frame_seq, 2);
  assert.equal(await navigationPage.locator('#wp-record').getAttribute('aria-pressed'), 'false');
  await injectPose(poseWire({ frame: 2, seq: 2, time: 20, x: 4500 }));
  await navigationPage.locator('#wp-record').click();
  await injectPose(poseWire({ frame: 2, seq: 3, time: 30, x: 4500 }));
  await injectCapture(captureWire({ frame: 2, seq: 10, poseSeq: 3, poseTime: 30, x: 4500 }));
  await expectPointCount(navigationPage, 4);
  check('origin-reset-pauses-capture-and-requires-explicit-route-alignment');

  await injectPose(poseWire({ frame: 2, seq: 4, time: 40, x: 4500 }), 'wifi');
  assert.equal(await navigationPage.locator('#wp-record').getAttribute('aria-pressed'), 'false');
  await navigationPage.locator('#wp-record').click();
  await injectCapture(captureWire({ frame: 2, seq: 11, poseSeq: 4, poseTime: 40, accepted: 0, reason: 2, x: 0, y: 0 }));
  await expectPointCount(navigationPage, 4);
  assert.match(await navigationPage.locator('#wp-status').textContent(), /vencida/);
  await navigationPage.evaluate(() => globalThis.__waypointEditorQA.acceptDrops(1));
  assert.equal(await navigationPage.locator('#wp-record').getAttribute('aria-pressed'), 'false');
  assert.equal(await navigationPage.locator('#wp-record').isDisabled(), false);
  assert.match(await navigationPage.locator('#wp-status').textContent(), /perdieron/);
  const capturedExport = await exportRoute(navigationPage, 'x-captured-route');
  assert.deepEqual(capturedExport.frame.pose_origin, { boot_id: 91, frame_seq: 2 });
  assert.deepEqual(capturedExport.points.map(point => point.x), [1.5, 2.5, 3.5, 4.5]);
  for (const [width, height] of [[1366, 768], [1280, 720], [1440, 900]]) await assertNoScroll(navigationPage, width, height, 'x-capture-controls');
  await injectPose(poseWire({ frame: 2, seq: 5, time: 50, x: 4500 }), 'wifi');
  await navigationPage.screenshot({ path: path.join(output, 'waypoint-x-capture.png') });
  await navigationPage.evaluate(() => {
    globalThis.__staticGridQA = document.querySelector('#wp-map .waypoint-grid');
    globalThis.__staticPointQA = document.querySelector('#wp-map [data-index="0"]');
    globalThis.__movingCarQA = document.querySelector('#wp-car');
    globalThis.__carTransformQA = globalThis.__movingCarQA.getAttribute('transform');
  });
  await injectPose(poseWire({ frame: 2, seq: 6, time: 60, x: 4600, heading: 45000 }), 'wifi');
  assert.equal(await navigationPage.evaluate(() =>
    globalThis.__staticGridQA === document.querySelector('#wp-map .waypoint-grid') &&
    globalThis.__staticPointQA === document.querySelector('#wp-map [data-index="0"]') &&
    globalThis.__movingCarQA === document.querySelector('#wp-car') &&
    globalThis.__carTransformQA !== document.querySelector('#wp-car').getAttribute('transform') &&
    document.querySelector('#wp-car').getAttribute('transform').includes('rotate(-45)')), true);
  await navigationPage.waitForFunction(() => !document.querySelector('#wp-car'));
  await navigationPage.waitForTimeout(250);
  assert.equal(await navigationPage.evaluate(() =>
    globalThis.__staticGridQA === document.querySelector('#wp-map .waypoint-grid') &&
    globalThis.__staticPointQA === document.querySelector('#wp-map [data-index="0"]')), true);
  await injectPose(poseWire({ frame: 2, seq: 7, time: 70, x: 4700 }), 'wifi');
  assert.equal(await navigationPage.locator('#wp-car').count(), 1);
  assert.equal(await navigationPage.evaluate(() =>
    globalThis.__staticGridQA === document.querySelector('#wp-map .waypoint-grid')), true);
  check('live-pose-only-updates-car-marker-and-stale-ticks-preserve-static-svg-nodes');
  await navigationPage.evaluate(() => globalThis.__waypointEditorQA.onSourceDisconnect());
  assert.equal(await navigationPage.locator('#wp-record').isDisabled(), true);
  assert.equal(await navigationPage.locator('#wp-car').count(), 0);
  assert.deepEqual((await currentRoute()).points, capturedExport.points);
  await navigationPage.reload(); await showWaypoints(navigationPage);
  assert.equal(await navigationPage.locator('#wp-record').getAttribute('aria-pressed'), 'false');
  assert.equal(await navigationPage.locator('#wp-record').isDisabled(), true);
  assert.deepEqual((await currentRoute()).points, capturedExport.points);
  check('source-loss-rejected-capture-drop-counter-export-and-reload-keep-safe-recording-state');
  await navigationContext.close();

  assert.deepEqual(pageErrors, []);
  assert(requests.every(request => request.method === 'GET'));
  assert(requests.every(request => request.path === '/' || request.path === '/favicon.ico' || /\.(?:js|html)$/.test(request.path)),
    'Editor must not issue control or telemetry requests');
  check('no-page-errors-no-actuator-or-network-commands');
  const finalHashes = Object.fromEntries(Object.keys(receipt.source_files_sha256)
    .map(name => [name, sha(fs.readFileSync(path.join(publicRoot, name)))]));
  assert.deepEqual(finalHashes, receipt.source_files_sha256, 'GUI source files changed while checking');
  receipt.source_pre_post_verified = true;
  receipt.passed = true; receipt.status = 'passed'; saveReceipt();
  console.log(JSON.stringify({ passed: true, checks: checks.length, page_errors: pageErrors }));
})().catch(async error => {
  receipt.status = 'failed'; receipt.error = error.stack || String(error); saveReceipt();
  if (page && !page.isClosed()) { try { await page.screenshot({ path: path.join(output, 'failure.png') }); } catch {} }
  console.error(error); process.exitCode = 1;
}).finally(async () => {
  if (browser) await browser.close();
  if (server.listening) await new Promise(resolve => server.close(resolve));
});
