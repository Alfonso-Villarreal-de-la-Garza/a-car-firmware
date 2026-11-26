const http = require('node:http');
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const crypto = require('node:crypto');
const { chromium } = require('C:/Users/alfon/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright');
const publicRoot = path.resolve(__dirname, '../../telemetry_hub/public');
const receipt = { passed: false, hardware_access: false, external_network: false, data_source: 'Synthetic CRC-valid P1/calibrated I1, four encoders and raw bound route. Local Reset at 600ms uses bounded displayed baselines; core capture/trackers remain 500ms and original 5000ms display expiry is preserved. No serial port opened.', checks: [], errors: [] };
const sourceHashes = () => Object.fromEntries(fs.readdirSync(publicRoot).filter(name => /\.(html|js)$/.test(name)).sort().map(name => [name, crypto.createHash('sha256').update(fs.readFileSync(path.join(publicRoot, name))).digest('hex')]));
const beforeHashes = sourceHashes();
const save = () => fs.writeFileSync(path.join(__dirname, 'results.json'), JSON.stringify(receipt, null, 2));
const server = http.createServer((req, res) => {
  const pathname = new URL(req.url, 'http://127.0.0.1').pathname;
  const target = path.resolve(publicRoot, pathname === '/' ? 'index.html' : pathname.slice(1));
  if (!target.startsWith(publicRoot + path.sep) || !fs.existsSync(target) || !fs.statSync(target).isFile()) {
    res.writeHead(404); res.end(); return;
  }
  res.writeHead(200, { 'Content-Type': target.endsWith('.js') ? 'text/javascript' : 'text/html',
    'Content-Security-Policy': "default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' data:; connect-src 'self'" });
  let bytes = fs.readFileSync(target);
  if (target.endsWith(path.sep + 'app.js')) bytes = Buffer.from(bytes.toString('utf8') + '\nglobalThis.__layoutQA = { consume, setMode, waypointEditor, imu, snapshot: () => ({ wheel: lastWheelSnapshot, speed: speedPresentation, imu: imu.observation, imuExpiresAt: imu.expiresAt, map: waypointEditor.getDisplayedReferenceSample(), route: waypointEditor.getRoute() }) };\n');
  res.end(bytes);
});
function crcWire(text) {
  let crc = 0xffff;
  for (const byte of Buffer.from(text)) {
    crc ^= byte << 8;
    for (let bit = 0; bit < 8; ++bit) crc = ((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0)) & 0xffff;
  }
  return `@${text}*${crc.toString(16).padStart(4, '0')}`;
}
const poseWire = (sequence, time) => crcWire(`P1,91,1,${sequence},${time},1,1500,-2000,90000,68000,200000`);
const imuWire = (sequence, time) => crcWire(`I1,91,1,${sequence},${time},0,31,2,0,45000,0`);
function fixtureLines(sequence) {
  const time = 1000 + sequence * 100;
  return [
    `t=${time} LF=-1132 A/B=1/0 err=0 | RF=1132 A/B=0/1 err=0 | LB=-2264 A/B=1/1 err=0 | RB=2264 A/B=0/0 err=0`,
    'control state=0 faults=0 drivers=0 valid=15 rpm_milli=80000,79000,78000,77000 duty_milli=200,210,220,230 cpr_milli=1132100,1132100,1132100,1132100 sign=-1,1,-1,1',
    `pid t=${time} ref_milli=80000,80000,80000,80000 ramp_milli=80000,80000,80000,80000 kp_bits=981668463,981668463,981668463,981668463 ki_bits=0,0,0,0 kd_bits=0,0,0,0`,
    poseWire(sequence, time), `sensor t=${time} yaw=30 front=60`, imuWire(sequence, time),
  ];
}
async function feed(sequence) {
  return page.evaluate(lines => {
    for (const line of lines) globalThis.__layoutQA.consume(line);
    document.querySelector('#status').textContent = 'QA · datos sintéticos';
    document.querySelector('#status').dataset.state = 'demo';
    return performance.now();
  }, fixtureLines(sequence));
}
let browser, page;
(async () => {
  await new Promise(resolve => server.listen(0, '127.0.0.1', resolve));
  browser = await chromium.launch({ executablePath: 'C:/Program Files/Google/Chrome/Application/chrome.exe', headless: true });
  receipt.browser = await browser.version();
  page = await browser.newPage({ viewport: { width: 1366, height: 768 } });
  await page.addInitScript(() => localStorage.setItem('acar.route-draft.v1', JSON.stringify({
    schema: 'acar-route', version: 1, name: 'Ruta QA original',
    frame: { id: 'local-map', units: 'm', origin: 'start', pose_origin: { boot_id: 91, frame_seq: 1 } },
    points: [{ x: 1.5, y: -2 }, { x: 1.5, y: 1 }],
  })));
  page.on('pageerror', error => receipt.errors.push(error.message));
  await page.route('**/*', route => {
    if (new URL(route.request().url()).hostname !== '127.0.0.1') { return route.abort(); }
    return route.continue();
  });
  await page.goto(`http://127.0.0.1:${server.address().port}/`);
  await page.waitForFunction(() => document.querySelector('#pid-view .pid-shell') && globalThis.__layoutQA);
  const duplicateIds = await page.evaluate(() => {
    const ids = [...document.querySelectorAll('[id]')].map(node => node.id);
    return ids.filter((id, index) => ids.indexOf(id) !== index);
  });
  assert.deepEqual(duplicateIds, []);
  await page.evaluate(() => globalThis.__layoutQA.setMode('serial'));
  const firstReceived = await feed(1);
  await page.waitForTimeout(625);
  const beforeReset = await page.evaluate(() => ({
    elapsed: performance.now(), ...globalThis.__layoutQA.snapshot(),
    speedText: document.querySelector('#odometry-speed').textContent,
    rpm: ['lf', 'rf', 'lb', 'rb'].map(channel => document.getElementById(`${channel}-rpm`).textContent),
    imuText: document.getElementById('imu-heading-error').textContent,
    xText: document.getElementById('odometry-x').textContent,
    resetDisabled: document.getElementById('zero-reference').disabled,
    corePose: globalThis.__layoutQA.waypointEditor.getCurrentRawPose(),
    coreImu: globalThis.__layoutQA.imu.fresh(performance.now()),
    captureDisabled: document.getElementById('wp-record').disabled,
  }));
  assert(beforeReset.elapsed - firstReceived >= 600 && beforeReset.elapsed - firstReceived < 1000);
  assert(!beforeReset.resetDisabled && beforeReset.captureDisabled && !beforeReset.coreImu && beforeReset.corePose === null);
  assert.notEqual(beforeReset.imuText, '0°'); assert.notEqual(beforeReset.xText, '0.00 m');
  await page.locator('#zero-reference').click();
  const afterReset = await page.evaluate(() => ({
    elapsed: performance.now(), ...globalThis.__layoutQA.snapshot(),
    values: Object.fromEntries(['odometry-x', 'odometry-y', 'odometry-heading', 'imu-heading-error'].map(id => [id, document.getElementById(id).textContent])),
    speedText: document.querySelector('#odometry-speed').textContent,
    rpm: ['lf', 'rf', 'lb', 'rb'].map(channel => document.getElementById(`${channel}-rpm`).textContent),
    counts: ['lf', 'rf', 'lb', 'rb'].map(channel => document.getElementById(`${channel}-counts`).textContent),
    turns: ['lf', 'rf', 'lb', 'rb'].map(channel => document.getElementById(`${channel}-turns`).textContent),
    mapCaption: document.getElementById('wp-pose').textContent,
    captureDisabled: document.getElementById('wp-record').disabled,
    capturePressed: document.getElementById('wp-record').getAttribute('aria-pressed'),
    corePose: globalThis.__layoutQA.waypointEditor.getCurrentRawPose(),
    coreImu: globalThis.__layoutQA.imu.fresh(performance.now()),
  }));
  assert.equal(afterReset.values['odometry-x'], '0.00 m'); assert.equal(afterReset.values['odometry-y'], '0.00 m');
  assert.equal(afterReset.values['odometry-heading'], '0°'); assert.equal(afterReset.values['imu-heading-error'], '0°');
  assert(afterReset.counts.every(value => value === '0')); assert(afterReset.turns.every(value => value === '0.00'));
  assert.match(afterReset.mapCaption, /vista relativa · X 0 · Y 0 m · giro 0°/);
  assert.equal(afterReset.speedText, beforeReset.speedText); assert.deepEqual(afterReset.rpm, beforeReset.rpm);
  assert.deepEqual(afterReset.wheel, beforeReset.wheel); assert.deepEqual(afterReset.speed, beforeReset.speed);
  assert.deepEqual(afterReset.imu, beforeReset.imu); assert.equal(afterReset.imuExpiresAt, beforeReset.imuExpiresAt);
  assert.deepEqual(afterReset.map.pose, beforeReset.map.pose); assert.equal(afterReset.map.expiresAt, beforeReset.map.expiresAt);
  assert(afterReset.map.ageMs >= beforeReset.map.ageMs); assert.deepEqual(afterReset.route, beforeReset.route);
  assert(afterReset.captureDisabled && !afterReset.coreImu && afterReset.corePose === null && afterReset.capturePressed === 'false');
  await page.screenshot({ path: path.join(__dirname, 'reset-600ms-1366x768.png') });
  receipt.checks.push({ name: 'local-reset-from-600ms-displayed-baselines-keeps-original-data-and-expiry', beforeReset, afterReset }); save();
  await page.waitForTimeout(Math.max(0, firstReceived + 4550 - await page.evaluate(() => performance.now())));
  const beforeExpiry = await page.evaluate(() => ({ elapsed: performance.now(),
    x: document.querySelector('#odometry-x').textContent, speed: document.querySelector('#odometry-speed').textContent,
    odo: document.querySelector('#odometry-heading').textContent, imu: document.querySelector('#imu-heading-error').textContent,
    poseFresh: globalThis.__layoutQA.waypointEditor.getCurrentRawPose() !== null,
    imuFresh: globalThis.__layoutQA.imu.fresh(performance.now()),
    resetDisabled: document.querySelector('#zero-reference').disabled, captureDisabled: document.querySelector('#wp-record').disabled }));
  assert(beforeExpiry.elapsed - firstReceived < 5000 && beforeExpiry.x !== '—' && beforeExpiry.speed !== '—');
  assert.equal(beforeExpiry.odo, beforeExpiry.imu); assert.notEqual(beforeExpiry.odo, '—');
  assert(!beforeExpiry.poseFresh && !beforeExpiry.imuFresh && beforeExpiry.resetDisabled && beforeExpiry.captureDisabled);
  await page.waitForTimeout(650);
  const afterExpiry = await page.evaluate(() => ({ elapsed: performance.now(),
    values: ['odometry-x','odometry-y','odometry-heading','odometry-speed','imu-heading-error'].map(id => document.getElementById(id).textContent),
    caption: document.querySelector('#odometry-status').textContent }));
  assert(afterExpiry.elapsed - firstReceived >= 5000 && afterExpiry.elapsed - firstReceived < 5700);
  assert(afterExpiry.values.every(value => value === '—'), JSON.stringify(afterExpiry));
  assert.match(afterExpiry.caption, /sin actualización/i);
  await feed(1); await page.waitForTimeout(150);
  const duplicateValues = await page.evaluate(() => ['odometry-x','odometry-heading','odometry-speed','imu-heading-error'].map(id => document.getElementById(id).textContent));
  assert(duplicateValues.every(value => value === '—'), JSON.stringify(duplicateValues));
  receipt.checks.push({ name: 'display-five-second-expiry-and-no-duplicate-revival', beforeExpiry, afterExpiry, duplicateValues }); save();
  let sequence = 10;
  for (const [width, height] of [[1280, 720], [1366, 768], [1920, 1080]]) {
    await page.setViewportSize({ width, height });
    for (const view of ['odometry', 'navigation', 'pid']) {
      await page.locator(`#${view}-tab`).click();
      await page.waitForFunction(id => !document.getElementById(id).hidden, `${view}-view`);
      await feed(++sequence);
      await page.waitForTimeout(900);
      const metrics = await page.evaluate(view => {
        const panel = document.querySelector(`#${view}-view`);
        const rect = panel.getBoundingClientRect();
        const selectors = [`#${view}-view`, ...(view === 'navigation' ? ['.vehicle', '.wheel-grid', '#waypoint-editor', '#lidar-map-view', '#lidar-live-view', '.imu'] : []), ...(view === 'odometry' ? ['.odometry-stage', '.odometry-metrics'] : []), ...(view === 'pid' ? ['.pid-shell', '.pid-chart'] : [])];
        return { scrollWidth: document.documentElement.scrollWidth, scrollHeight: document.documentElement.scrollHeight,
          visibleViews: [...document.querySelectorAll('[role="tabpanel"]')].filter(node => !node.hidden).map(node => node.id),
          panel: { x: rect.x, y: rect.y, width: rect.width, height: rect.height, bottom: rect.bottom },
          regions: selectors.map(selector => { const node = document.querySelector(selector); return {
            selector, scrollHeight: node.scrollHeight, clientHeight: node.clientHeight,
            scrollWidth: node.scrollWidth, clientWidth: node.clientWidth }; }),
          waypointCanvasHeight: view === 'navigation' ? document.querySelector('.waypoint-canvas').getBoundingClientRect().height : null,
          controlsVisible: ['connect', 'zero-reference'].every(id => document.getElementById(id).getBoundingClientRect().height > 0),
          allEncoderCardsVisible: view === 'navigation' ? ['lf-rpm', 'rf-rpm', 'lb-rpm', 'rb-rpm'].every(id => document.getElementById(id).getBoundingClientRect().height > 0) : null,
          odometry: view === 'odometry' ? Object.fromEntries(['x', 'y', 'speed', 'heading', 'status'].map(name => [name, document.getElementById(`odometry-${name}`).textContent])) : null,
          vehicleVisible: view === 'odometry' ? !document.getElementById('odometry-car').hasAttribute('hidden') : null,
          stale: {
            poseFresh: globalThis.__layoutQA.waypointEditor.getCurrentRawPose() !== null,
            imuFresh: globalThis.__layoutQA.imu.fresh(performance.now()),
            resetDisabled: document.getElementById('zero-reference').disabled,
            captureDisabled: document.getElementById('wp-record').disabled,
            odoState: document.getElementById('odometry-car').dataset.state,
            imuState: document.getElementById('sensor-car').dataset.state,
            odoOpacity: Number(getComputedStyle(document.getElementById('odometry-car')).opacity),
            imuOpacity: Number(getComputedStyle(document.getElementById('sensor-car')).opacity),
            odoCaption: document.getElementById('odometry-status').textContent,
            imuCaption: document.getElementById('sensor-status').textContent,
            mapCaption: document.getElementById('wp-pose').textContent,
            velocity: document.getElementById('odometry-speed').textContent,
            velocityState: document.getElementById('odometry-speed').dataset.state,
            velocityColor: getComputedStyle(document.getElementById('odometry-speed')).color,
            odoHeading: document.getElementById('odometry-heading').textContent,
            odoTransform: document.getElementById('odometry-car').style.transform,
            imuTransform: document.getElementById('sensor-car').style.getPropertyValue('--heading-error'),
            x: document.getElementById('odometry-x').textContent,
            heading: document.getElementById('imu-heading-error').textContent,
          },
          bodyBackground: getComputedStyle(document.body).backgroundColor,
          rootBackground: getComputedStyle(document.documentElement).backgroundColor };
      }, view);
      assert(metrics.scrollWidth <= width && metrics.scrollHeight <= height, JSON.stringify(metrics));
      assert.deepEqual(metrics.visibleViews, [`${view}-view`]);
      assert(metrics.controlsVisible, JSON.stringify(metrics));
      assert.equal(metrics.stale.poseFresh, false);
      assert.equal(metrics.stale.imuFresh, false);
      assert(!metrics.stale.resetDisabled && metrics.stale.captureDisabled);
      assert.match(metrics.stale.odoCaption, /edad/); assert.match(metrics.stale.imuCaption, /edad/);
      assert.doesNotMatch(metrics.stale.odoCaption, /vencid|sin actualización/i);
      assert.doesNotMatch(metrics.stale.imuCaption, /vencid|sin actualización/i);
      assert.doesNotMatch(metrics.stale.mapCaption, /vencid|sin actualización/i);
      assert.doesNotMatch(metrics.stale.odoCaption, /edad \d+[.,]\d/);
      assert.doesNotMatch(metrics.stale.imuCaption, /edad \d+[.,]\d/);
      assert.notEqual(metrics.stale.x, '—'); assert.notEqual(metrics.stale.heading, '—');
      assert.equal(metrics.stale.velocity, '0.28 m/s');
      assert.equal(metrics.stale.odoHeading, metrics.stale.heading);
      assert.equal(metrics.stale.odoTransform, 'rotate(0deg)'); assert.equal(metrics.stale.imuTransform, '0deg');
      if (view === 'odometry') assert.equal(metrics.stale.odoOpacity, 1);
      if (view === 'navigation') assert.equal(metrics.stale.imuOpacity, 1);
      if (view === 'navigation') assert(metrics.allEncoderCardsVisible);
      if (view === 'odometry') {
        assert(metrics.vehicleVisible && metrics.odometry.x !== '—' && metrics.odometry.y !== '—' && metrics.odometry.heading !== '—', JSON.stringify(metrics));
      }
      assert(metrics.panel.bottom <= height && metrics.panel.height > 300, JSON.stringify(metrics));
      for (const region of metrics.regions) {
        assert(region.scrollHeight <= region.clientHeight + 1, JSON.stringify(region));
        assert(region.scrollWidth <= region.clientWidth + 1, JSON.stringify(region));
      }
      if (view === 'navigation') { assert(metrics.waypointCanvasHeight >= 90, JSON.stringify(metrics)); }
      const screenshot = `${view}-${width}x${height}.png`;
      await page.screenshot({ path: path.join(__dirname, screenshot) });
      receipt.checks.push({ name: 'desktop-view-fits-without-scroll', view, width, height, screenshot, ...metrics }); save();
    }
    await page.locator('#more-menu summary').click();
    const menu = await page.locator('.menu-actions').boundingBox();
    assert(menu.x >= 0 && menu.y >= 0 && menu.x + menu.width <= width && menu.y + menu.height <= height);
    assert.equal(await page.locator('.menu-actions button').count(), 4);
    await page.screenshot({ path: path.join(__dirname, `menu-${width}x${height}.png`) });
    await page.locator('#diagnostic-open').click();
    assert(await page.locator('#diagnostic-dialog').isVisible());
    await page.locator('#diagnostic-close').click();
    await page.evaluate(() => document.querySelector('#more-menu').open = false);
    receipt.checks.push({ name: 'overflow-menu-and-diagnostic-dialog', width, height, menu }); save();
  }
  await page.evaluate(() => { globalThis.__layoutQA.setMode('idle'); globalThis.__layoutQA.setMode('serial'); });
  const independentReceived = await feed(++sequence);
  await page.evaluate(line => globalThis.__layoutQA.waypointEditor.acceptPose(line, 2000), poseWire(sequence, 1000 + sequence * 100));
  await page.waitForTimeout(625);
  const independentAges = await page.evaluate(() => ({
    elapsed: performance.now(), ...globalThis.__layoutQA.snapshot(),
    resetDisabled: document.getElementById('zero-reference').disabled,
    corePose: globalThis.__layoutQA.waypointEditor.getCurrentRawPose(), coreImu: globalThis.__layoutQA.imu.fresh(performance.now()),
    imuAge: globalThis.__layoutQA.imu.headingPresentation(performance.now()).age_ms,
  }));
  assert(independentAges.elapsed - independentReceived >= 600);
  assert(independentAges.map.ageMs >= 2600 && independentAges.map.ageMs < 3000);
  assert(independentAges.imuAge >= 600 && independentAges.imuAge < 1000);
  assert(!independentAges.resetDisabled && independentAges.corePose === null && !independentAges.coreImu);
  await page.locator('#zero-reference').click();
  const independentZero = await page.evaluate(() => ({
    ...globalThis.__layoutQA.snapshot(),
    values: ['odometry-x','odometry-y','odometry-heading','imu-heading-error'].map(id => document.getElementById(id).textContent),
  }));
  assert.deepEqual(independentZero.values, ['0.00 m', '0.00 m', '0°', '0°']);
  assert.equal(independentZero.map.expiresAt, independentAges.map.expiresAt);
  assert.equal(independentZero.imuExpiresAt, independentAges.imuExpiresAt);
  assert.equal(independentZero.wheel.receivedAt, independentAges.wheel.receivedAt);
  assert.deepEqual(independentZero.route, independentAges.route);
  const cleared = await page.evaluate(() => {
    globalThis.__layoutQA.setMode('idle');
    const disconnected = document.getElementById('zero-reference').disabled;
    globalThis.__layoutQA.setMode('serial');
    return { disconnected, newSessionDisabled: document.getElementById('zero-reference').disabled,
      mapSample: globalThis.__layoutQA.waypointEditor.getDisplayedReferenceSample(), imuObservation: globalThis.__layoutQA.imu.observation };
  });
  assert(cleared.disconnected && cleared.newSessionDisabled && cleared.mapSample === null && cleared.imuObservation === null);
  receipt.checks.push({ name: 'independent-source-ages-no-new-skew-gate-and-session-disconnect-clear', independentAges, independentZero, cleared }); save();
  assert.deepEqual(receipt.errors, []);
  assert.deepEqual(sourceHashes(), beforeHashes);
  receipt.source_hashes = beforeHashes;
  receipt.source_hashes_unchanged = true;
  receipt.checked_utc = new Date().toISOString();
  receipt.passed = true; save();
  console.log(JSON.stringify({ passed: true, checks: receipt.checks.length, hardware_access: false }));
})().catch(async error => {
  receipt.error = error.stack || String(error); save();
  if (page) await page.screenshot({ path: path.join(__dirname, 'failure.png') }).catch(() => {});
  console.error(error); process.exitCode = 1;
}).finally(async () => {
  await browser?.close();
  if (server.listening) await new Promise(resolve => server.close(resolve));
});
