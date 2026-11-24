const http = require('node:http');
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const crypto = require('node:crypto');
const { chromium } = require(process.env.ACAR_PLAYWRIGHT_MODULE || 'playwright');
const root = path.resolve(__dirname, '../telemetry_hub/public');
const output = path.resolve(__dirname, '../build/gui-qa');
fs.mkdirSync(output, { recursive: true });
fs.writeFileSync(path.join(output, 'results.json'), JSON.stringify({ passed: false, status: 'running', hardware_access: false }));
const sourceHashes = Object.fromEntries(['index.html','app.js','telemetry.js','pid.js','wireless.js','diagnostics.js','routes.js','navigation.js','waypoints.js'].map(name =>
  [name, crypto.createHash('sha256').update(fs.readFileSync(path.join(root, name))).digest('hex')]));
const requests = [], errors = [], checks = [];
let sequence = 0, stale = false;
const server = http.createServer((req, res) => {
  requests.push({ method: req.method, path: req.url });
  if (req.url === '/api/telemetry') {
    const time = ++sequence * 200;
    const payload = {
      schema: 1, session: 90001, sequence, age_ms: stale ? 3000 : 50,
      lines: [`t=${time} LF=1132 A/B=1/0 err=0 | RF=1132 A/B=0/1 err=0 | LB=-1 A/B=1/1 err=0 | RB=0 A/B=0/0 err=0`,
        'control state=3 faults=128 drivers=0 valid=15 rpm_milli=0,0,0,0 duty_milli=0,0,0,0 cpr_milli=1132100,1132100,1132100,1132100 sign=-1,1,-1,1',
        `pid t=${time} ref_milli=0,0,0,0 ramp_milli=0,0,0,0 kp_bits=981668463,981668463,981668463,981668463 ki_bits=0,0,0,0 kd_bits=0,0,0,0`],
      manual: { connected: 1, ble_guard: 1, permission: 0, stm_state: 4, faults: 128, valid: 15, reason: 12, ack_age: 50 },
      diagnostic: { boot_id: 1234, reset_flags: 16777216, event_seq: 1, present: 1, event_ms: 100,
        source: 1, manual_reason: 12, faults: 128, drivers: 0, bad_feedback: 0, no_response: 12,
        ref_milli: [330000,330000,330000,330000], rpm_milli: [328607,339208,-5300,0],
        duty_milli: [991,980,1000,1000], live_drivers: 0, current_valid: 15, recovery_ready: 1, age_ms: stale ? 3000 : 50 },
      network: { mode: 'ap', connected: 1, ip: '192.168.4.1', stations: 1, heap: 30000, min_heap: 25000,
        max_block: 18000, http_stack_hwm_bytes: 3000, publisher_stack_hwm_bytes: 2000, sdk_version: '4.4.7', software_coexistence: 1 },
      boot: { esp_session: 90001, esp_reset_reason: 1, stm_boot_id: 1234 },
    };
    res.writeHead(200, {'Content-Type':'application/json', 'Cache-Control':'no-store'});
    return res.end(JSON.stringify(payload));
  }
  if (req.url === '/ws') { res.writeHead(426); return res.end(); }
  const name = new URL(req.url, 'http://localhost').pathname === '/' ? 'index.html' : new URL(req.url, 'http://localhost').pathname.slice(1);
  const target = path.resolve(root, name);
  if (!target.startsWith(root + path.sep) || !fs.existsSync(target)) { res.writeHead(404); return res.end(); }
  res.writeHead(200, {'Content-Type': name.endsWith('.html') ? 'text/html' : 'text/javascript'});
  res.end(fs.readFileSync(target));
});
(async () => {
  await new Promise(resolve => server.listen(0, '127.0.0.1', resolve));
  const base = `http://127.0.0.1:${server.address().port}/?source=esp32`;
  const browser = await chromium.launch({ headless: true, ...(process.env.ACAR_CHROME_BINARY ? { executablePath: process.env.ACAR_CHROME_BINARY } : {}) });
  try {
    const page = await browser.newPage({ viewport: { width: 1440, height: 900 }, acceptDownloads: true });
    page.on('pageerror', error => errors.push(error.message));
    await page.goto(base);
    await page.locator('#connect').click();
    await page.waitForFunction(() => document.querySelector('#diagnostic-count').textContent === '1');
    assert.equal(errors.length, 0);
    for (const [width, height] of [[1440,900],[1366,768],[1920,1080]]) {
      await page.setViewportSize({ width, height });
      const metrics = await page.evaluate(() => ({ w: innerWidth, h: innerHeight, sw: document.documentElement.scrollWidth, sh: document.documentElement.scrollHeight }));
      assert(metrics.sw <= metrics.w && metrics.sh <= metrics.h, JSON.stringify(metrics));
      checks.push({ name: 'desktop-no-scroll', ...metrics });
    }
    await page.setViewportSize({ width: 1440, height: 900 });
    await page.screenshot({ path: path.join(output, 'dashboard.png') });
    await page.locator('#diagnostic-open').click();
    await page.waitForFunction(() => document.querySelector('#diagnostic-event-detail').textContent.includes('avance insuficiente'));
    assert.match(await page.locator('#diagnostic-network').textContent(), /ap/);
    assert.match(await page.locator('#diagnostic-lb-duty').textContent(), /100/);
    assert.match(await page.locator('#diagnostic-current-state').textContent(), /Falla/);
    await page.screenshot({ path: path.join(output, 'diagnostic.png') });
    const downloadPromise = page.waitForEvent('download');
    await page.locator('#diagnostic-export').click();
    const download = await downloadPromise;
    const exportPath = path.join(output, 'synthetic-export.json');
    await download.saveAs(exportPath);
    const exported = JSON.parse(fs.readFileSync(exportPath, 'utf8'));
    assert.equal(exported.saved_events.length, 1);
    assert.equal(exported.saved_events[0].no_response, 12);
    checks.push({ name: 'read-only-diagnostic-and-local-export', passed: true });
    stale = true;
    await page.waitForFunction(() => document.querySelector('#diagnostic-live-drivers').textContent.includes('sin dato reciente'));
    assert.equal(await page.locator('#diagnostic-count').textContent(), '1');
    assert.match(await page.locator('#diagnostic-lb-duty').textContent(), /100/);
    checks.push({ name: 'stale-live-fields-hidden-history-retained', passed: true });
    await page.locator('#diagnostic-close').click();
    await page.locator('#pid-tab').click();
    await page.waitForFunction(() => !document.querySelector('#pid-view').hidden);
    assert.equal(await page.locator('#pid-view').isVisible(), true);
    assert(requests.every(request => request.method === 'GET'));
    assert.equal(errors.length, 0);
    fs.writeFileSync(path.join(output, 'results.json'), JSON.stringify({ passed: true, hardware_access: false, browser: await browser.version(),
      source_files_sha256: sourceHashes, script_sha256: crypto.createHash('sha256').update(fs.readFileSync(__filename)).digest('hex'),
      data_source: 'Synthetic local HTTP fixture; no physical connection, no board observation', checks, errors, requests }, null, 2));
    console.log(JSON.stringify({ passed: true, checks, errors }));
  } finally { await browser.close(); await new Promise(resolve => server.close(resolve)); }
})().catch(error => { console.error(error); server.close(); process.exitCode = 1; });
