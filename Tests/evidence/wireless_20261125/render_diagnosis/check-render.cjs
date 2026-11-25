// Isolated visual instrumentation. Real GUI assets, synthetic data; no vehicle.
const http = require('node:http');
const fs = require('node:fs');
const path = require('node:path');
const crypto = require('node:crypto');
const { chromium } = require(process.env.ACAR_PLAYWRIGHT_MODULE || 'playwright');
const root = path.resolve(__dirname, '../../telemetry_hub/public');
const sha = data => crypto.createHash('sha256').update(data).digest('hex');
const hashes = Object.fromEntries(fs.readdirSync(root).filter(name => /\.(js|html)$/.test(name))
  .map(name => [name, sha(fs.readFileSync(path.join(root, name)))]));
const requests = [], cases = [], errors = [];
const server = http.createServer((req, res) => {
  const url = new URL(req.url, 'http://localhost');
  requests.push({ method: req.method, pathname: url.pathname });
  const name = url.pathname === '/' ? 'index.html' : url.pathname.slice(1);
  const target = path.resolve(root, name);
  if (req.method !== 'GET' || !target.startsWith(root + path.sep) || !fs.existsSync(target)) {
    res.writeHead(404); res.end(); return;
  }
  res.writeHead(200, { 'Content-Type': name.endsWith('.js') ? 'text/javascript' : 'text/html',
    'Content-Security-Policy': "default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; connect-src 'self'; img-src 'self' data:" });
  res.end(fs.readFileSync(target));
});

let browser;
(async () => {
  await new Promise(resolve => server.listen(0, '127.0.0.1', resolve));
  browser = await chromium.launch({ headless: true,
    ...(process.env.ACAR_CHROME_BINARY ? { executablePath: process.env.ACAR_CHROME_BINARY } : {}) });
  for (const [label, viewport] of [['desktop', { width: 1366, height: 768 }], ['mobile', { width: 390, height: 844 }]]) {
    const context = await browser.newContext({ viewport, deviceScaleFactor: label === 'mobile' ? 2 : 1 });
    const page = await context.newPage();
    page.on('pageerror', error => errors.push({ label, error: error.message }));
    await page.addInitScript(() => {
      const qa = globalThis.__renderQA = { textWrites: [], progressWrites: [], raf: [], mutations: 0,
        inputFrames: [], layoutShifts: [], collecting: false, transmit: true };
      const numeric = /^(lf|rf|lb|rb)-(rpm|turns|percent|counts|ab|errors)$/;
      const text = Object.getOwnPropertyDescriptor(Node.prototype, 'textContent');
      Object.defineProperty(Node.prototype, 'textContent', { ...text, set(value) {
        if (qa.collecting && numeric.test(this.id || '')) qa.textWrites.push({ id: this.id, old: text.get.call(this), value: String(value), at: performance.now() });
        text.set.call(this, value);
      } });
      const progress = Object.getOwnPropertyDescriptor(HTMLProgressElement.prototype, 'value');
      Object.defineProperty(HTMLProgressElement.prototype, 'value', { ...progress, set(value) {
        if (qa.collecting) qa.progressWrites.push({ id: this.id, old: progress.get.call(this), value, at: performance.now() });
        progress.set.call(this, value);
      } });
      new MutationObserver(records => { if (qa.collecting) qa.mutations += records.length; })
        .observe(document, { subtree: true, childList: true, characterData: true });
      if (typeof PerformanceObserver === 'function') {
        try { new PerformanceObserver(list => {
          if (qa.collecting) qa.layoutShifts.push(...list.getEntries().map(entry => entry.value));
        }).observe({ type: 'layout-shift', buffered: false }); } catch {}
      }
      let sequence = 0;
      const packet = () => {
        const seq = ++sequence, ms = 1000 + seq * 200;
        return { schema: 1, session: 42, sequence: seq, age_ms: 20,
          lines: [
            `t=${ms} LF=-1132 A/B=1/0 err=0 | RF=1132 A/B=0/1 err=0 | LB=-1132 A/B=1/0 err=0 | RB=1132 A/B=0/1 err=0`,
            'control state=0 faults=0 drivers=0 valid=15 rpm_milli=100000,100000,100000,100000 duty_milli=300,300,300,300 cpr_milli=1132100,1132100,1132100,1132100 sign=-1,1,-1,1',
            `pid t=${ms} ref_milli=100000,100000,100000,100000 ramp_milli=100000,100000,100000,100000 kp_bits=981668463,981668463,981668463,981668463 ki_bits=0,0,0,0 kd_bits=0,0,0,0`,
          ], manual: { connected: false, ble_guard: false, permission: 0, stm_state: 0, faults: 0, valid: 15, reason: 0, ack_age: 10 } };
      };
      const originalFetch = globalThis.fetch;
      globalThis.fetch = async (url, options) => {
        if (String(url).includes('/api/telemetry')) return new Response(JSON.stringify(packet()), { headers: { 'Content-Type': 'application/json' } });
        return originalFetch(url, options);
      };
      globalThis.WebSocket = class {
        constructor() {
          const send = () => {
            if (!qa.transmit) return;
            const value = packet();
            if (value.sequence === 6) value.age_ms = 0xffffffff;
            if (qa.collecting) qa.inputFrames.push({ sequence: value.sequence, invalid: value.age_ms === 0xffffffff, at: performance.now() });
            this.onmessage?.({ data: JSON.stringify(value) });
          };
          this.first = setTimeout(send, 10); this.timer = setInterval(send, 200);
        }
        close() { clearTimeout(this.first); clearInterval(this.timer); }
      };
      qa.collect = count => new Promise(resolve => {
        qa.collecting = true;
        const frame = () => {
          const fields = [...document.querySelectorAll('.wheel-grid dd, .speed-caption strong')];
          const rpm = document.querySelector('#lf-rpm');
          const style = getComputedStyle(rpm), rectangle = rpm.getBoundingClientRect();
          qa.raf.push({ at: performance.now(), fields: fields.map(field => [field.id, field.textContent]),
            bars: [...document.querySelectorAll('.speed progress')].map(bar => bar.value),
            rpmStyle: { visibility: style.visibility, opacity: style.opacity, display: style.display },
            rpmRect: { x: rectangle.x, y: rectangle.y, width: rectangle.width, height: rectangle.height } });
          if (qa.raf.length < count) requestAnimationFrame(frame);
          else { qa.collecting = false; resolve(); }
        };
        requestAnimationFrame(frame);
      });
    });
    await page.goto(`http://127.0.0.1:${server.address().port}/?source=esp32`);
    await page.locator('#connect').click();
    await page.waitForFunction(() => document.querySelector('#lf-rpm').textContent === '100.00');
    const card = page.locator('article[aria-labelledby="lf-title"]');
    const before = await card.screenshot();
    const raw = await page.evaluate(() => globalThis.__renderQA.collect(120).then(() => globalThis.__renderQA));
    const after = await card.screenshot();
    fs.writeFileSync(path.join(__dirname, `${label}-before.png`), before);
    fs.writeFileSync(path.join(__dirname, `${label}-after.png`), after);
    fs.writeFileSync(path.join(__dirname, `${label}-raw.json`), JSON.stringify(raw, null, 2));
    const staleControl = await page.evaluate(() => new Promise(resolve => {
      const qa = globalThis.__renderQA, started = performance.now(), frames = [];
      qa.transmit = false;
      const sample = () => {
        frames.push({ elapsed: performance.now() - started, rpm: document.querySelector('#lf-rpm').textContent });
        if (performance.now() - started < 1250) requestAnimationFrame(sample);
        else {
          qa.transmit = true;
          resolve({ source_pause_ms: 1250, raf_frames: frames.length,
            expired_raf_frames: frames.filter(frame => frame.rpm === '—').length,
            first_expired_frame_ms: frames.find(frame => frame.rpm === '—')?.elapsed ?? null });
        }
      };
      requestAnimationFrame(sample);
    }));
    await page.waitForFunction(() => document.querySelector('#lf-rpm').textContent === '100.00');
    const invalidFrames = raw.raf.filter(frame => frame.fields.some(([, text]) => text === '—') || frame.bars.some(value => value < 30));
    const summary = { label, viewport, raf_frames: raw.raf.length,
      duration_ms: raw.raf.at(-1).at - raw.raf[0].at, input_frames: raw.inputFrames.length,
      injected_invalid_frames: raw.inputFrames.filter(frame => frame.invalid).length,
      text_writes: raw.textWrites.length, transient_dash_writes: raw.textWrites.filter(write => write.value === '—').length,
      progress_writes: raw.progressWrites.length, transient_progress_zero_writes: raw.progressWrites.filter(write => write.value === 0).length,
      mutation_records: raw.mutations, visually_invalid_raf_frames: invalidFrames.length,
      style_states: [...new Set(raw.raf.map(frame => JSON.stringify(frame.rpmStyle)))],
      rpm_rectangles: [...new Set(raw.raf.map(frame => JSON.stringify(frame.rpmRect)))],
      layout_shifts: raw.layoutShifts, before_clip_sha256: sha(before), after_clip_sha256: sha(after),
      clip_pixels_identical: before.equals(after), stale_positive_control: staleControl };
    cases.push(summary);
    await context.close();
  }
  const endHashes = Object.fromEntries(Object.keys(hashes).map(name => [name, sha(fs.readFileSync(path.join(root, name)))]));
  const result = { hardware_access: false, real_network: false, synthetic_rate_hz: 5, synthetic_rpm: 100,
    source_hashes_unchanged: JSON.stringify(hashes) === JSON.stringify(endHashes), browser: await browser.version(), cases, errors, requests };
  fs.writeFileSync(path.join(__dirname, 'results.json'), JSON.stringify(result, null, 2));
  console.log(JSON.stringify(result, null, 2));
})().catch(error => { console.error(error); process.exitCode = 1; }).finally(async () => {
  await browser?.close();
  if (server.listening) await new Promise(resolve => server.close(resolve));
});
