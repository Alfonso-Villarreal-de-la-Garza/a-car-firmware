const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const { pathToFileURL } = require('node:url');
const { chromium } = require(process.env.ACAR_PLAYWRIGHT_MODULE || 'playwright');
const output = path.resolve(__dirname, '../Reports/LidarMapTest');
const report = { passed: false, hardware_access: false, internet_required: false, checks: [], errors: [] };
const pass = (name, details = {}) => report.checks.push({ name, passed: true, ...details });
let browser;
(async () => {
  browser = await chromium.launch(process.env.ACAR_CHROME_PATH
    ? { executablePath: process.env.ACAR_CHROME_PATH, headless: true }
    : { channel: 'chrome', headless: true });
  const context = await browser.newContext({ offline: true, viewport: { width: 1280, height: 720 }, acceptDownloads: true });
  const page = await context.newPage();
  const errors = [], externalRequests = [];
  page.on('pageerror', error => errors.push(error.message));
  page.on('request', request => { if (/^https?:/.test(request.url())) externalRequests.push(request.url()); });
  await page.goto(pathToFileURL(path.join(output, 'index.html')).href);
  await page.waitForFunction(() => document.querySelector('#map')?.dataset.pointCount);
  assert.equal(await page.locator('#error').isVisible(), false);
  pass('Real embedded capture renders without network or hardware');
  for (const size of [{ width: 1280, height: 720 }, { width: 1440, height: 900 }]) {
    await page.setViewportSize(size);
    await page.waitForTimeout(100);
    const layout = await page.evaluate(() => ({
      scrollWidth: document.documentElement.scrollWidth, scrollHeight: document.documentElement.scrollHeight,
      width: innerWidth, height: innerHeight,
      controls: [...document.querySelectorAll('.sidebar button,.sidebar select,.sidebar input,.notes')].map(element => {
        const r = element.getBoundingClientRect(); return { id: element.id || element.className, top: r.top, bottom: r.bottom, left: r.left, right: r.right };
      })
    }));
    assert.equal(layout.scrollWidth, size.width); assert.equal(layout.scrollHeight, size.height);
    assert.ok(layout.controls.every(r => r.top >= 0 && r.bottom <= size.height && r.left >= 0 && r.right <= size.width), JSON.stringify(layout));
    pass('Desktop has no scrolling or hidden controls', { viewport: size });
  }
  await page.setViewportSize({ width: 1440, height: 900 });
  await page.screenshot({ path: path.join(output, 'preview.png') });
  const firstFrame = await page.locator('#map').getAttribute('data-frame-index');
  await page.locator('#play').click(); await page.waitForTimeout(520);
  assert.notEqual(await page.locator('#map').getAttribute('data-frame-index'), firstFrame);
  await page.locator('#play').click();
  pass('Recorded playback advances and pauses');
  await page.locator('#frame').fill('0'); await page.locator('#frame').dispatchEvent('input');
  const zeroKnown = await page.locator('#known').textContent(), zeroSupport = await page.locator('#support').textContent();
  await page.locator('#dx').fill('0.5'); await page.locator('#dx').dispatchEvent('input');
  assert.match(await page.locator('#overlap-status').textContent(), /insuficiente/);
  assert.notEqual(await page.locator('#support').textContent(), zeroSupport);
  pass('Simulated 0.5m misalignment warns on insufficient overlap', { originalKnown: zeroKnown, shiftedKnown: await page.locator('#known').textContent(), originalSupport: zeroSupport, shiftedSupport: await page.locator('#support').textContent() });
  await page.locator('#reset').click();
  assert.equal(await page.locator('#dx').inputValue(), '0'); assert.equal(await page.locator('#known').textContent(), zeroKnown);
  pass('Simulation reset restores original comparison without mutating map');
  for (const range of ['1', '2', '4', '8', '12']) await page.locator('#range').selectOption(range);
  pass('All five view ranges render');
  const downloadEvent = page.waitForEvent('download'); await page.locator('#download').click(); const download = await downloadEvent;
  const downloaded = JSON.parse(fs.readFileSync(await download.path(), 'utf8'));
  const original = JSON.parse(fs.readFileSync(path.join(output, 'map_test.json'), 'utf8'));
  assert.deepEqual(downloaded, original);
  pass('Downloaded JSON equals original payload after transforms and reset');
  assert.deepEqual(externalRequests, []); assert.deepEqual(errors, []);
  pass('No external requests and no JavaScript errors');
  report.passed = true;
})().catch(error => { report.errors.push(error.stack || String(error)); process.exitCode = 1; }).finally(async () => {
  if (browser) await browser.close();
  fs.writeFileSync(path.join(output, 'qa.json'), JSON.stringify(report, null, 2) + '\n');
  console.log(JSON.stringify(report, null, 2));
});
