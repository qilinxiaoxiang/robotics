// Probe CHARGING.html at desktop and 390 px phone width: overflow, broken images, marker positions. Saves full-page screenshots.
import { launch } from '../build/probe/cdp.mjs';
import fs from 'node:fs';
import path from 'node:path';

const PAGE = process.argv[2];
const OUT = process.argv[3];
fs.mkdirSync(OUT, { recursive: true });
const views = [
  { name: 'desk', width: 1280, height: 900, deviceScaleFactor: 1, mobile: false },
  { name: 'mob', width: 390, height: 844, deviceScaleFactor: 1, mobile: true },
];
const CHECK = `(() => {
  const W = innerWidth, wide = [];
  for (const el of document.querySelectorAll('body *')) {
    const r = el.getBoundingClientRect();
    if (r.width && r.right > W + 1) wide.push(el.tagName.toLowerCase() + '.' + [...el.classList].join('.') + ' ' + Math.round(r.right));
  }
  const broken = [...document.querySelectorAll('img')].filter(i => !i.complete || i.naturalWidth === 0).map(i => i.alt);
  const icon = document.querySelectorAll('link[rel="icon"]').length;
  return { scrollW: document.documentElement.scrollWidth, W, wide: wide.slice(0, 8), broken, icon };
})()`;
const b = await launch({ profile: path.join(OUT, '.profile') });
const report = [];
for (const v of views) {
  await b.page('Emulation.setDeviceMetricsOverride', v);
  await b.page('Emulation.setTouchEmulationEnabled', { enabled: v.mobile });
  await b.page('Page.navigate', { url: 'file://' + PAGE });
  await b.waitFor(`document.readyState === 'complete'`);
  await new Promise(r => setTimeout(r, 500));
  const m = await b.eval(CHECK);
  const { cssContentSize } = await b.page('Page.getLayoutMetrics');
  const h = Math.ceil(cssContentSize.height);
  const shot = await b.page('Page.captureScreenshot', { format: 'png', captureBeyondViewport: true, clip: { x: 0, y: 0, width: v.width, height: h, scale: 1 } });
  fs.writeFileSync(path.join(OUT, `${v.name}.png`), Buffer.from(shot.data, 'base64'));
  report.push({ view: v.name, h, ...m });
}
console.log(JSON.stringify(report, null, 1));
await b.close();
