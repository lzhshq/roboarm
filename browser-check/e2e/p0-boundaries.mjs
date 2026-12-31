import { chromium, expect } from "@playwright/test";
import { writeFile } from "node:fs/promises";
const browser = await chromium.launch({
  executablePath: process.env.CHROME_PATH || "/usr/bin/google-chrome",
  headless: true,
  args: [
    "--no-sandbox",
    "--use-angle=swiftshader",
    "--enable-unsafe-swiftshader",
  ],
});
const page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
const report = {};
try {
  await page.goto(
    (process.env.P0_BASE_URL || "http://localhost:4173") +
      "/fr3-model.html?test#joint-control",
  );
  await page.waitForFunction(() => window.__P0);
  await page.evaluate(() => __P0.select(1));
  const before = await page.evaluate(() => __P0.state());
  let pts = await page.evaluate(() => __P0.ring());
  await page.mouse.move(pts[0].x, pts[0].y);
  await page.mouse.down();
  await page.mouse.move(pts[3].x, pts[3].y, { steps: 6 });
  expect(
    Math.abs((await page.evaluate(() => __P0.state())).target[1]),
  ).toBeGreaterThan(0.001);
  await page
    .locator("canvas")
    .dispatchEvent("pointercancel", { pointerId: 1, pointerType: "mouse" });
  await page.mouse.up();
  report.pointercancel = await page.evaluate(() => __P0.state());
  expect(report.pointercancel.target).toEqual(before.target);
  pts = await page.evaluate(() => __P0.ring());
  await page.mouse.move(pts[0].x, pts[0].y);
  await page.mouse.down();
  await page.mouse.move(-25, -25, { steps: 15 });
  await page.mouse.up();
  report.offscreen = await page.evaluate(() => __P0.state());
  expect(report.offscreen.time).toBe(0);
  expect(report.offscreen.q).toEqual(before.q);
  expect(report.offscreen.target.every(Number.isFinite)).toBe(true);
  await page.evaluate(() => __P0.target(1, 0));
  async function dot() {
    return page.evaluate(() => {
      const rt = __P0.runtime,
        j = rt.joints[1],
        a = Array.from(rt.data.xaxis.slice(j.id * 3, j.id * 3 + 3)),
        p = Array.from(rt.data.xanchor.slice(j.id * 3, j.id * 3 + 3)),
        c = __P0.render().camera,
        d = c.map((v, i) => v - p[i]);
      return Math.abs(
        a.reduce((s, v, i) => s + v * d[i], 0) / Math.hypot(...d),
      );
    });
  }
  // Orbit through actual canvas drags until the selected ring is nearly edge-on.
  for (let k = 0; k < 40 && (await dot()) > 0.06; k++) {
    await page.mouse.move(1230, 770);
    await page.mouse.down();
    await page.mouse.move(1250, 770, { steps: 4 });
    await page.mouse.up();
    await page.waitForTimeout(150);
  }
  report.edgeDot = await dot();
  expect(report.edgeDot).toBeLessThan(0.06);
  pts = await page.evaluate(() => __P0.ring());
  let rejected = false;
  for (let k = 0; k < pts.length; k++) {
    await page.mouse.move(pts[k].x, pts[k].y);
    await page.mouse.down();
    if ((await page.locator("#hint").textContent()).includes("接近侧视")) {
      rejected = true;
      await page.mouse.move(pts[(k + 2) % 24].x, pts[(k + 2) % 24].y, {
        steps: 4,
      });
      await page.mouse.up();
      break;
    }
    await page.mouse.up();
  }
  report.edgeRejected = rejected;
  report.afterEdge = await page.evaluate(() => __P0.state());
  expect(rejected).toBe(true);
  expect(report.afterEdge.target[1]).toBe(0);
  expect(report.afterEdge.q).toEqual(before.q);
  await page.screenshot({ path: "evidence/P0/ring-edge-view.png" });
  // Released gestures restore orbit control after both cancellation and outside release.
  const cameraBefore = await page.evaluate(() => __P0.render().camera);
  await page.mouse.move(1200, 770);
  await page.mouse.down();
  await page.mouse.move(1280, 770, { steps: 6 });
  await page.mouse.up();
  await page.waitForTimeout(200);
  report.cameraAfter = await page.evaluate(() => __P0.render().camera);
  expect(report.cameraAfter).not.toEqual(cameraBefore);
  await writeFile(
    "evidence/P0/boundary-results.json",
    JSON.stringify(report, null, 2),
  );
  console.log(JSON.stringify(report, null, 2));
} finally {
  await browser.close();
}
