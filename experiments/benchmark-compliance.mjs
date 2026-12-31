import { chromium } from "@playwright/test";
import fs from "node:fs/promises";
const browser = await chromium.launch({
  executablePath: "/usr/bin/google-chrome",
  headless: true,
  args: [
    "--no-sandbox",
    "--use-angle=swiftshader",
    "--enable-unsafe-swiftshader",
  ],
});
const page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
const results = [];
for (const panels of [false, true]) {
  await page.goto(
    (process.env.COMPLIANCE_BASE_URL || "http://localhost:4173") +
      "/fr3-model.html?test#gravity",
  );
  await page.reload();
  await page.waitForFunction(() => window.__compliance);
  if (!panels) await page.locator("#close-param").click();
  else await page.locator("#data").click();
  const start = performance.now();
  await page.evaluate(() => {
    __compliance.stopAtTick = 20000;
    __compliance.setRunning(true);
  });
  await page.waitForFunction(() => __compliance.rt.tick >= 20000, null, {
    timeout: 180000,
  });
  const wall = (performance.now() - start) / 1000;
  const data = await page.evaluate(() => ({
    tick: __compliance.rt.tick,
    time: __compliance.rt.plant.data.time,
    frames: __compliance.frameTimes(),
    modelSha: __compliance.rt.modelHash,
  }));
  data.frames.sort((a, b) => a - b);
  results.push({
    panels,
    wall_s: wall,
    simulation_s: data.time,
    steps: data.tick,
    ratio: data.time / wall,
    frame_ms: {
      p50: data.frames[Math.floor(data.frames.length * 0.5)],
      p95: data.frames[Math.floor(data.frames.length * 0.95)],
      max: Math.max(...data.frames),
    },
    modelSha: data.modelSha,
    browser: browser.version(),
    viewport: "1440x900",
    render: "headless Chrome SwiftShader, same page runtime RAF",
  });
  await fs.writeFile(
    "evidence/柔顺控制/P0/performance.json",
    JSON.stringify(results, null, 2),
  );
  console.log(results.at(-1));
}
await browser.close();
