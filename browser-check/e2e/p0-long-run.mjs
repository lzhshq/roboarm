import { chromium } from "@playwright/test";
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
try {
  const page = await browser.newPage({
    viewport: { width: 1000, height: 720 },
  });
  const errors = [];
  page.on("pageerror", (e) => errors.push(e.message));
  await page.goto(
    (process.env.P0_BASE_URL || "http://localhost:5173") +
      "/fr3-model.html?test#joint-control",
  );
  await page.waitForFunction(() => window.__P0);
  const started = Date.now();
  await page.locator("#play-button").click();
  await page.waitForFunction(
    () => __P0.state().time >= 60.02,
    {},
    { timeout: 240000, polling: 500 },
  );
  await page.locator("#play-button").click();
  await page.locator("#signals").click();
  const result = await page.evaluate(() => ({
    state: __P0.state(),
    steps: __P0.runtime.rows.length,
    truncated: __P0.runtime.truncated,
    window: [
      __P0.runtime.rows[0].command_time_s,
      __P0.runtime.rows.at(-1).state_time_s,
    ],
  }));
  result.wall_seconds = (Date.now() - started) / 1000;
  result.errors = errors;
  if (result.steps !== 30000 || !result.truncated || errors.length)
    throw Error(JSON.stringify(result));
  await page.screenshot({ path: "evidence/P0/long-run.png" });
  await writeFile("evidence/P0/long-run.json", JSON.stringify(result, null, 2));
  console.log(JSON.stringify(result, null, 2));
} finally {
  await browser.close();
}
