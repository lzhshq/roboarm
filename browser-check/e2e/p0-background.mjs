import { chromium, expect } from "@playwright/test";
import { writeFile } from "node:fs/promises";
const browser = await chromium.launch({
  executablePath: process.env.CHROME_PATH || "/usr/bin/google-chrome",
  headless: process.env.P0_HEADED !== "1",
  args: [
    "--no-sandbox",
    "--use-angle=swiftshader",
    "--enable-unsafe-swiftshader",
  ],
});
const context = await browser.newContext({
  viewport: { width: 1280, height: 720 },
});
try {
  const page = await context.newPage();
  await page.goto(
    (process.env.P0_BASE_URL || "http://localhost:4173") +
      "/fr3-model.html?test#joint-control",
  );
  await page.waitForFunction(() => window.__P0);
  await page.locator("#play-button").click();
  await page.waitForFunction(() => __P0.state().time > 0.01);
  const other = await context.newPage();
  await other.goto("about:blank");
  await other.bringToFront();
  await page.waitForTimeout(300);
  const hidden = await page.evaluate(() => document.hidden);
  console.log({ hidden });
  if (!hidden) {
    console.log(
      "UNTESTED: automated Chrome keeps the page visible; deterministic injected visibility test remains in p0.spec.js.",
    );
    process.exitCode = 2;
  } else {
    const before = await page.evaluate(() => __P0.state());
    expect(await page.locator("#runtime-status").textContent()).toBe("已暂停");
    await page.bringToFront();
    await page.waitForTimeout(300);
    const after = await page.evaluate(() => __P0.state());
    expect(after.time).toBe(before.time);
    await writeFile(
      "evidence/P0/background-real.json",
      JSON.stringify({ hidden, before, after }, null, 2),
    );
    console.log("PASS: real tab visibility change pauses and does not resume.");
  }
} finally {
  await browser.close();
}
