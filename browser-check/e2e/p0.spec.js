import { test, expect } from "@playwright/test";
import fs from "node:fs/promises";
const output = process.env.P0_EVIDENCE_DIR || "evidence/P0/";
async function open(page) {
  await page.goto(`/${process.env.P0_ENTRY || "fr3-joint-legacy.html"}?test#joint-control`);
  await page.waitForFunction(() => window.__P0);
}
async function state(page) {
  return page.evaluate(() => __P0.state());
}
async function panels(page) {
  await page.locator("#param").click();
  await page.locator("#signals").click();
}
const close = (a, b, e = 1e-6) => expect(Math.abs(a - b)).toBeLessThan(e);
test("01/07/11 exact UI runtime baseline and downloads", async ({
  page,
  browser,
}) => {
  const bad = [];
  page.on("response", (r) => {
    if (r.status() >= 400) bad.push(r.url());
  });
  page.on("pageerror", (e) => bad.push(e.message));
  await open(page);
  expect(bad).toEqual([]);
  expect((await state(page)).time).toBe(0);
  expect(await page.locator(".panel:visible").count()).toBe(0);
  const render = await page.evaluate(() => __P0.render());
  expect(render.meshes).toBe(28);
  expect(render.triangles).toBeGreaterThan(200000);
  await page.screenshot({ path: output + "01-home.png" });
  await page.evaluate(() => __P0.step(50));
  const s50 = await state(page);
  await panels(page);
  await page.getByRole("button", { name: "选择 J2", exact: true }).click();
  const input = page.getByRole("spinbutton", {
    name: "J2 目标角度",
    exact: true,
  });
  await input.fill("10");
  await input.press("Enter");
  const command = await state(page);
  expect(command.q).toEqual(s50.q);
  expect(command.time).toBe(s50.time);
  await page.screenshot({ path: output + "02-target-paused.png" });
  await page.locator("#step-button").click();
  const s51 = await state(page);
  close((s51.q[1] * 180) / Math.PI, 0.216824);
  expect(await page.locator("#runtime-status").textContent()).toBe("已暂停");
  await page.evaluate(() => __P0.step(449));
  const s500 = await state(page);
  close(s500.time, 1);
  close((s500.q[1] * 180) / Math.PI, 10.395651);
  close(s500.xyz[0] * 1000, 597.289, 0.001);
  await page.screenshot({ path: output + "03-response.png" });
  const downloads = [];
  page.on("download", (d) => downloads.push(d));
  await page.locator("#export").click();
  await expect.poll(() => downloads.length).toBe(2);
  for (const d of downloads) await d.saveAs(output + d.suggestedFilename());
  await fs.writeFile(
    output + "baseline-browser.json",
    JSON.stringify(
      { browser: browser.version(), render, s50, s51, s500 },
      null,
      2,
    ),
  );
  await page.locator("#reset-button").click();
  expect((await state(page)).time).toBe(0);
  await expect(page.locator("#export-previous")).toBeEnabled();
  await expect(page.locator("#parameters")).toBeVisible();
});
test("03/06/10/13 selector, strict input, channel, focus and keyboard", async ({
  page,
}) => {
  await open(page);
  const start = await state(page);
  const cam = await page.evaluate(() => __P0.render());
  await page.locator("#choose").click();
  for (const name of [
    "运动学",
    "零空间",
    "动力学",
    "参数辨识",
    "阻抗控制",
    "导纳控制",
  ]) {
    await page
      .locator("#topics")
      .getByRole("button", { name, exact: true })
      .click();
  }
  await expect(page.locator("#experiments")).toContainText("规划中");
  await page.keyboard.press("Escape");
  (await page.evaluate(() => __P0.render().camera)).forEach((v, i) =>
    close(v, cam.camera[i], 1e-12),
  );
  expect((await state(page)).q).toEqual(start.q);
  await expect(page.locator("#choose")).toBeFocused();
  await page.locator("#param").click();
  const unchanged = page.getByRole("spinbutton", {
    name: "J7 目标角度",
    exact: true,
  });
  await unchanged.focus();
  await unchanged.press("Tab");
  expect((await state(page)).target).toEqual(start.target);
  for (const i of [4, 6]) {
    const input = page.getByRole("spinbutton", {
      name: `J${i} 目标角度`,
      exact: true,
    });
    await input.fill("0");
    await input.press("Enter");
    await expect(page.locator("#target-feedback")).toContainText("合法范围");
    expect((await state(page)).target).toEqual(start.target);
  }
  const input = page.getByRole("spinbutton", {
    name: "J2 目标角度",
    exact: true,
  });
  await input.fill("");
  await input.press("Tab");
  expect((await state(page)).target).toEqual(start.target);
  await input.fill("15");
  await input.press("Escape");
  expect((await state(page)).target).toEqual(start.target);
  await page.getByRole("button", { name: "选择 J2", exact: true }).focus();
  await page.keyboard.press("Enter");
  await input.focus();
  await input.fill("10");
  await input.press("Enter");
  close((await state(page)).target[1], Math.PI / 18);
  await page.locator("#signals").click();
  await page.locator("#step-button").click();
  await page.locator("#pin").click();
  await page.getByRole("button", { name: "选择 J3", exact: true }).click();
  await expect(page.locator("#plot-title")).toContainText("J2");
  await page.locator("#pin").click();
  await expect(page.locator("#plot-title")).toContainText("J3");
  await page.locator("#plot").focus();
  await page.keyboard.press("ArrowLeft");
  await expect(page.locator("#cursor-value")).toContainText("指令");
  await page.locator("#show-flange").uncheck();
  await expect(page.locator("#flange-value")).toBeHidden();
  await page.locator("#focus").focus();
  await page.keyboard.press("Enter");
  await expect(page.locator("#parameters")).not.toBeVisible();
  await expect(page.locator("#play-button")).toBeVisible();
  await page.keyboard.press("Escape");
  await expect(page.locator("#parameters")).toBeVisible();
});
test("04/05 scene mesh selection and real ring gestures", async ({ page }) => {
  await open(page);
  const hits = await page.evaluate(() => __P0.project());
  const outcomes = [];
  // Actual canvas ray picks are compared against body-to-joint mapping.
  for (const i of [0, 1, 2, 3, 4, 5, 6]) {
    const body = await page.evaluate((i) => __P0.runtime.joints[i].body, i);
    const options = hits.filter((h) => h.body === body);
    let found = false;
    for (const p of options) {
      await page.mouse.click(p.x, p.y);
      if (
        (await page.locator("#hint").textContent()).includes(`已选 J${i + 1}`)
      ) {
        found = true;
        break;
      }
    }
    outcomes.push({ joint: i + 1, found });
  }
  await fs.writeFile(
    output + "selection-probes.json",
    JSON.stringify(outcomes, null, 2),
  );
  expect(outcomes.filter((o) => o.found).length).toBe(7);
  await page.mouse.click(1000, 750);
  const baseBody = await page.evaluate(() => __P0.runtime.joints[0].body - 1);
  const basePoint = hits.find((h) => h.body === baseBody);
  expect(basePoint).toBeTruthy();
  const preBase = await state(page);
  await page.mouse.click(basePoint.x, basePoint.y);
  expect((await state(page)).target).toEqual(preBase.target);
  await expect(page.locator("#hint")).toContainText("点选连杆");
  // Keyboard alternatives can select all seven, including occluded links.
  await page.locator("#param").click();
  for (let i = 1; i <= 7; i++) {
    await page.getByRole("button", { name: `选择 J${i}`, exact: true }).click();
    await expect(page.locator(`#joint-row-${i - 1}`)).toHaveClass(/active/);
  }
  await page.locator("#param").click();
  await page.evaluate(() => __P0.select(1));
  const points = await page.evaluate(() => __P0.ring());
  const before = await state(page);
  let changed = false;
  for (let k = 0; k < points.length; k++) {
    const p = points[k],
      q = points[(k + 3) % 24];
    await page.mouse.move(p.x, p.y);
    await page.mouse.down();
    await page.mouse.move(q.x, q.y, { steps: 8 });
    const s = await state(page);
    if (Math.abs(s.target[1] - before.target[1]) > 0.001) {
      changed = true;
      await page.keyboard.press("Escape");
      await page.mouse.up();
      break;
    }
    await page.mouse.up();
  }
  expect(changed).toBe(true);
  const cancelled = await state(page);
  expect(cancelled.target).toEqual(before.target);
  expect(cancelled.q).toEqual(before.q);
  expect(cancelled.time).toBe(0);
  // Commit a real ring drag after cancellation.
  const pts = await page.evaluate(() => __P0.ring());
  for (let k = 0; k < pts.length; k++) {
    await page.mouse.move(pts[k].x, pts[k].y);
    await page.mouse.down();
    await page.mouse.move(pts[(k + 2) % 24].x, pts[(k + 2) % 24].y, {
      steps: 6,
    });
    await page.mouse.up();
    if (Math.abs((await state(page)).target[1]) > 0.001) break;
  }
  expect(Math.abs((await state(page)).target[1])).toBeGreaterThan(0.001);
  expect((await state(page)).q).toEqual(before.q);
  const committed = await state(page);
  close(committed.target[1], Math.PI / 6, 1e-6);
  await page.evaluate(() => __P0.target(1, 0));
  const circle = await page.evaluate(() => __P0.ring());
  // Traverse across both atan2 branch boundaries and clamp at each model limit.
  for (const sign of [1, -1]) {
    await page.mouse.move(circle[0].x, circle[0].y);
    await page.mouse.down();
    let last = (await state(page)).target[1];
    for (let k = 1; k <= 24; k++) {
      const p = circle[(((sign * k) % 24) + 24) % 24];
      await page.mouse.move(p.x, p.y, { steps: 2 });
      const now = (await state(page)).target[1];
      expect(Math.abs(now - last)).toBeLessThan(0.28);
      last = now;
    }
    await page.mouse.up();
    const bound = await page.evaluate(
      (sign) =>
        sign > 0 ? __P0.runtime.joints[1].max : __P0.runtime.joints[1].min,
      sign,
    );
    close((await state(page)).target[1], bound, 1e-6);
  }
  await fs.writeFile(
    output + "ring-state.json",
    JSON.stringify(
      { before, cancelled, committed, afterLimits: await state(page) },
      null,
      2,
    ),
  );
});
test("08/09 running, background, reset and window isolation", async ({
  page,
  context,
}) => {
  await open(page);
  await panels(page);
  const beforeCam = await page.evaluate(() => __P0.render().camera);
  const h = page.locator("#parameters .panel-head");
  const r = await h.boundingBox();
  await page.mouse.move(r.x + 60, r.y + 20);
  await page.mouse.down();
  await page.mouse.move(700, 200, { steps: 8 });
  await page.mouse.up();
  (await page.evaluate(() => __P0.render().camera)).forEach((v, i) =>
    close(v, beforeCam[i], 1e-12),
  );
  await h.focus();
  await page.keyboard.press("ArrowLeft");
  await page.keyboard.press("Home");
  await page.locator("#parameters .collapse").click();
  await expect(page.locator("#parameters .panel-body")).toBeHidden();
  await page.locator("#parameters .collapse").click();
  await page.locator("#parameters .close").click();
  await page.locator("#param").click();
  await page.locator("#data-panel .close").click();
  await page.evaluate(() => __P0.step(5));
  await page.locator("#signals").click();
  await expect(page.locator("#record-info")).toContainText("5 步");
  await page.locator("#reset-button").click();
  for (let i = 0; i < 3; i++) {
    await page.locator("#play-button").click();
    await expect(page.locator("#step-button")).toBeDisabled();
    await expect.poll(async () => (await state(page)).tick).toBeGreaterThan(2);
    await page.locator("#play-button").click();
    const paused = await state(page);
    await page.waitForTimeout(100);
    expect((await state(page)).time).toBe(paused.time);
    await page.locator("#play-button").click();
    await page.evaluate(() => window.dispatchEvent(new Event("blur")));
    await expect(page.locator("#runtime-status")).toHaveText("已暂停");
    await page.locator("#reset-button").click();
    expect((await state(page)).tick).toBe(0);
    expect((await state(page)).time).toBe(0);
  }
  (await page.evaluate(() => __P0.render().camera)).forEach((v, i) =>
    close(v, beforeCam[i], 1e-12),
  );
  await page.locator("#play-button").click();
  await page.evaluate(() => {
    Object.defineProperty(document, "hidden", {
      configurable: true,
      get: () => true,
    });
    document.dispatchEvent(new Event("visibilitychange"));
  });
  await expect(page.locator("#runtime-status")).toHaveText("已暂停");
  const background = await state(page);
  await page.evaluate(() => {
    delete document.hidden;
    document.dispatchEvent(new Event("visibilitychange"));
  });
  await page.waitForTimeout(100);
  expect((await state(page)).time).toBe(background.time);
});
for (const [width, height] of [
  [1440, 900],
  [1280, 720],
  [390, 844],
  [360, 800],
])
  test(`02 viewport ${width}x${height}`, async ({ page }) => {
    await page.setViewportSize({ width, height });
    await open(page);
    for (const mode of ["initial", "parameters", "data"]) {
      if (mode === "parameters") await page.locator("#param").click();
      if (mode === "data") await page.locator("#signals").click();
      expect(
        await page.evaluate(
          () =>
            document.documentElement.scrollHeight <= innerHeight &&
            document.documentElement.scrollWidth <= innerWidth,
        ),
      ).toBe(true);
      const b = await page.locator(".transport").boundingBox();
      expect(b.x).toBeGreaterThanOrEqual(0);
      expect(b.y + b.height).toBeLessThanOrEqual(height);
      await page.screenshot({
        path: `${output}${width}-${height}-${mode}.png`,
      });
    }
    if (width < 960) {
      await expect(page.locator("#parameters")).toBeHidden();
      await expect(page.locator("#data-panel")).toBeVisible();
    }
  });
test("12 failure modes resource / WebGL / numerical and recovery", async ({
  browser,
}) => {
  const page = await browser.newPage();
  await page.route("**/fr3-browser.xml", (r) =>
    r.fulfill({ status: 503, body: "unavailable" }),
  );
  await page.goto("/fr3-model.html#joint-control");
  await expect(page.locator("#error-text")).toContainText("503");
  await expect(page.locator("#play-button")).toBeDisabled();
  await page.screenshot({ path: output + "failure-resource.png" });
  await page.unroute("**/fr3-browser.xml");
  await page.locator("#retry").click();
  await expect(page.locator("#play-button")).toBeEnabled({ timeout: 30000 });
  await page.close();
  const gl = await browser.newPage();
  await gl.addInitScript(() => {
    const orig = HTMLCanvasElement.prototype.getContext;
    HTMLCanvasElement.prototype.getContext = function (type, ...args) {
      if (type.includes("webgl")) return null;
      return orig.call(this, type, ...args);
    };
  });
  await gl.goto("/fr3-model.html");
  await expect(gl.locator("#error-text")).toContainText("WebGL");
  await expect(gl.locator("#play-button")).toBeDisabled();
  await gl.screenshot({ path: output + "failure-webgl.png" });
  await gl.close();
  const numeric = await browser.newPage();
  await open(numeric);
  await numeric.evaluate(() => {
    __P0.step(2);
    __P0.runtime.data.qpos[0] = NaN;
    __P0.step(1);
  });
  await expect(numeric.locator("#error-text")).toContainText("非有限");
  expect((await state(numeric)).tick).toBe(2);
  await numeric.locator("#recover").click();
  expect((await state(numeric)).time).toBe(0);
  await expect(numeric.locator("#play-button")).toBeEnabled();
  await numeric.close();
});
test("01 legacy routes remain available", async ({ request }) => {
  for (const route of [
    "/",
    "/parameter-identification.html",
    "/identifiability.html",
    "/fr3-identification.html",
  ])
    expect((await request.get(route)).status()).toBe(200);
});
test("09 resize, offscreen clamp and restore layout preserve physics", async ({
  page,
}) => {
  await open(page);
  await panels(page);
  const before = await state(page);
  const p = page.locator("#parameters"),
    r = await p.boundingBox();
  await page.mouse.move(r.x + r.width - 4, r.y + r.height - 4);
  await page.mouse.down();
  await page.mouse.move(r.x + r.width - 34, r.y + r.height - 70, { steps: 6 });
  await page.mouse.up();
  const shrunk = await p.boundingBox();
  expect(shrunk.width).toBeLessThan(r.width);
  const h = p.locator(".panel-head"),
    head = await h.boundingBox();
  await page.mouse.move(head.x + 60, head.y + 20);
  await page.mouse.down();
  await page.mouse.move(-20, -20, { steps: 6 });
  await page.mouse.up();
  const moved = await h.boundingBox();
  expect(moved.x).toBeGreaterThanOrEqual(0);
  expect(moved.y).toBeGreaterThanOrEqual(80);
  await page.setViewportSize({ width: 1280, height: 720 });
  await page.locator("#view").click();
  await page.locator("#layout-reset").click();
  const restored = await p.boundingBox();
  expect(restored.width).toBe(320);
  expect((await state(page)).q).toEqual(before.q);
  expect((await state(page)).time).toBe(0);
});
test("13 touch emulation and reduced motion retain numeric alternatives", async ({
  browser,
}) => {
  const page = await browser.newPage({
    viewport: { width: 390, height: 844 },
    hasTouch: true,
    isMobile: true,
    reducedMotion: "reduce",
  });
  await open(page);
  const b = await page.locator("#param").boundingBox();
  await page.touchscreen.tap(b.x + b.width / 2, b.y + b.height / 2);
  await expect(page.locator("#parameters")).toBeVisible();
  await page.getByRole("button", { name: "选择 J2", exact: true }).tap();
  const input = page.getByRole("spinbutton", {
    name: "J2 目标角度",
    exact: true,
  });
  await input.fill("10");
  await input.press("Enter");
  close((await state(page)).target[1], Math.PI / 18);
  await page.locator("#step-button").tap();
  expect((await state(page)).tick).toBe(1);
  await page.close();
});
