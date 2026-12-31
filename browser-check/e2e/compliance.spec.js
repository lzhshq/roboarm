import { test, expect } from "@playwright/test";
import fs from "node:fs/promises";
const root = process.env.COMPLIANCE_EVIDENCE_DIR || "evidence/柔顺控制/";
async function open(page, mode = "gravity") {
  await page.goto(`/${process.env.COMPLIANCE_ENTRY || "fr3-torque.html"}?test#${mode}`);
  await page.waitForFunction(
    (m) => window.__compliance?.rt.mode === m,
    mode === "gravity" ? "gravity" : "impedance",
  );
}
async function steps(page, n) {
  return page.evaluate((n) => __compliance.step(n), n);
}
test("A01 A06 keyboard, absolute inputs, force pause and download", async ({
  page,
}) => {
  const errors = [];
  page.on("pageerror", (e) => errors.push(e.message));
  await open(page);
  expect(await page.evaluate(() => __compliance.rt.dt)).toBe(0.001);
  expect(await page.evaluate(() => __compliance.render().meshes)).toBe(28);
  await page.locator("#push").click();
  await page.locator("#run").click();
  const tick = await page.evaluate(() => __compliance.rt.tick);
  await page.waitForTimeout(100);
  expect(await page.evaluate(() => __compliance.rt.tick)).toBe(tick);
  await steps(page, 500 - tick);
  expect(
    await page.evaluate(
      () => __compliance.rt.rows.filter((r) => r.F[0] === 10).length,
    ),
  ).toBe(500);
  await steps(page, 1);
  expect(
    await page.evaluate(() =>
      __compliance.rt.rows.at(-1).external.every((v) => v === 0),
    ),
  ).toBe(true);
  await page.locator("#data").click();
  if (!(await page.locator("#export").isVisible()))
    await page.locator("#data").click();
  const downloads = [];
  page.on("download", (d) => downloads.push(d));
  await page.locator("#export").click();
  await expect.poll(() => downloads.length).toBe(2);
  for (const d of downloads)
    await d.saveAs(root + "P0/" + d.suggestedFilename());
  const json = JSON.parse(
    await fs.readFile(root + "P0/RoboArm-gravity-current.json"),
  );
  expect(json.rows.length).toBe(501);
  expect(json.config.model_sha256).toHaveLength(64);
  await page.goto("/fr3-model.html?test#joint-impedance");
  await page.waitForFunction(
    () => window.__compliance?.rt.mode === "impedance",
  );
  const before = await page.evaluate(() => __compliance.state());
  await page.locator("#target").fill("10");
  await page.locator("#target").press("Enter");
  expect(await page.evaluate(() => __compliance.rt.target[1])).toBeCloseTo(
    Math.PI / 18,
    12,
  );
  expect((await page.evaluate(() => __compliance.state())).q).toEqual(before.q);
  await page.locator("#target").fill("999");
  await page.locator("#target").press("Enter");
  expect(await page.locator("#hint").textContent()).toContain("无效");
  await page.locator("#stiffness").fill("241");
  await page.locator("#stiffness").press("Enter");
  expect(await page.evaluate(() => __compliance.rt.K[1])).toBe(120);
  await page.locator("#target").fill("22");
  await page.locator("#target").press("Escape");
  expect(await page.locator("#target").inputValue()).toBe("10");
  expect(errors).toEqual([]);
});
test("A07 real pointer drag and cancellation paths", async ({ page }) => {
  await open(page);
  await page.locator("#close-param").click();
  const targets = await page.evaluate(() => __compliance.pointerTargets());
  let found = null;
  for (const t of targets.filter(
    (t) => t.body > 2 && t.x > 150 && t.x < 1100 && t.y > 160 && t.y < 700,
  )) {
    await page.mouse.move(t.x, t.y);
    await page.mouse.down();
    await page.mouse.move(t.x + 55, t.y - 40, { steps: 5 });
    if (await page.evaluate(() => __compliance.gesture()?.active)) {
      found = t;
      break;
    }
    await page.mouse.up();
  }
  expect(found).not.toBeNull();
  expect(await page.evaluate(() => __compliance.rt.force)).toBeNull();
  await page.screenshot({ path: root + "P0/drag-preview.png" });
  await page.mouse.up();
  await page.locator("#run").click();
  await page.mouse.move(found.x, found.y);
  await page.mouse.down();
  await page.mouse.move(found.x + 80, found.y - 50, { steps: 6 });
  expect(await page.evaluate(() => __compliance.gesture()?.active)).toBe(true);
  await page.waitForTimeout(150);
  await page.screenshot({ path: root + "P0/drag-active.png" });
  await page.keyboard.press("Escape");
  await page.mouse.up();
  expect(await page.evaluate(() => __compliance.rt.force)).toBeNull();
  await steps(page, 1);
  expect(
    await page.evaluate(() =>
      __compliance.rt.rows.at(-1).external.every((v) => v === 0),
    ),
  ).toBe(true);
  for (const event of ["pointercancel", "lostpointercapture"]) {
    await page.evaluate((event) => {
      __compliance.rt.force = {
        body: 5,
        local: [0.02, 0.03, 0.04],
        F: [10, 0, 0],
      };
      document
        .querySelector("#viewport canvas")
        .dispatchEvent(new Event(event));
    }, event);
    expect(await page.evaluate(() => __compliance.rt.force)).toBeNull();
  }
  await page.evaluate(() => {
    __compliance.setRunning(true);
    window.dispatchEvent(new Event("blur"));
  });
  const tick = await page.evaluate(() => __compliance.rt.tick);
  await page.waitForTimeout(100);
  expect(await page.evaluate(() => __compliance.rt.tick)).toBe(tick);
  await fs.writeFile(
    root + "P0/drag-record.json",
    JSON.stringify(await page.evaluate(() => __compliance.rt.exportData())),
  );
  await fs.writeFile(
    root + "P0/gesture-evidence.json",
    JSON.stringify(
      await page.evaluate(() => ({
        dragRows: __compliance.rt.rows.filter((r) => r.source === "drag")
          .length,
        lastExternal: __compliance.rt.rows.at(-1).external,
      })),
      null,
      2,
    ),
  );
});
test("B04 A/B exact timing, comparison stop, configuration restore", async ({
  page,
}) => {
  await open(page, "joint-impedance");
  await page.locator("#stiffness").fill("135");
  await page.locator("#stiffness").press("Enter");
  await page.evaluate(() => {
    __compliance.startCompare();
    __compliance.setRunning(false);
  });
  await steps(page, 7000);
  const pair = await page.evaluate(() => __compliance.rt.pair);
  expect(pair.complete).toBe(true);
  expect(pair.A.rows).toHaveLength(3500);
  expect(pair.B.rows).toHaveLength(3500);
  for (const d of [pair.A, pair.B]) {
    expect(d.rows.filter((r) => r.external[1] === 8)).toHaveLength(1000);
    expect(d.rows[499].external[1]).toBe(0);
    expect(d.rows[500].external[1]).toBe(8);
    expect(d.rows[1499].external[1]).toBe(8);
    expect(d.rows[1500].external[1]).toBe(0);
  }
  expect(pair.A.rows[0].checkpoint).toEqual(pair.B.rows[0].checkpoint);
  expect(pair.B.result.peak_rad).toBeLessThan(pair.A.result.peak_rad / 2);
  await fs.writeFile(root + "P1/ab-record.json", JSON.stringify(pair));
  await page.screenshot({ path: root + "P1/ab-tested.png" });
  await page.locator("#exit-compare").click();
  expect(await page.evaluate(() => __compliance.rt.K[1])).toBe(135);
  await page.evaluate(() => {
    __compliance.startCompare();
    __compliance.setRunning(false);
  });
  await steps(page, 3600);
  await page.locator("#release").click();
  expect(await page.evaluate(() => __compliance.rt.pair.complete)).toBe(false);
  expect(await page.evaluate(() => __compliance.rt.pair.B)).toBeUndefined();
});
test("A09 faults retain valid frame, resource failure recovery text", async ({
  page,
}) => {
  await open(page);
  await steps(page, 10);
  await page.evaluate(() => (__compliance.rt.alpha = NaN));
  await steps(page, 1);
  expect(await page.locator("#hint").textContent()).toContain("故障");
  expect(await page.evaluate(() => __compliance.rt.tick)).toBe(10);
  expect(await page.evaluate(() => __compliance.rt.force)).toBeNull();
  await page.screenshot({ path: root + "P0/fault.png" });
  await page.evaluate(() => (__compliance.rt.alpha = 1));
  await page.locator("#reset").click();
  await page.evaluate(() => (__compliance.rt.plant.data.qpos[0] = 100));
  await steps(page, 1);
  expect(await page.evaluate(() => __compliance.rt.ended)).toBe("fault");
  await page.route("**/fr3-torque.xml", (r) =>
    r.fulfill({ status: 503, body: "unavailable" }),
  );
  await page.reload();
  await expect(page.locator("#hint")).toContainText("加载失败");
});
for (const [w, h] of [
  [1440, 900],
  [1280, 720],
  [390, 844],
  [360, 800],
])
  test(`layout ${w}x${h}, touch simulation and reduced motion`, async ({
    page,
  }) => {
    await page.setViewportSize({ width: w, height: h });
    await page.emulateMedia({ reducedMotion: "reduce" });
    await open(page, "joint-impedance");
    await page.screenshot({ path: root + `P1/${w}-${h}-parameters.png` });
    await page.locator("#data").click();
    if (w < 960) expect(await page.locator(".params").isVisible()).toBe(false);
    await steps(page, 100);
    await page.screenshot({ path: root + `P1/${w}-${h}-data.png` });
    await page.locator("#focus").click();
    expect(await page.locator(".data-panel").isVisible()).toBe(false);
    await page.locator("#focus").click();
    await page.locator("#reset-view").click();
    await page.locator("#run").focus();
    await page.keyboard.press("Enter");
    await page.keyboard.press("Enter");
    expect(await page.evaluate(() => __compliance.rt.force)).toBeNull();
    expect(
      await page.evaluate(
        () => document.documentElement.scrollWidth <= innerWidth,
      ),
    ).toBe(true);
  });
test("selector switches isolate models and persist previous torque record", async ({
  page,
}) => {
  await open(page);
  await steps(page, 20);
  await page.locator("#choose").click();
  expect(await page.locator("#topics button").count()).toBe(6);
  await page.locator("#topics button").filter({ hasText: "阻抗控制" }).click();
  await page
    .locator("#experiments button")
    .filter({ hasText: "关节阻抗" })
    .click();
  await page.waitForFunction(
    () => window.__compliance?.rt.mode === "impedance",
  );
  expect(await page.evaluate(() => __compliance.rt.tick)).toBe(0);
  expect(await page.evaluate(() => __compliance.rt.archived?.rows.length)).toBe(
    20,
  );
  await page.locator("#choose").click();
  await page.locator("#topics button").filter({ hasText: "运动学" }).click();
  await page
    .locator("#experiments button")
    .filter({ hasText: "关节操控" })
    .click();
  await page.waitForFunction(() => window.__P0);
  expect(await page.evaluate(() => __P0.runtime.dt)).toBe(0.002);
});
test("touch pointer simulation cancels before second finger and visibility pause", async ({
  page,
}) => {
  await open(page);
  await page.locator("#close-param").click();
  const targets = await page.evaluate(() => __compliance.pointerTargets());
  const t = targets.find(
    (t) => t.body > 2 && t.x > 180 && t.x < 1050 && t.y > 180 && t.y < 650,
  );
  expect(t).toBeDefined();
  const c = await page.context().newCDPSession(page);
  await c.send("Emulation.setTouchEmulationEnabled", {
    enabled: true,
    maxTouchPoints: 2,
  });
  await c.send("Input.dispatchTouchEvent", {
    type: "touchStart",
    touchPoints: [{ x: t.x, y: t.y, id: 1 }],
  });
  await c.send("Input.dispatchTouchEvent", {
    type: "touchMove",
    touchPoints: [{ x: t.x + 60, y: t.y - 40, id: 1 }],
  });
  expect(await page.evaluate(() => __compliance.gesture()?.active)).toBe(true);
  await c.send("Input.dispatchTouchEvent", {
    type: "touchStart",
    touchPoints: [
      { x: t.x + 60, y: t.y - 40, id: 1 },
      { x: t.x + 110, y: t.y + 10, id: 2 },
    ],
  });
  expect(await page.evaluate(() => __compliance.gesture())).toBeNull();
  await c.send("Input.dispatchTouchEvent", {
    type: "touchCancel",
    touchPoints: [],
  });
  expect(await page.evaluate(() => __compliance.rt.force)).toBeNull();
  await page.evaluate(() => {
    __compliance.setRunning(true);
    Object.defineProperty(document, "hidden", {
      value: true,
      configurable: true,
    });
    document.dispatchEvent(new Event("visibilitychange"));
  });
  const tick = await page.evaluate(() => __compliance.rt.tick);
  await page.waitForTimeout(100);
  expect(await page.evaluate(() => __compliance.rt.tick)).toBe(tick);
  await fs.writeFile(
    root + "P0/touch-simulation.json",
    JSON.stringify(
      {
        method:
          "Chrome DevTools touch emulation; document.hidden event injection",
        secondFingerClears: true,
        hiddenPauses: true,
        realDevice: false,
      },
      null,
      2,
    ),
  );
});
test("target axis ring and seven-axis gain application preserve actual state", async ({
  page,
}) => {
  await open(page, "joint-impedance");
  await page.locator("#close-param").click();
  await page.locator("#target-tool").click();
  await page.waitForTimeout(100);
  const before = await page.evaluate(() => __compliance.state());
  const points = await page.evaluate(() => __compliance.targetHandlePoints());
  let changed = false;
  for (const t of points) {
    await page.mouse.move(t.x, t.y);
    await page.mouse.down();
    await page.mouse.move(t.x + 18, t.y - 18, { steps: 5 });
    await page.mouse.up();
    changed = await page.evaluate(
      (v) => Math.abs(__compliance.rt.target[1] - v) > 1e-5,
      before.target[1],
    );
    if (changed) break;
  }
  expect(changed).toBe(true);
  const after = await page.evaluate(() => __compliance.state());
  expect(after.q).toEqual(before.q);
  expect(after.time).toBe(0);
  expect(after.external.every((v) => v === 0)).toBe(true);
  await page.locator("#param").click();
  await page.locator("#stiffness").fill("135");
  await page.locator("#stiffness").press("Enter");
  const targets = await page.evaluate(() => __compliance.rt.target);
  await page.locator("#apply-all").click();
  expect(
    await page.evaluate(() => __compliance.rt.K.every((v) => v === 135)),
  ).toBe(true);
  expect(await page.evaluate(() => __compliance.rt.target)).toEqual(targets);
  await page.locator("#joint").selectOption("6");
  expect(await page.evaluate(() => __compliance.rt.target)).toEqual(targets);
  await page.screenshot({ path: root + "P1/target-ring.png" });
});
