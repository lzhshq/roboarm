import { test, expect } from '@playwright/test';
import { mkdir, readFile, writeFile } from 'node:fs/promises';
import { join } from 'node:path';

const out = process.env.UNIFIED_CONTROL_EVIDENCE_DIR ?? 'evidence/前端统一/regression/controls';
async function open(page, key) {
  await page.goto('/fr3-model.html?test#'+key);
  await page.waitForFunction(() => !!window.__compliance);
  await mkdir(out, {recursive:true});
}
async function snapshot(page) {
  return page.evaluate(() => __compliance.state());
}
async function downloads(page, selector) {
  const files = [];
  const onDownload = d => files.push(d);
  page.on('download', onDownload);
  try {
    await page.locator(selector).click();
    await expect.poll(() => files.length).toBe(2);
    for (const d of files) await d.saveAs(join(out,d.suggestedFilename()));
    return JSON.parse(await readFile(join(out,files.find(d => d.suggestedFilename().endsWith('.json')).suggestedFilename()),'utf8'));
  } finally {
    page.off('download',onDownload);
  }
}

test('joint 2 ms: pick J1, drag target ring, step, run, export and reset', async ({page}) => {
  await open(page,'joint-control');
  await page.locator('#joint').selectOption('1');
  await page.locator('#force').click();
  await page.mouse.click(642,523);
  await expect(page.locator('#joint')).toHaveValue('0');
  await page.locator('#target-tool').click();
  const before = await snapshot(page);
  const points = await page.evaluate(() => __compliance.targetHandlePoints());
  let targetPoint;
  for (const p of points) {
    await page.mouse.move(p.x,p.y);
    await page.mouse.down();
    await page.mouse.move(p.x+18,p.y-18,{steps:5});
    await page.mouse.up();
    if (Math.abs((await snapshot(page)).target[0]-before.target[0])>1e-4) {
      targetPoint = p;
      break;
    }
  }
  expect(targetPoint).toBeDefined();
  const dragged = await snapshot(page);
  expect(dragged.q).toEqual(before.q);
  expect(dragged.time).toBe(0);
  await page.screenshot({path:join(out,'joint-target-ring.png')});
  await page.locator('#step').click();
  const single = await snapshot(page);
  expect(single.time).toBeCloseTo(0.002,12);
  await page.locator('#run').click();
  await expect.poll(async () => (await snapshot(page)).time).toBeGreaterThan(0.2);
  await page.locator('#run').click();
  const paused = await snapshot(page);
  if (!(await page.locator('#export').isVisible())) await page.locator('#data').click();
  const record = await downloads(page,'#export');
  expect(record.rows.length).toBe(paused.tick);
  await page.locator('#reset').click();
  const reset = await snapshot(page);
  expect(reset.time).toBe(0);
  expect(reset.q).toEqual(before.q);
  await writeFile(join(out,'joint-interaction.json'),JSON.stringify({targetPoint,before,dragged,single,paused,reset},null,2));
});

test('gravity: live flange and link drag, release, pointercancel and cross-experiment cleanup', async ({page}) => {
  await open(page,'gravity');
  if (!(await page.locator('#signal').isVisible())) await page.locator('#data').click();
  await page.locator('#signal').selectOption('F');
  const current = () => page.evaluate(() => {
    const rt=__compliance.rt;
    return {tick:rt.tick,force:!!rt.force, row:rt.rows.at(-1)};
  });
  const zero = async () => {
    await expect.poll(async () => {
      const s=await current();
      return !s.force && s.row?.F.every(v=>v===0) && s.row?.external.every(v=>v===0);
    }).toBe(true);
  };
  async function hold(x,y) {
    await page.mouse.move(x,y);
    await page.mouse.down();
    await page.mouse.move(x+58,y-32,{steps:8});
    await expect.poll(async () => (await current()).row?.F.some(v=>Math.abs(v)>0.1)).toBe(true);
    return (await current()).row;
  }

  await page.locator('#run').click();
  const flange = await hold(966,365);
  await page.screenshot({path:join(out,'gravity-flange-drag.png')});
  expect(await page.locator('#joint').inputValue()).toBe('6');
  await page.mouse.up();
  await zero();
  const released = await current();
  await page.locator('#run').click();
  const record = await downloads(page,'#export');
  expect(record.config.friction_rule).toBe('fr3-stribeck-v1');
  expect(record.rows.some(r => r.F.some(v=>Math.abs(v)>0.1))).toBe(true);

  await page.locator('#reset').click();
  await page.locator('#run').click();
  const link = await hold(639,483);
  expect(await page.locator('#joint').inputValue()).toBe('0');
  await page.locator('#viewport canvas').dispatchEvent('pointercancel',{pointerId:1,pointerType:'mouse'});
  await page.mouse.up();
  await zero();
  const cancelled = await current();

  await page.locator('#reset').click();
  await page.locator('#run').click();
  const beforeSwitch = await hold(966,365);
  await page.evaluate(() => __platform.navigate('joint-impedance'));
  await page.mouse.up();
  await page.evaluate(() => __platform.navigate('gravity'));
  expect(await page.evaluate(() => __platform.state().running)).toBe(false);
  await page.locator('#step').click();
  await zero();
  const returned = await current();
  await writeFile(join(out,'gravity-interaction.json'),JSON.stringify({flange,released,link,cancelled,beforeSwitch,returned},null,2));
});

test('viewport zoom keeps a single visible sheet on a narrow screen', async ({page}) => {
  await page.setViewportSize({width:390,height:844});
  await open(page,'id-fourier');
  const bounds = await page.locator('#id-friction-next').boundingBox();
  expect(bounds?.height).toBeGreaterThanOrEqual(38);
  const bottom = await page.locator('footer').boundingBox();
  expect(bounds.y+bounds.height).toBeLessThan(bottom.y);
  await page.locator('#id-friction-next').click();
  await expect(page.locator('body')).toHaveAttribute('data-experiment','id-friction');
  for (const id of ['#id-finish-axis','#id-finish-all','#id-two-next']) {
    const action = await page.locator(id).boundingBox();
    const flow = await page.locator('#flow').boundingBox();
    expect(action.y+action.height).toBeLessThan(flow.y+flow.height);
  }
  await page.locator('#data').press('Enter');
  await expect(page.locator('.panel:visible')).toHaveCount(1);
  await expect(page.getByRole('img',{name:/摩擦特性/})).toBeVisible();
  await expect(page.locator('#id-data .id-legend')).toContainText('配对均值');
  await page.screenshot({path:join(out,'narrow-friction-curve.png')});
  await page.mouse.move(180,240);
  const camera = () => page.evaluate(() => __platform.state().camera);
  const before = await camera();
  await page.mouse.wheel(0,-150);
  const distance = async () => {
    const {position,target} = await camera();
    return Math.max(...position.map((v,i)=>Math.abs(v-before.position[i])),
      ...target.map((v,i)=>Math.abs(v-before.target[i])));
  };
  await expect.poll(distance).toBeGreaterThan(0.01);
  await page.locator('#reset-view').click();
  await expect.poll(distance).toBeLessThan(1e-10);
  await page.screenshot({path:join(out,'narrow-zoom-reset.png')});
});

test('units and legends belong to the visible chart throughout switching', async ({page}) => {
  await open(page,'id-fourier');
  const findings = [];
  const idPanel = page.locator('#id-data');
  const controlPanel = page.locator('#compliance-data');
  const unit = idPanel.locator('.id-unit');
  const legend = idPanel.locator('.id-legend');
  async function read(label, expectedUnit, expectedLegend) {
    await expect(unit).toBeVisible();
    await expect(unit).toHaveText(expectedUnit);
    await expect(legend).toContainText(expectedLegend);
    findings.push({label,unit:await unit.textContent(),legend:await legend.innerText()});
  }
  for (const [signal, symbol] of [['角度','rad'], ['速度','rad/s'], ['加速度','rad/s²'], ['力矩','N·m']]) {
    await idPanel.getByRole('button',{name:signal,exact:true}).click();
    await read(signal,symbol,signal==='力矩'?'电机力矩':/仿真值.*参考/s);
    if (signal === '角度') await expect(legend).toContainText('参考 0.000');
    if (signal === '力矩') await expect(legend).not.toContainText('参考');
    await expect(controlPanel.locator('.id-unit')).toHaveText('°');
  }
  await page.locator('#id-friction-next').click();
  await expect(page.locator('body')).toHaveAttribute('data-experiment','id-friction');
  await read('摩擦','N·m','配对均值');
  await idPanel.getByRole('button',{name:'残差',exact:true}).click();
  await read('摩擦残差','N·m','均值 − 拟合');

  await page.evaluate(() => __platform.navigate('joint-impedance'));
  await expect(controlPanel.locator('.id-unit')).toBeVisible();
  await expect(controlPanel.locator('.id-unit')).toHaveText('°');
  await expect(controlPanel.locator('.id-legend')).toContainText('目标');
  const stray = await controlPanel.evaluate(node => [...node.childNodes].filter(el=>el.nodeType===3 && el.textContent.trim()==='>').length);
  expect(stray).toBe(0);
  await page.evaluate(() => __platform.navigate('id-fit'));
  await expect(page.locator('#id-to-capture')).toBeVisible();
  await page.locator('#id-to-capture').click();
  await expect(page.locator('body')).toHaveAttribute('data-experiment','id-fourier');
  await read('返回保留力矩','N·m','电机力矩');
  await idPanel.getByRole('button',{name:'角度',exact:true}).click();
  await read('返回切换角度','rad','参考 0.000');
  await page.screenshot({path:join(out,'fourier-units.png')});
  await writeFile(join(out,'chart-labels.json'),JSON.stringify(findings,null,2));
});
