import {test,expect} from '@playwright/test';
import {mkdir,readFile,writeFile} from 'node:fs/promises';
import {join} from 'node:path';
import {gzipSync} from 'node:zlib';

const dir=join(process.env.P0_EVIDENCE_DIR||'evidence/P3.2/browser/','admittance-compare');
const out=n=>join(dir,n);
const numeric=JSON.parse(await readFile(new URL('./fixtures/P3.2.json',import.meta.url),'utf8'));
test.beforeAll(()=>mkdir(dir,{recursive:true}));
const action=(page,name)=>page.getByRole('button',{name,exact:true});
const resume=page=>action(page,'开始仿真');
const pause=page=>action(page,'暂停仿真');
const start=page=>action(page,'运行 A/B');
const state=page=>page.evaluate(()=>{
  const {runtime:r,plant,state}=__platform,c=r.comparison;
  return {tick:r.tick,run:r.run,ref:r.reference,p:r.pose.p,R:r.pose.R,Rd:r.Rd,
    F:r.F,applied:[...plant.data.qfrc_applied],axis:r.axis,preset:r.preset,
    phase:c?.phase,status:c?.status,shared:c?.sharedInput,A:c?.A?.rows.length,B:c?.B?.rows.length,
    partial:c?.partial?.rows.length,interruption:c?.interruption, ...state()};
});
const go=(page,key)=>page.evaluate(key=>__platform.navigate(key),key);
const ticks=(page,n)=>page.evaluate(n=>__platform.advance(n),n);
const advanceTo=(page,k)=>page.evaluate(k=>__platform.advance(k-__platform.runtime.tick),k);
const frozen=s=>({tick:s.tick,ref:s.ref,p:s.p,Rd:s.Rd});
const cleared=s=>[...s.F,...s.applied].every(v=>v===0);
async function open(page,key='admittance-compare'){
  await page.goto('/fr3-model.html?test#'+key);
  await page.waitForFunction(()=>!!window.__platform&&!__platform.state().loading);
}

test('two same-force pairs, shared ticks, peaks, units and selectable traces',async({page})=>{
  await open(page,'admittance');
  await action(page,'虚拟质量与阻尼').click();
  await expect(start(page)).toBeEnabled({timeout:25000});
  await expect(page.locator('#p3-ab-signal')).toHaveValue('actual');
  await expect(page.locator('#p3-ab-mass')).toHaveAttribute('aria-pressed','true');
  const groups={};
  for(const kind of ['mass','damping']){
    await page.locator('#p3-ab-'+kind).click();
    await expect(page.locator('#p3-ab-question')).toContainText(kind==='mass'?'加大虚拟质量':'加大阻尼');
    await expect(page.locator('#p3-ab-config')).toContainText(kind==='mass'?'B 4 kg · 60 N·s/m':'B 2 kg · 100 N·s/m');
    await expect(page.locator('#p3-ab-result')).toHaveText('');
    await start(page).press('Enter');await pause(page).press('Enter');
    const camera=(await state(page)).camera;
    await advanceTo(page,3500);
    const atB=await state(page);
    expect(atB.phase).toBe('B');expect(atB.tick).toBe(0);expect(atB.ref).toEqual({x:0,v:0});
    expect(atB.A).toBe(3500);
    for(const key of ['position','target'])
      camera[key].forEach((v,i)=>expect(atB.camera[key][i]).toBeCloseTo(v,10));
    await action(page,'受力 100 ms').click();
    const read=page.locator('#p3-ab-readout'), result=page.locator('#p3-ab-result');
    await expect(read).toContainText('0.600 s · 实测 X · A 1.333 mm / B 未采到');
    await expect(page.locator('#p3-ab-force-legend')).not.toHaveText('共用仿真外力');
    await expect(result).toHaveText('');
    await expect(start(page)).toBeDisabled();
    await expect(page.locator('#p3-ab-damping')).toBeDisabled();
    await advanceTo(page,3500);
    await expect(page.locator('#p3-ab-phase')).toHaveText('A/B 完成');
    await expect(page.locator('#p3-ab-force-legend')).toHaveText('共用仿真外力');
    await expect(read).toContainText(kind==='mass'?'0.600 s · 实测 X · A 1.333 mm / B 1.055 mm':'0.600 s · 实测 X · A 1.333 mm / B 1.142 mm');
    await expect(result).toContainText(kind==='mass'?'25.688':'23.526');
    await expect(result).toContainText(kind==='mass'?'28.871':'6.672');
    await expect(result.getByRole('row').filter({hasText:'实测峰值'})).toContainText(kind==='mass'?'1.150 s':'1.504 s');
    await page.screenshot({path:out('desktop-'+kind+'.png')});
    await page.locator('#p3-ab-signal').selectOption('x');
    await expect(read).toContainText('0.600 s · 参考 X · A 10.092 mm');
    await action(page,'撤力边界').click();
    await expect(read).toContainText('1.500 s · 参考 X · A 24.997 mm');
    await page.locator('#p3-ab-plot').press('ArrowRight');
    await expect(read).toContainText('1.501 s');
    await page.locator('#p3-ab-signal').selectOption('error');
    await action(page,'实验末段').click();
    await expect(read).toContainText('末 200 ms 均值 · 跟踪误差 X · A -3.809 mm');
    await page.locator('#p3-ab-signal').selectOption('actual');
    const c=await page.evaluate(()=>__platform.runtime.comparison);
    expect(c.A.initial).toEqual(c.B.initial);
    expect(c.A.settings).toEqual(c.B.settings);
    expect(c.A.rows.map(r=>r.F)).toEqual(c.B.rows.map(r=>r.F));
    for(const group of ['A','B']){
      const {samples,result,rows}=c[group];
      expect(rows).toHaveLength(3500);
      for(const k of ['referencePeak','actualPeak'])
        expect(Math.abs(samples[k].mm-numeric.results[kind][group][k].mm)).toBeLessThan(.0005);
      expect(result.saturated_steps).toBe(0);
      await writeFile(out(kind+'-'+group+'.json.gz'),gzipSync(JSON.stringify(c[group])));
    }
    groups[kind]={A:c.A.samples,B:c.B.samples};
  }
  await page.locator('#p3-ab-mass').click();
  await expect(page.locator('#p3-ab-question')).toContainText('加大虚拟质量');
  await expect(page.locator('#p3-ab-result')).toHaveText('');
  await writeFile(out('presets.json'),JSON.stringify(groups,null,2));
});

test('B pause, tab-local progress, interruption and clean restart',async({page})=>{
  await open(page,'admittance');
  const p31=action(page,'沿 X 推 1 秒 · 10 N');
  await p31.press('Enter');await pause(page).press('Enter');await advanceTo(page,750);
  const singleStep=()=>action(page,'单步').press('Enter');
  await singleStep();
  const original=await state(page);
  await action(page,'虚拟质量与阻尼').click();
  await expect(start(page)).toBeEnabled({timeout:25000});
  await start(page).press('Enter');await pause(page).press('Enter');
  const a=await state(page);
  await ticks(page,3500-a.tick+780);
  const loaded=await state(page);
  expect(loaded.phase).toBe('B');expect(loaded.tick).toBe(780);expect(loaded.F).toEqual([10,0,0]);
  await singleStep();const paused=await state(page);
  expect(paused.tick).toBe(781);expect(cleared(paused)).toBe(true);
  await action(page,'外力输入').click();
  await expect(p31).toBeVisible();
  expect(frozen(await state(page))).toEqual(frozen(original));
  await go(page,'cartesian-impedance');await page.waitForFunction(()=>!__platform.state().loading);
  await action(page,'+X 10 N 推一下').press('Enter');await pause(page).press('Enter');
  await advanceTo(page,701);
  const p2=await state(page);
  await go(page,'admittance-compare');
  const restored=await state(page);
  expect(frozen(restored)).toEqual(frozen(paused));expect(restored.running).toBe(false);
  expect(restored.phase).toBe('B');expect(cleared(restored)).toBe(true);
  await resume(page).click();
  await expect.poll(async()=>(await state(page)).tick).toBeGreaterThan(781);
  await expect.poll(async()=>(await state(page)).F[0]).toBe(10);
  await pause(page).click();const stoppedClock=await state(page);
  expect(cleared(stoppedClock)).toBe(true);expect(stoppedClock.ref.x).not.toBe(0);
  await action(page,'撤力 / 停止').click();
  const stopped=await state(page);
  expect(stopped.status).toBe('aborted');expect(stopped.A).toBe(3500);expect(stopped.B).toBeUndefined();
  expect(stopped.partial).toBe(stoppedClock.tick);expect(stopped.interruption.phase).toBe('B');
  await expect(page.locator('#p3-ab-result')).toContainText('本轮无双组结论');
  await expect(page.locator('#p3-ab-result table')).toHaveCount(0);
  await expect(page.locator('#p3-ab-force-legend')).not.toHaveText('共用仿真外力');
  await page.screenshot({path:out('desktop-aborted.png')});
  const partial=await page.evaluate(()=>__platform.runtime.comparison.partial);
  await writeFile(out('stopped-B.json.gz'),gzipSync(JSON.stringify(partial)));
  await start(page).press('Enter');await pause(page).press('Enter');
  const restart=await state(page);expect(restart.phase).toBe('A');expect(restart.A).toBeUndefined();expect(restart.B).toBeUndefined();
  expect(restart.navigationEntries).toBe(1);expect(restart.canvasCount).toBe(1);
  await go(page,'cartesian-impedance');const p2Return=await state(page);
  expect(frozen(p2Return)).toEqual(frozen(p2));expect(cleared(p2Return)).toBe(true);
  await go(page,'admittance');expect(frozen(await state(page))).toEqual(frozen(original));
  await writeFile(out('switch-and-stop.json'),JSON.stringify({original,loaded,paused,restored,stopped,restart,p2,p2Return},null,2));
});

for(const [width,height] of [[390,844],[360,800]])test(`comparison ${width}×${height} one sheet and touch controls`,async({browser,baseURL})=>{
  const ctx=await browser.newContext({baseURL,viewport:{width,height},deviceScaleFactor:2,isMobile:true,hasTouch:true});
  try{
    const page=await ctx.newPage();await open(page);
    await expect(page.locator('.panel:visible')).toHaveCount(1);
    await expect(start(page)).toBeInViewport({ratio:1});
    await expect(page.locator('#p3-ab-damping')).toBeInViewport({ratio:1});
    await expect(action(page,'撤力 / 停止')).toBeInViewport({ratio:1});
    await page.locator('#p3-ab-damping').tap();
    await expect(page.locator('#p3-ab-question')).toContainText('加大阻尼');
    await expect(page.locator('#p3-ab-config')).toContainText('B 2 kg · 100 N·s/m');
    await expect(start(page)).toBeInViewport({ratio:1});
    await page.screenshot({path:out(`mobile-${width}-flow.png`),scale:'css'});
    await start(page).tap();await pause(page).tap();await advanceTo(page,3500);await advanceTo(page,3500);
    await action(page,'曲线').tap();
    await expect(page.locator('.panel:visible')).toHaveCount(1);
    await expect(page.locator('#p3-ab-plot')).toBeInViewport({ratio:1});
    await expect(action(page,'受力 100 ms')).toBeInViewport({ratio:1});
    await expect(page.locator('#p3-ab-readout')).toContainText('0.600 s');
    await expect(page.locator('#p3-ab-readout')).toContainText('B 1.142 mm');
    await expect(page.locator('#p3-ab-result').getByRole('row').filter({hasText:'实测峰值'})).toContainText('1.504 s');
    await page.screenshot({path:out(`mobile-${width}-curves.png`),scale:'css'});
    await action(page,'撤力边界').tap();
    await expect(page.locator('#p3-ab-readout')).toContainText('1.500 s');
    await action(page,'流程').tap();
    await page.locator('#p3-ab-mass').tap();
    await expect(page.locator('#p3-ab-question')).toContainText('加大虚拟质量');
    await expect(page.locator('#p3-ab-config')).toContainText('B 4 kg · 60 N·s/m');
    await action(page,'曲线').tap();
    await expect(page.locator('#p3-ab-result')).toHaveText('');
  }finally{await ctx.close();}
});
