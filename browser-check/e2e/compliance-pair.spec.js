import {test,expect} from '@playwright/test';
import {mkdir,readFile,writeFile} from 'node:fs/promises';
import {join} from 'node:path';

const dir=join(process.env.P0_EVIDENCE_DIR||'evidence/P4/browser/','pair');
const numeric=JSON.parse(await readFile(new URL('./fixtures/P4.json',import.meta.url),'utf8'));
const button=(p,name)=>p.getByRole('button',{name,exact:true});
const el=(p,id)=>p.locator('#p4-'+id);
const go=(p,key)=>p.evaluate(key=>__platform.navigate(key),key);
const stepTo=(p,k)=>p.evaluate(k=>__platform.advance(k-__platform.runtime.tick),k);
const s=p=>p.evaluate(()=>{
  const {runtime:r,plant,state}=__platform,c=r.comparison;
  return {...state(),tick:r.tick,p:r.pose.p,target:r.target,Rd:r.Rd,reference:r.reference,
    applied:[...plant.data.qfrc_applied],F:r.F,phase:c?.phase,status:c?.status,
    shared:c?.sharedPush,A:c?.A?.rows.length,B:c?.B?.rows.length,partial:c?.partial?.rows.length,
    interruption:c?.interruption};
});
const saved=({tick,p,target,Rd,reference})=>({tick,p,target,Rd,reference});
const clear=v=>[...v.applied,...v.F].every(x=>x===0);
const runPaused=async p=>{await el(p,'run').press('Enter');await button(p,'暂停仿真').press('Enter');};
async function open(p,key='admittance-controllers'){
  await p.goto('/fr3-model.html?test#'+key);
  await p.waitForFunction(()=>!!window.__platform&&!__platform.state().loading);
}
test.beforeAll(()=>mkdir(dir,{recursive:true}));

test('P4 explicit entry, both conditions, independent reaction and event cursor',async({page})=>{
  await open(page,'cartesian-impedance');
  await button(page,'+X 10 N 推一下').press('Enter');await button(page,'暂停仿真').press('Enter');
  await stepTo(page,701);
  const p2=await s(page);
  await el(page,'from-impedance').click();
  await expect(el(page,'free')).toHaveAttribute('aria-pressed','true',{timeout:25000});
  const output={};
  for(const kind of ['free','elastic']){
    await el(page,kind).click();
    await expect(el(page,'result')).toHaveText('');
    await runPaused(page);
    await stepTo(page,3500);
    const mid=await s(page);
    expect(mid.tick).toBe(0);expect(mid.A).toBe(3500);expect(mid.phase).toBe('B');expect(mid.shared).toBe(false);
    await el(page,'early').click();
    await expect(el(page,'readout')).toContainText('B 未采到');
    await expect(el(page,'push-legend')).not.toHaveText('共用推力');
    await stepTo(page,3500);
    await expect(el(page,'push-legend')).toHaveText('共用推力');
    await expect(el(page,'readout')).toContainText('游标 · 力 1.500 s');
    await expect(el(page,'result')).toContainText('2.155');
    await expect(el(page,'result')).toContainText(kind==='elastic'?'未接触 / 反力 0 N':'无平面 / 0 N');
    await expect(el(page,'readout')).toContainText(kind==='elastic'?'反 -3.29 / 合 -3.29 N':'反 0.00 / 合 0.00 N');
    if(kind==='elastic'){
      const physical=await s(page);
      await el(page,'event').selectOption('762');
      await expect(el(page,'readout')).toContainText('B 15.');
      await expect(el(page,'readout')).toContainText('反 -0.83 / 合 9.17 N');
      await el(page,'event').selectOption('1643');
      await expect(el(page,'readout')).toContainText('力 1.643 s');
      await el(page,'release').click();
      expect(saved(await s(page))).toEqual(saved(physical));expect(clear(await s(page))).toBe(true);
    }else{
      await expect(el(page,'plane-legend')).toBeHidden();
      await expect(el(page,'event')).toBeHidden();
    }
    await el(page,'signal').selectOption('x');await expect(el(page,'readout')).toContainText('A 0.000 mm');
    await el(page,'signal').selectOption('actual');await el(page,'release').click();
    const [curve,lens,transport]=await Promise.all([
      page.locator('#curves').boundingBox(),page.locator('.lens').boundingBox(),page.locator('.transport').boundingBox()]);
    expect(curve.y).toBeGreaterThan(lens.y+lens.height);
    expect(curve.y+curve.height).toBeLessThan(transport.y);
    await page.screenshot({path:join(dir,'desktop-'+kind+'.png')});
    const data=await page.evaluate(()=>{
      const {A,B}=__platform.runtime.comparison;
      return {A:A.result,B:B.result,eventsB:B.contact_events,sameInput:A.rows.every((r,i)=>r.contact.push===B.rows[i].contact.push),
        sameInitial:JSON.stringify(A.initial)===JSON.stringify(B.initial)};
    });
    expect(data.sameInput).toBe(true);expect(data.sameInitial).toBe(true);
    for(const group of ['A','B'])for(const key of ['actual_peak_mm','tail_actual_mm','peak_reaction_N'])
      expect(data[group][key]).toBeCloseTo(numeric.runs[kind][group][key],8);
    output[kind]=data;
  }
  await go(page,'cartesian-impedance');
  const restored=await s(page);
  expect(saved(restored)).toEqual(saved(p2));expect(clear(restored)).toBe(true);
  expect(restored.running).toBe(false);expect(restored.canvasCount).toBe(1);
  await writeFile(join(dir,'results.json'),JSON.stringify(output,null,2));
});

test('P4 interrupted B and old experiment resume independently',async({page})=>{
  await open(page,'admittance-contact');
  await page.locator('#p3-contact-run').press('Enter');await button(page,'暂停仿真').press('Enter');await stepTo(page,1510);
  const p3=await s(page);
  await go(page,'admittance-controllers');await el(page,'elastic').click();
  await runPaused(page);await stepTo(page,3500);await stepTo(page,1510);
  const loaded=await s(page);
  expect(loaded.phase).toBe('B');expect(loaded.F[0]).toBeLessThan(0);
  await go(page,'admittance-contact');expect(saved(await s(page))).toEqual(saved(p3));expect(clear(await s(page))).toBe(true);
  await go(page,'admittance-controllers');const restored=await s(page);
  expect(saved(restored)).toEqual(saved(loaded));expect(clear(restored)).toBe(true);
  expect(restored.running).toBe(false);expect(restored.canvasCount).toBe(1);expect(restored.navigationEntries).toBe(1);
  await button(page,'开始仿真').press('Enter');
  await expect.poll(async()=>(await s(page)).tick).toBeGreaterThan(1510);
  await button(page,'暂停仿真').press('Enter');
  const paused=await s(page);
  const next=await page.evaluate(()=>__platform.runtime.rows[1510].contact);
  expect(next.push).toBe(0);expect(next.reaction).toBeLessThan(0);
  await button(page,'撤力 / 停止').click();const stopped=await s(page);
  expect(stopped.status).toBe('aborted');expect(stopped.partial).toBe(paused.tick);expect(stopped.A).toBe(3500);expect(stopped.B).toBeUndefined();
  await expect(el(page,'result')).toContainText('本轮无双组结论');
  await runPaused(page);
  const restarted=await s(page);expect(restarted.phase).toBe('A');expect(restarted.A).toBeUndefined();
  await go(page,'admittance-contact');expect(saved(await s(page))).toEqual(saved(p3));
  await writeFile(join(dir,'interruption.json'),JSON.stringify({loaded,restored,paused,stopped,restarted},null,2));
});

for(const [width,height] of [[390,844],[360,800]])test(`P4 ${width}×${height} touch and one bottom sheet`,async({browser,baseURL})=>{
  const ctx=await browser.newContext({baseURL,viewport:{width,height},deviceScaleFactor:2,isMobile:true,hasTouch:true});
  try{
    const p=await ctx.newPage();await open(p);
    await expect(p.locator('.panel:visible')).toHaveCount(1);await expect(el(p,'run')).toBeInViewport({ratio:1});
    await el(p,'elastic').tap();await p.screenshot({path:join(dir,`mobile-${width}-flow.png`),scale:'css'});
    await el(p,'run').tap();await button(p,'暂停仿真').tap();await stepTo(p,3500);await stepTo(p,3500);
    if(width===390){
      await expect(p.locator('#curves')).toBeHidden();
      // A first event selection must work even before the newly opened plot's first frame.
      await p.evaluate(()=>{
        document.getElementById('data').click();
        const event=document.getElementById('p4-event');
        event.value='762';event.dispatchEvent(new Event('change',{bubbles:true}));
      });
    }else{
      await button(p,'曲线').tap();
      await el(p,'event').selectOption('762');
    }
    await expect(p.locator('.panel:visible')).toHaveCount(1);
    await expect(el(p,'event')).toBeInViewport({ratio:1});await expect(el(p,'plot')).toBeInViewport({ratio:1});
    await expect(p.locator('.p4-legend .p4-a').first()).toHaveText('A 阻抗');
    await expect(p.locator('.p4-legend .p4-b').first()).toHaveText('B 导纳');
    await expect(el(p,'readout')).toContainText('合 9.17 N');
    await el(p,'release').tap();await expect(el(p,'readout')).toContainText('合 -3.29 N');
    await p.screenshot({path:join(dir,`mobile-${width}-curves.png`),scale:'css'});
  }finally{await ctx.close();}
});
