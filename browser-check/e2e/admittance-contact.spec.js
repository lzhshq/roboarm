import {test,expect} from '@playwright/test';
import {mkdir,readFile,writeFile} from 'node:fs/promises';
import {join} from 'node:path';
import {gzipSync} from 'node:zlib';

const dir=join(process.env.P0_EVIDENCE_DIR||'evidence/P3.3/browser/','contact');
const numeric=JSON.parse(await readFile(new URL('./fixtures/P3.3.json',import.meta.url),'utf8'));
const button=(p,name)=>p.getByRole('button',{name,exact:true});
const el=(p,id)=>p.locator('#p3-contact-'+id);
const seek=(p,k)=>p.evaluate(k=>__platform.advance(k-__platform.runtime.tick),k);
const go=(p,key)=>p.evaluate(key=>__platform.navigate(key),key);
const state=p=>p.evaluate(()=>{
  const {runtime:r,plant,state}=__platform;
  return {...state(),tick:r.tick,phase:r.ended,events:r.episode,result:r.result,p:r.pose.p,Rd:r.Rd,
    q:[...plant.data.qpos],v:[...plant.data.qvel],ref:r.reference,surface:r.surface,
    force:r.F,applied:[...plant.data.qfrc_applied],contact:r.appliedContact,rows:r.rows.length};
});
const physical=({tick,q,v,ref,p,Rd})=>({tick,q,v,ref,p,Rd});
const cleared=({force,applied,contact})=>[...force,...applied].every(x=>x===0)&&!contact;
async function open(p,key='admittance-contact'){
  await p.goto('/fr3-model.html?test#'+key);
  await p.waitForFunction(()=>!!window.__platform&&!__platform.state().loading);
}
const startPaused=async p=>{await el(p,'run').press('Enter');await button(p,'暂停仿真').press('Enter');};
test.beforeAll(()=>mkdir(dir,{recursive:true}));

test('P3.3 free space and elastic plane: controls, event readouts, browser records',async({page})=>{
  await open(page,'admittance');
  await page.locator('#choose').click();
  await button(page,'接触与跟踪 · 自由空间 / 虚拟弹性面').click();
  await expect(el(page,'elastic')).toHaveAttribute('aria-pressed','true',{timeout:25000});
  for(const kind of ['free','elastic']){
    await el(page,kind).click();
    await expect(el(page,kind)).toHaveAttribute('aria-pressed','true');
    await startPaused(page);
    await expect(el(page,kind)).toBeDisabled();
    await seek(page,800);
    if(kind==='elastic')await page.screenshot({path:join(dir,'desktop-loaded.png')});
    await seek(page,3500);
    const s=await state(page),target=numeric[kind];
    expect(s.tick).toBe(3500);expect(s.phase).toBe('complete');expect(cleared(s)).toBe(true);
    expect(s.events).toEqual(target.events);
    for(const k of ['peak_reaction_N','peak_penetration_mm','contact_s','tail_actual_mm'])
      expect(s.result[k]).toBeCloseTo(target[k],8);
    expect(s.result.saturated_steps).toBe(0);
    await expect(el(page,'plot')).toHaveAccessibleName(/位移 mm.*力 N/);
    await el(page,'release').click();
    await expect(el(page,'readout')).toContainText(kind==='elastic'?'1.500 s 力 · 推 0.00 / 反 -3.29 / 合 -3.29 N':'1.500 s 力 · 推 0.00 / 反 0.00 / 合 0.00 N');
    await expect(el(page,'readout')).toContainText('1.501 s 位移');
    if(kind==='elastic'){
      await expect(el(page,'readout')).toContainText('游标 · 1.500 s');
      await expect(el(page,'readout')).toContainText('步前压入 5.476 mm');
      await expect(el(page,'phase')).toHaveText('当前 3.500 s · 已分离 · 压入 0.000 mm · 合力 0.00 N');
      await el(page,'touch').click();
      await expect(el(page,'readout')).toContainText('0.762 s 力 · 推 10.00 / 反 -0.83 / 合 9.17 N');
      await el(page,'plot').press('ArrowRight');
      await expect(el(page,'readout')).toContainText('0.763 s 力');
      await el(page,'separate').click();
      await expect(el(page,'readout')).toContainText('1.643 s 力 · 推 0.00 / 反 0.00 / 合 0.00 N');
      await el(page,'release').click();
    }else{
      await expect(el(page,'touch')).toHaveText('首次接触 未发生');
      await expect(el(page,'separate')).toBeDisabled();
      await expect(page.locator('[data-plane]')).toBeHidden();
      await expect(el(page,'guide')).toContainText('参考与实际位移如何回落');
      await expect(el(page,'guide')).not.toContainText('反力何时归零');
    }
    await page.screenshot({path:join(dir,'desktop-'+kind+'.png')});
    const record=await page.evaluate(()=>__platform.runtime.record());
    expect(record.rows).toHaveLength(3500);
    await writeFile(join(dir,kind+'.json.gz'),gzipSync(JSON.stringify(record)));
  }
});

test('P3.3 pause during reaction, one step, module switching, stop and reset',async({page})=>{
  await open(page,'admittance-compare');
  await page.locator('#p3-ab-run').press('Enter');await button(page,'暂停仿真').press('Enter');
  await seek(page,780);const comparison=await state(page);
  await go(page,'admittance-contact');await startPaused(page);await seek(page,1510);
  const loaded=await state(page);
  expect(loaded.contact.push).toBe(0);expect(loaded.contact.reaction).toBeLessThan(0);
  await button(page,'单步').press('Enter');
  const single=await state(page);
  expect(single.tick).toBe(1511);expect(cleared(single)).toBe(true);
  const row=await page.evaluate(()=>__platform.runtime.rows.at(-1));
  expect(row.k).toBe(1510);expect(row.contact.reaction).toBeLessThan(0);
  await go(page,'admittance-compare');expect(physical(await state(page))).toEqual(physical(comparison));
  await go(page,'admittance-contact');
  const returned=await state(page);
  expect(physical(returned)).toEqual(physical(single));expect(cleared(returned)).toBe(true);
  expect(returned.running).toBe(false);expect(returned.canvasCount).toBe(1);expect(returned.navigationEntries).toBe(1);
  await button(page,'开始仿真').press('Enter');
  await expect.poll(async()=>(await state(page)).tick).toBeGreaterThan(1511);
  await button(page,'暂停仿真').press('Enter');
  const resumed=await state(page);
  expect(cleared(resumed)).toBe(true);
  const first=await page.evaluate(()=>__platform.runtime.rows[1511]);
  expect(first.contact.reaction).toBeLessThan(0);expect(first.contact.push).toBe(0);
  await button(page,'撤力 / 停止').click();
  const stopped=await state(page);
  expect(stopped.phase).toBe('aborted');expect(stopped.rows).toBe(resumed.rows);
  expect(stopped.result).toBeNull();expect(cleared(stopped)).toBe(true);
  await expect(el(page,'result')).toContainText('本轮已中止');
  await expect(button(page,'单步')).toBeDisabled();
  await button(page,'复位仿真').click();
  const reset=await state(page);
  expect(reset.tick).toBe(0);expect(reset.rows).toBe(0);expect(reset.surface).toBe(true);
  await expect(el(page,'touch')).toHaveText('首次接触 待采样');
  await writeFile(join(dir,'interrupt.json'),JSON.stringify({loaded,single,returned,resumed,stopped,reset},null,2));
});

for(const [width,height] of [[390,844],[360,800]])test(`P3.3 ${width}×${height} touch, event controls and one visible panel`,async({browser,baseURL})=>{
  const ctx=await browser.newContext({baseURL,viewport:{width,height},deviceScaleFactor:2,isMobile:true,hasTouch:true});
  try{
    const page=await ctx.newPage();await open(page);
    await expect(page.locator('.panel:visible')).toHaveCount(1);
    await expect(el(page,'run')).toBeInViewport({ratio:1});
    await page.screenshot({path:join(dir,`mobile-${width}-flow.png`),scale:'css'});
    await el(page,'run').tap();await button(page,'暂停仿真').tap();
    await button(page,'单步').tap();
    await seek(page,3500);
    await button(page,'曲线').tap();
    await expect(page.locator('.panel:visible')).toHaveCount(1);
    await expect(el(page,'plot')).toBeInViewport({ratio:1});
    await expect(el(page,'separate')).toBeInViewport({ratio:1});
    await el(page,'touch').tap();
    await expect(el(page,'readout')).toContainText('合 9.17 N');
    await el(page,'release').tap();
    await expect(el(page,'readout')).toContainText('游标 · 1.500 s');
    await expect(el(page,'readout')).toContainText('合 -3.29 N · 步前压入 5.476 mm');
    await page.screenshot({path:join(dir,`mobile-${width}-release.png`),scale:'css'});
    await el(page,'separate').tap();
    await expect(el(page,'readout')).toContainText('1.643 s 力');
    await page.screenshot({path:join(dir,`mobile-${width}-curves.png`),scale:'css'});
    await button(page,'流程').tap();
    await el(page,'free').tap();
    await expect(el(page,'environment')).toContainText('自由空间');
    await expect(el(page,'guide')).not.toContainText('反力何时归零');
  }finally{await ctx.close();}
});
