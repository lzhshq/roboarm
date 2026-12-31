import {test,expect} from '@playwright/test';
import {mkdir,readFile,writeFile} from 'node:fs/promises';
import {join} from 'node:path';
import {gzipSync} from 'node:zlib';

const dir=join(process.env.P0_EVIDENCE_DIR||'evidence/P3.1/browser/','admittance')+'/';
const numeric=JSON.parse(await readFile(new URL('./fixtures/P3.1.json',import.meta.url),'utf8'));
test.beforeAll(()=>mkdir(dir,{recursive:true}));
async function open(page){
  await page.goto('/fr3-model.html?test#admittance');
  await expect(page.locator('#p3-push')).toBeEnabled({timeout:25000});
  await page.waitForFunction(()=>!!window.__platform);
}
const state=page=>page.evaluate(()=>{
  const {runtime:r,plant,state}=__platform;
  return {tick:r.tick,run:r.run,ref:r.reference,p:r.pose.p,target:r.target,Rd:r.Rd,F:r.F,
    applied:[...plant.data.qfrc_applied],axis:r.axis,preset:r.preset,ended:r.ended,
    script:r.script?.kind??null,result:r.result,...state()};
});
const advanceTo=(page,k)=>page.evaluate(k=>__platform.advance(k-__platform.runtime.tick),k);
const run=page=>page.getByRole('button',{name:'开始仿真',exact:true});
const pause=page=>page.getByRole('button',{name:'暂停仿真',exact:true});
const reset=page=>page.getByRole('button',{name:'复位仿真',exact:true});
const release=page=>page.getByRole('button',{name:'撤力 / 停止',exact:true});
const push=page=>page.getByRole('button',{name:'沿 X 推 1 秒 · 10 N',exact:true});
const zero=s=>[...s.F,...s.applied].every(x=>x===0);
const physical=s=>({tick:s.tick,p:s.p,target:s.target,Rd:s.Rd,ref:s.ref});
async function drag(page,dx){
  const p=await page.evaluate(()=>__platform.flangeHandle());
  expect(await page.evaluate(({x,y})=>document.elementFromPoint(x,y)?.tagName,p)).toBe('CANVAS');
  await page.mouse.move(p.x,p.y);await page.mouse.down();
  await page.mouse.move(p.x+dx,p.y+8*Math.sign(dx),{steps:7});
}

test('three configs, scripted pause/step, same-tab P2 progress and default reset',async({page})=>{
  await open(page);
  const groups={};
  for(const preset of ['default','mass','damping']){
    await page.locator('#p3-config').selectOption(preset);
    expect((await state(page)).tick).toBe(0);
    await push(page).press('Enter');await pause(page).press('Enter');
    await advanceTo(page,649);
    const before=await state(page);expect(before.F).toEqual([10,0,0]);
    const read=page.locator('#p3-readout');
    await expect(read).toContainText('仿真外力 10.00 N');
    if(preset==='default'){
      await page.getByRole('button',{name:'单步',exact:true}).press('Enter');
      const single=await state(page);
      expect(single.tick).toBe(650);expect(single.ref).not.toEqual(before.ref);expect(zero(single)).toBe(true);
      await page.evaluate(()=>__platform.navigate('cartesian-impedance'));
      await page.waitForFunction(()=>__platform.state().loading===false);
      await page.locator('#p2-attitude-mode').press('Enter');
      await page.locator('#p2-rot-plus').press('Enter');
      await advanceTo(page,9);const p2=await state(page);
      await page.evaluate(()=>__platform.navigate('admittance'));
      const restored=await state(page);
      expect(physical(restored)).toEqual(physical(single));expect(restored.script).toBe('admittance');
      expect(restored.running).toBe(false);expect(zero(restored)).toBe(true);
      await run(page).press('Enter');await expect.poll(async()=>(await state(page)).tick).toBeGreaterThan(650);
      await pause(page).press('Enter');
      await page.evaluate(()=>__platform.navigate('cartesian-impedance'));
      expect(physical(await state(page))).toEqual(physical(p2));
      await page.evaluate(()=>__platform.navigate('admittance'));
      expect((await state(page)).navigationEntries).toBe(1);
      expect((await state(page)).canvasCount).toBe(1);
      await page.screenshot({path:dir+'desktop-in-progress.png'});
    }
    await advanceTo(page,1500);
    await expect(read).toContainText('1.500 s');
    await expect(read).toContainText('仿真外力 10.00 N');
    await advanceTo(page,1501);
    await expect(read).toContainText('仿真外力 0.00 N');
    await advanceTo(page,3500);
    await expect(page.locator('#p3-result')).toContainText('限幅 0 步');
    const done=await state(page); expect(done.ended).toBe('complete');expect(zero(done)).toBe(true);
    for(const [key,value] of Object.entries(done.result))
      expect(Math.abs(value-numeric.results[preset][key])).toBeLessThan(.0005);
    await page.locator('#p3-plot').press('ArrowLeft');
    await expect(read).toContainText('3.499 s');
    if(preset==='default')await page.screenshot({path:dir+'desktop-result.png'});
    groups[preset]=done;
  }
  await page.locator('#p3-default').press('Enter');
  const home=await state(page);expect(home.preset).toBe('default');expect(home.ref).toEqual({x:0,v:0});
  expect(home.tick).toBe(0);
  await writeFile(dir+'presets.json',JSON.stringify(groups,null,2));
});

test('single-axis hand drag, observation, cancellation, stop and fault reset',async({page})=>{
  await open(page);
  const home=await state(page);
  await drag(page,90);
  await expect(page.locator('#force-label')).toContainText('预览');
  expect(physical(await state(page))).toEqual(physical(home));
  expect(zero(await state(page))).toBe(true);
  await page.mouse.up();
  await expect(page.locator('#force-label')).toHaveText('仿真外力 0 N');
  await page.getByRole('button',{name:'观察',exact:true}).click();
  await drag(page,90);await page.mouse.up();
  const observed=await state(page);
  expect(physical(observed)).toEqual(physical(home));expect(zero(observed)).toBe(true);
  expect(observed.camera.position).not.toEqual(home.camera.position);
  await page.getByRole('button',{name:'重置视角',exact:true}).click();
  await page.getByRole('button',{name:'施力',exact:true}).click();
  const terms={};
  for(const [action,dx] of [['release',90],['escape',-90],['cancel',90],['blur',90]]){
    await reset(page).click();await run(page).click();
    await expect.poll(async()=>(await state(page)).tick).toBeGreaterThan(0);
    await drag(page,dx);
    await expect.poll(async()=>Math.abs((await state(page)).F[0]),{message:action}).toBeGreaterThan(.1);
    const loaded=await state(page);
    expect(loaded.F.slice(1)).toEqual([0,0]);expect(Math.abs(loaded.F[0])).toBeLessThanOrEqual(10);
    expect(Math.abs(loaded.ref.x)).toBeGreaterThan(0);
    if(action==='release')await page.screenshot({path:dir+'desktop-loaded.png'});
    if(action==='release')await page.mouse.up();
    if(action==='escape')await page.keyboard.press('Escape');
    if(action==='cancel')await page.locator('#viewport canvas').dispatchEvent('pointercancel',{pointerId:1});
    if(action==='blur')await page.evaluate(()=>window.dispatchEvent(new Event('blur')));
    await expect.poll(async()=>zero(await state(page))).toBe(true);
    if(action!=='release')await page.mouse.up();
    if((await state(page)).running)await pause(page).press('Enter');
    const cleared=await state(page);
    expect(cleared.ref.x).not.toBe(0);
    expect(cleared.Rd).toEqual(home.Rd);
    terms[action]={loaded,cleared};
    if(action==='release'){
      const record=await page.evaluate(()=>__platform.runtime.record());
      expect(record.rows.some(r=>Math.abs(r.reference.f)>0)).toBe(true);
      await writeFile(dir+'drag.json.gz',gzipSync(JSON.stringify(record)));
    }
  }
  expect(Math.sign(terms.release.loaded.F[0])).toBe(-Math.sign(terms.escape.loaded.F[0]));
  await page.locator('#projection').selectOption('2');
  expect((await state(page)).axis).toBe(2);expect((await state(page)).tick).toBe(0);
  await push(page).press('Enter');await pause(page).press('Enter');await advanceTo(page,700);
  await release(page).press('Enter');
  expect((await state(page)).ended).toBe('aborted');
  await expect(page.locator('#p3-result')).toHaveText('本轮已中止，保留已记录曲线。');
  const before=await state(page);expect(zero(before)).toBe(true);
  await page.getByRole('button',{name:'单步',exact:true}).press('Enter');
  expect((await state(page)).ref).not.toEqual(before.ref);
  await advanceTo(page,900);
  await expect(page.locator('#p3-readout')).toContainText('0.900 s');
  await expect(page.locator('#p3-readout')).toContainText('仿真外力 0.00 N');
  await expect(page.locator('#p3-result')).not.toContainText('峰值');
  await reset(page).press('Enter');
  expect(physical(await state(page))).toEqual(physical(home));
  await page.evaluate(()=>{__platform.runtime.force=()=>({F:[Infinity,0,0]});__platform.advance(1);});
  await expect(page.locator('#hint')).toContainText('最后有效 tick 0');
  await reset(page).press('Enter');
  await expect(page.locator('#p3-push')).toBeEnabled();
  await writeFile(dir+'gesture.json',JSON.stringify({home,observed,terms},null,2));
});

for(const [width,height] of [[390,844],[360,800]])test(`P3.1 ${width}×${height}: one sheet, touch and keyboard`,async({browser,baseURL})=>{
  const ctx=await browser.newContext({baseURL,viewport:{width,height},deviceScaleFactor:2,hasTouch:true,isMobile:true});
  try{
    const page=await ctx.newPage();await open(page);
    await expect(page.locator('.panel:visible')).toHaveCount(1);
    await expect(push(page)).toBeInViewport({ratio:1});
    await expect(release(page)).toBeInViewport({ratio:1});
    await page.screenshot({path:dir+`mobile-${width}-flow.png`,scale:'css'});
    await push(page).tap();await pause(page).tap();await advanceTo(page,3500);
    await page.getByRole('button',{name:'曲线',exact:true}).tap();
    await expect(page.locator('.panel:visible')).toHaveCount(1);
    await expect(page.locator('#p3-plot')).toBeInViewport({ratio:1});
    await expect(page.locator('#p3-readout')).toContainText('3.500 s · 世界 X');
    await expect(page.locator('#p3-result')).toContainText('限幅 0 步');
    await page.screenshot({path:dir+`mobile-${width}-curves.png`,scale:'css'});
    await page.getByRole('button',{name:'单步',exact:true}).press('Enter');
    expect((await state(page)).tick).toBe(3501);
  }finally{await ctx.close();}
});
