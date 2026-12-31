import {test,expect} from '@playwright/test';
import {mkdir,readFile,writeFile} from 'node:fs/promises';
import {gzipSync} from 'node:zlib';

const dir=process.env.P0_EVIDENCE_DIR||'evidence/P2.3/browser/';
const numeric=JSON.parse(await readFile(new URL('./fixtures/P2.3.json',import.meta.url),'utf8'));
test.beforeAll(async()=>mkdir(dir,{recursive:true}));
async function open(page){
  await page.goto('/fr3-model.html?test#cartesian-impedance');
  await page.locator('#p2-attitude-mode').waitFor({timeout:25000});await page.waitForFunction(()=>!!window.__platform);
  await page.locator('#p2-attitude-mode').press('Enter');
  await expect(page.locator('#p2-pure-couple')).toBeVisible();
  await expect(page.locator('#force')).toBeHidden();
}
const state=page=>page.evaluate(()=>{
  const a=__platform,r=a.runtime;
  return {tick:r.tick,axis:r.attitudeAxis,view:r.view,end:r.ended,p:r.pose.p,R:r.pose.R,Rd:r.Rd,target:r.target,
    F:r.F,M:r.M,applied:[...a.plant.data.qfrc_applied],camera:a.state().camera,running:a.state().running,
    fault:r.fault,script:r.trial?.id};
});
const advanceTo=(page,t)=>page.evaluate(t=>__platform.advance(t-__platform.runtime.tick),t);
const zero=s=>s.F.concat(s.M,s.applied).every(x=>x===0);
async function startPaused(page,id){
  await page.locator('#p2-'+id).press('Enter');
  await page.getByRole('button',{name:'暂停仿真',exact:true}).click();
}
async function ring(page,from=0,to=4){
  const [a,b]=await page.evaluate(([from,to])=>[__platform.attitudeRing(from),__platform.attitudeRing(to)],[from,to]);
  await page.mouse.move(a.x,a.y);await page.mouse.down();await page.mouse.move(b.x,b.y,{steps:4});
}
const physical=({tick,p,R,Rd,target})=>({tick,p,R,Rd,target});
test('attitude presets: world Z step, signed pure couple, drift and full results',async({page})=>{
  await open(page);
  const home=await state(page);
  await startPaused(page,'rotation-step');
  await advanceTo(page,499);
  const before=await state(page);expect(before.Rd).toEqual(home.Rd);
  await advanceTo(page,800);
  const turned=await state(page);expect(turned.Rd).not.toEqual(home.Rd);
  expect(turned.target).toEqual(home.target);expect(zero(turned)).toBe(true);
  await advanceTo(page,3000);
  const result=page.locator('#p2-attitude-result');
  await expect(result).toContainText('目标 Z 5.000° · 末态实际 Z 2.504°');
  await expect(result).toContainText('末态姿态误差 2.496°');
  await page.screenshot({path:dir+'desktop-step.png'});
  await page.locator('#p2-attitude-plot').press('ArrowLeft');
  await expect(page.locator('#p2-attitude-readout')).toContainText('2.999 s');
  await startPaused(page,'pure-couple');await advanceTo(page,850);
  const loaded=await state(page);
  expect(loaded.Rd).toEqual(home.Rd);expect(loaded.target).toEqual(home.target);expect(loaded.M).toEqual([0,0,2]);
  expect(loaded.F).toEqual([0,0,0]);expect(loaded.applied.some(Boolean)).toBe(true);
  await expect(page.locator('#p2-attitude-readout')).toContainText('力偶 2.000 N·m');
  await page.screenshot({path:dir+'desktop-loaded.png'});
  await advanceTo(page,3500);
  await expect(result).toContainText('最大转角 3.253°');
  await expect(result).toContainText('观察期内未回到 0.5° 内');
  await expect(result).toContainText('限幅 0 步');
  const completed=await state(page);expect(zero(completed)).toBe(true);
  const comparison={};
  for(const id of ['rotation-step','pure-couple']){
    const record=await page.evaluate(id=>__platform.runtime.attitudeResults[id],id);
    comparison[id]={};
    for(const key of ['peak_turn_deg','final_axis_deg','final_error_deg','peak_drift_mm']){
      const diff=Math.abs(record.result[key]-numeric.summaries[id][key]);
      comparison[id][key]=diff;
      // Cross-runtime numerical check: stay within half the displayed resolution (° or mm).
      expect(diff).toBeLessThan(0.0005);
    }
    expect(record.rows).toHaveLength(id==='rotation-step'?3000:3500);
    await writeFile(dir+'browser-'+id+'.json.gz',gzipSync(JSON.stringify(record)));
  }
  await page.screenshot({path:dir+'desktop-result.png'});
  await page.evaluate(()=>__platform.navigate('joint-impedance'));
  await page.evaluate(()=>__platform.navigate('cartesian-impedance'));
  expect(physical(await state(page))).toEqual(physical(completed));
  await expect(result.locator('.p2-result-row')).toHaveCount(2);
  await page.locator('#p2-position-mode').press('Enter');
  await expect(page.locator('#p2-step')).toBeVisible();
  await expect(page.locator('#viewport canvas')).toHaveCount(1);
  await writeFile(dir+'presets.json',JSON.stringify({home,before,turned,loaded,completed,comparison},null,2));
});

test('rotation ring and pure couple are mutually exclusive and clear on release, pause, blur, and switch',async({page})=>{
  await open(page);
  await page.locator('#p2-attitude-top').click();
  await page.waitForFunction(()=>__platform.state().camera.position[2]>1);
  const home=await state(page);
  await ring(page,0,3);await page.mouse.up();
  const turned=await state(page);
  expect(turned.Rd).not.toEqual(home.Rd);
  expect(turned.Rd[3]).toBeGreaterThan(home.Rd[3]);
  expect(turned.target).toEqual(home.target);expect(turned.p).toEqual(home.p);
  expect(turned.tick).toBe(0);expect(zero(turned)).toBe(true);
  await page.locator('#p2-rot-home').click();
  await page.getByRole('button',{name:'纯力偶',exact:true}).click();
  await ring(page,0,6);
  await expect(page.locator('#force-label')).toContainText('预览');
  expect(zero(await state(page))).toBe(true);
  await page.mouse.up();
  await expect(page.locator('#force-label')).toHaveText('力偶 0 N·m');
  const records=[];
  for(const stop of ['release','pause','escape','cancel','blur','switch']){
    await page.getByRole('button',{name:'复位仿真',exact:true}).click();
    await page.getByRole('button',{name:'开始仿真',exact:true}).click();
    await ring(page,0,6);
    await expect.poll(async()=>(await state(page)).M[2]).toBeGreaterThan(.1);
    const live=await state(page);expect(live.F).toEqual([0,0,0]);
    expect(live.Rd).toEqual(home.Rd);expect(live.target).toEqual(home.target);
    if(stop==='release')await page.mouse.up();
    if(stop==='pause')await page.locator('#run').evaluate(e=>e.click());
    if(stop==='escape')await page.keyboard.press('Escape');
    if(stop==='cancel')await page.locator('#viewport canvas').dispatchEvent('pointercancel',{pointerId:1});
    if(stop==='blur')await page.evaluate(()=>window.dispatchEvent(new Event('blur')));
    if(stop==='switch'){
      await page.evaluate(()=>__platform.navigate('id-fourier'));
      await page.evaluate(()=>__platform.navigate('cartesian-impedance'));
    }
    await expect.poll(async()=>zero(await state(page))).toBe(true);
    if(stop!=='release')await page.mouse.up();
    if((await state(page)).running)await page.getByRole('button',{name:'暂停仿真',exact:true}).click();
    const cleared=await state(page);expect(cleared.Rd).toEqual(home.Rd);records.push({stop,live,cleared});
    if(stop==='release'){
      const full=await page.evaluate(()=>__platform.runtime.record());
      await writeFile(dir+'ring-couple.json.gz',gzipSync(JSON.stringify(full)));
    }
  }
  await page.getByRole('button',{name:'观察',exact:true}).click();
  await page.mouse.move(730,340);await page.mouse.down();await page.mouse.move(780,360,{steps:4});await page.mouse.up();
  const observed=await state(page);
  expect(physical(observed)).toEqual(physical(records.at(-1).cleared));
  expect(observed.camera.position).not.toEqual(home.camera.position);
  await writeFile(dir+'gestures.json',JSON.stringify({home,turned,records,observed},null,2));
});

for(const [width,height] of [[390,844],[360,800]])test(`attitude ${width}×${height}: touch, keyboard and one sheet`,async({browser,baseURL})=>{
  const context=await browser.newContext({baseURL,viewport:{width,height},deviceScaleFactor:2,isMobile:true,hasTouch:true});
  try{
    const page=await context.newPage();await open(page);
    await expect(page.locator('.panel:visible')).toHaveCount(1);
    await expect(page.locator('#p2-rotation-step')).toBeInViewport({ratio:1});
    await expect(page.locator('#p2-pure-couple')).toBeInViewport({ratio:1});
    await page.screenshot({path:dir+`mobile-${width}-flow.png`,scale:'css'});
    const first=await state(page);
    await page.locator('#p2-rot-plus').press('Enter');
    expect((await state(page)).Rd).not.toEqual(first.Rd);
    await page.locator('#p2-pure-couple').tap();
    await page.getByRole('button',{name:'暂停仿真',exact:true}).tap();
    await advanceTo(page,3500);
    await page.getByRole('button',{name:'曲线',exact:true}).tap();
    await expect(page.locator('.panel:visible')).toHaveCount(1);
    await expect(page.locator('#p2-attitude-plot')).toBeInViewport({ratio:.99});
    await page.screenshot({path:dir+`mobile-${width}-curves.png`,scale:'css'});
    await page.getByRole('button',{name:'单步',exact:true}).press('Enter');
    expect((await state(page)).tick).toBe(3501);
  }finally{await context.close();}
});
