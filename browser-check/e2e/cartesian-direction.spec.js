import {test,expect} from '@playwright/test';
import {mkdir,readFile,writeFile} from 'node:fs/promises';
import {gzipSync} from 'node:zlib';

const dir=process.env.P0_EVIDENCE_DIR||'evidence/P2.2/browser/';
const numeric=JSON.parse(await readFile(new URL('./fixtures/P2.2.json',import.meta.url)));
test.beforeAll(async()=>mkdir(dir,{recursive:true}));
async function open(page){
  await page.goto('/fr3-model.html?test#cartesian-impedance');
  await page.locator('#p2-direction-mode').waitFor({timeout:25000});
  await page.waitForFunction(()=>!!window.__platform);
  await page.locator('#p2-direction-mode').press('Enter');
  await expect(page.locator('#p2-energy')).toContainText('20.0 / 10.0 / 10.0 mm');
}
const status=page=>page.evaluate(()=>{
  const app=__platform,r=app.runtime;
  return {view:r.view,C:r.C,tick:r.tick,target:r.target,Rd:r.Rd,p:r.pose.p,R:r.pose.R,frame:r.frame,
    q:[...app.plant.data.qpos],v:[...app.plant.data.qvel],F:r.F,pending:r.pending,rows:r.rows.length,
    applied:[...app.plant.data.qfrc_applied],running:app.state().running,ended:r.ended,
    camera:app.state().camera,overlay:app.cartesianOverlay(),panels:[...document.querySelectorAll('.panel:not([hidden])')].map(p=>p.id)};
});
const advanceTo=(page,k)=>page.evaluate(k=>__platform.advance(k-__platform.runtime.tick),k);
const startPaused=async(page,id)=>{
  await page.locator('#p2-dir-'+id).press('Enter');
  await page.getByRole('button',{name:'暂停仿真',exact:true}).click();
};
const forceCleared=s=>!s.F.some(Boolean)&&!s.applied.some(Boolean)&&s.pending===null;
const physical=s=>({tick:s.tick,target:s.target,Rd:s.Rd,p:s.p,R:s.R,q:s.q,v:s.v});
test('direction comparisons, equal-energy geometry, camera invariance and same-tab retention',async({page})=>{
  await open(page);
  await page.waitForFunction(()=>__platform.cartesianOverlay().visible);
  const initial=await status(page);
  expect(initial.overlay.radii).toEqual([.02,.01,.01]);
  expect(initial.overlay.center).toEqual(initial.target);
  await page.locator('#p2-top').click();
  await expect.poll(async()=>(await status(page)).camera.position).not.toEqual(initial.camera.position);
  const top=await status(page);
  expect(physical(top)).toEqual(physical(initial));expect(top.C).toEqual(initial.C);
  await page.locator('#p2-ellipsoid').uncheck();
  await expect.poll(async()=>(await status(page)).overlay.visible).toBe(false);
  await page.locator('#p2-ellipsoid').check();
  await page.locator('#reset-view').click();

  const results={};
  for(const id of ['world-x','world-y','plus','minus','iso-plus','iso-minus']){
    await startPaused(page,id);
    await advanceTo(page,800);
    if(id==='plus'){
      const loaded=await status(page);
      expect(loaded.F).toEqual([10,0,0]);
      expect(loaded.overlay.radii).toEqual([.02,.01,.01]);
      expect(loaded.overlay.rotation[2]).toBeCloseTo(Math.sin(Math.PI/8),9);
      await page.screenshot({path:dir+'desktop-loaded.png'});
      await page.locator('#p2-top').click();
      const rotated=await status(page);
      expect(physical(rotated)).toEqual(physical(loaded));expect(rotated.C).toEqual(loaded.C);
      expect(rotated.overlay).toEqual(loaded.overlay);
    }
    await advanceTo(page,3500);
    const result=await page.evaluate(id=>__platform.runtime.directionResults[id],id);
    for(let i=0;i<3;i++){
      expect(result.result.world_mean_mm[i]).toBeCloseTo(numeric.results[id].world_mean_mm[i],8);
      expect(result.result.ideal_mm[i]).toBeCloseTo(numeric.results[id].ideal_mm[i],8);
    }
    expect(result.rows).toHaveLength(3500);expect(forceCleared(await status(page))).toBe(true);
    results[id]=result.result;
    if(id==='minus'){
      await expect(page.locator('#p2-xy-legend')).toContainText('实测对照');
      await expect(page.locator('#p2-direction-result')).toContainText('31.25 / -18.75');
      await expect(page.locator('#p2-direction-result')).toContainText('|Y| < 0.001 mm');
      await expect(page.locator('#p2-direction-result')).toContainText('控制力 Y -0.7523 N（控制器输出）');
      await page.screenshot({path:dir+'desktop-comparison.png'});
      await writeFile(dir+'browser-minus.json.gz',gzipSync(JSON.stringify(result)));
    }
    if(id==='iso-minus'){
      await expect(page.locator('#p2-energy')).toContainText('14.1 / 14.1 / 14.1 mm');
      expect((await status(page)).overlay.radii).toEqual(Array(3).fill(Math.sqrt(.0002)));
    }
  }
  const done=await status(page);
  await page.evaluate(()=>__platform.navigate('joint-impedance'));
  await page.evaluate(()=>__platform.navigate('cartesian-impedance'));
  expect(physical(await status(page))).toEqual(physical(done));
  await expect(page.locator('#p2-direction-mode')).toHaveAttribute('aria-pressed','true');
  await expect(page.locator('#p2-direction-result .p2-result-row')).toHaveCount(6);
  await page.locator('#p2-position-mode').press('Enter');
  await expect(page.locator('#p2-step')).toBeVisible();
  expect((await status(page)).C).toEqual([1,0,0,0,1,0,0,0,1]);
  expect(physical(await status(page))).toEqual(physical(done));
  await expect(page.locator('#viewport canvas')).toHaveCount(1);
  await writeFile(dir+'direction-results.json',JSON.stringify({initial,top,done,results},null,2));
});

test('switching axes aborts scripted load and freezes current flange; editable principal gains',async({page})=>{
  await open(page);
  await startPaused(page,'plus');await advanceTo(page,800);
  const loaded=await status(page);
  expect(loaded.F).toEqual([10,0,0]);
  await page.locator('#p2-frame').selectOption('flange');
  const frozen=await status(page);
  expect(physical(frozen)).toEqual(physical(loaded));expect(frozen.C).toEqual(loaded.R);
  expect(frozen.running).toBe(false);expect(frozen.ended).toBe('aborted');expect(forceCleared(frozen)).toBe(true);
  await page.getByRole('button',{name:'单步',exact:true}).press('Enter');
  expect((await status(page)).C).toEqual(frozen.C);
  await page.locator('#p2-frame').selectOption('rotated');
  await page.locator('#p2-angle').fill('-30');await page.locator('#p2-angle').press('Tab');
  expect((await status(page)).C[3]).toBeCloseTo(-.5,9);
  await page.locator('#p2-direction-settings summary').click();
  await page.locator('#p2-dir-K-1').fill('500');await page.locator('#p2-dir-K-1').press('Tab');
  await page.locator('#p2-dir-D-2').fill('80');await page.locator('#p2-dir-D-2').press('Tab');
  await startPaused(page,'custom-y');await advanceTo(page,3500);
  const custom=await page.evaluate(()=>__platform.runtime.directionResults['custom-y']);
  expect(custom.settings).toMatchObject({K:[200,500,800],D:[40,40,80],angle:-30,frame:'rotated'});
  expect(custom.rows[500].F).toEqual([0,10,0]);
  await writeFile(dir+'axis-and-gains.json',JSON.stringify({loaded,frozen,custom:{settings:custom.settings,result:custom.result}},null,2));
});

for(const [width,height] of [[390,844],[360,800]])test(`direction at ${width}×${height}: touch presets, one bottom sheet, keyboard step`,async({browser,baseURL})=>{
  const context=await browser.newContext({baseURL,viewport:{width,height},deviceScaleFactor:2,isMobile:true,hasTouch:true});
  try{
    const page=await context.newPage();await open(page);
    await expect(page.locator('.panel:visible')).toHaveCount(1);
    for(const id of Object.keys(numeric.results))await expect(page.locator('#p2-dir-'+id)).toBeInViewport({ratio:1});
    await page.screenshot({path:dir+`mobile-${width}-flow.png`,scale:'css'});
    await page.locator('#p2-dir-world-y').tap();
    await page.getByRole('button',{name:'暂停仿真',exact:true}).tap();
    await advanceTo(page,3500);
    await page.getByRole('button',{name:'曲线',exact:true}).tap();
    await expect(page.locator('.panel:visible')).toHaveCount(1);
    await expect(page.locator('#p2-xy')).toBeInViewport({ratio:.99});
    await expect(page.locator('#p2-direction-result')).toContainText('11.563');
    await page.screenshot({path:dir+`mobile-${width}-xy.png`,scale:'css'});
    const k=(await status(page)).tick;
    await page.getByRole('button',{name:'单步',exact:true}).press('Enter');
    expect((await status(page)).tick).toBe(k+1);
  }finally{await context.close();}
});
