import {test,expect} from '@playwright/test';
import {writeFile,mkdir} from 'node:fs/promises';
import {gzipSync} from 'node:zlib';
const dir=process.env.P0_EVIDENCE_DIR||'evidence/P2.1/browser/';
const save=async(name,value)=>writeFile(dir+name,JSON.stringify(value,null,2)+'\n');
test.beforeAll(async()=>mkdir(dir,{recursive:true}));
async function open(page){
  await page.goto('/fr3-model.html?test#cartesian-impedance');
  await expect(page.getByRole('button',{name:'+X 10 N 推一下'})).toBeVisible({timeout:25000});
  await expect(page.locator('#run')).toBeEnabled();
  await page.waitForFunction(()=>!!window.__platform);
}
const read=page=>page.evaluate(()=>{
  const p=window.__platform,r=p.runtime;
  return {tick:r.tick,target:r.target,p:r.pose.p,F:r.F,applied:[...p.plant.data.qfrc_applied],
    phase:r.script?.phase,pair:r.pair?.complete,ended:r.ended,camera:p.state().camera,
    forceLabel:document.querySelector('#force-label').textContent};
});
const clear=r=>r.F.every(x=>x===0)&&r.applied.every(x=>x===0);
const actual=page=>page.evaluate(()=>window.__platform.flangeHandle());
const target=page=>page.evaluate(()=>window.__platform.flangeHandle('target'));
async function drag(page,handle,dx,dy=0){
  const p=await handle(page);
  await page.mouse.move(p.x,p.y);await page.mouse.down();
  await page.mouse.move(p.x+dx,p.y+dy,{steps:5});
}
test('P2.1 tools: paused preview, rate limit, suspension, capture, no external force for target/orbit',async({page})=>{
  await open(page);
  const initial=await read(page);
  await drag(page,actual,65);
  await expect(page.locator('#force-label')).toContainText('预览');
  const preview=await read(page);
  expect(preview.tick).toBe(0);expect(preview.p).toEqual(initial.p);expect(clear(preview)).toBe(true);
  await page.mouse.up();
  await expect(page.locator('#force-label')).toHaveText('外力 0 N');

  await page.getByRole('button',{name:'开始仿真'}).click();
  await drag(page,actual,65);
  await expect.poll(async()=>Math.hypot(...(await read(page)).applied)).toBeGreaterThan(0.05);
  const force=await read(page);
  expect(force.target).toEqual(initial.target);
  await page.screenshot({path:dir+'force-live.png'});
  await page.mouse.up();
  await expect.poll(async()=>clear(await read(page))).toBe(true);
  const released=await read(page);
  expect(released.target).toEqual(initial.target);
  await page.getByRole('button',{name:'暂停仿真'}).click();
  const record=await page.evaluate(()=>window.__platform.runtime.record());
  await writeFile(dir+'drag.json.gz',gzipSync(JSON.stringify(record)));

  await page.getByRole('button',{name:'复位仿真'}).click();
  await page.getByRole('button',{name:'移动目标'}).click();
  await drag(page,target,40);
  await page.mouse.up();
  const moved=await read(page);
  expect(moved.target[0]).toBeGreaterThan(initial.target[0]+.005);
  expect(moved.p).toEqual(initial.p);expect(clear(moved)).toBe(true);
  await page.getByRole('button',{name:'开始仿真'}).click();
  await drag(page,target,-48);
  await expect.poll(async()=>(await read(page)).target[0]).toBeLessThan(moved.target[0]-.0005);
  await page.mouse.up();
  const latched=await read(page);
  await expect.poll(async()=>(await read(page)).tick).toBeGreaterThan(latched.tick+20);
  expect((await read(page)).target).toEqual(latched.target);
  const limited=await page.evaluate(()=>window.__platform.runtime.rows.slice(1).every((r,i)=>{
    const p=window.__platform.runtime.rows[i].target;
    return Math.hypot(...r.target.map((v,j)=>v-p[j]))<=.000050001;
  }));
  expect(limited).toBe(true);
  await page.keyboard.press('Escape');
  await expect(page.locator('#run')).toHaveAccessibleName('开始仿真');

  await page.getByRole('button',{name:'观察',exact:true}).click();
  const fixed=await read(page);
  await drag(page,actual,-65,22);await page.mouse.up();
  await expect.poll(async()=>(await read(page)).camera.position).not.toEqual(fixed.camera.position);
  const orbit=await read(page);
  expect(orbit.target).toEqual(fixed.target);expect(orbit.p).toEqual(fixed.p);expect(clear(orbit)).toBe(true);
  await page.getByRole('button',{name:'重置视角'}).click();

  await page.getByRole('button',{name:'施力',exact:true}).click();
  for(const stop of ['escape','cancel','lost','blur','hidden','tool','pause','switch']){
    await page.getByRole('button',{name:'复位仿真'}).click();
    await page.getByRole('button',{name:'开始仿真'}).click();
    await drag(page,actual,70);
    await expect.poll(async()=>Math.hypot(...(await read(page)).applied)).toBeGreaterThan(.05);
    if(stop==='escape')await page.keyboard.press('Escape');
    if(stop==='cancel')await page.locator('#viewport canvas').dispatchEvent('pointercancel',{pointerId:1});
    if(stop==='lost')await page.locator('#viewport canvas').evaluate(c=>c.releasePointerCapture(1));
    if(stop==='blur')await page.evaluate(()=>window.dispatchEvent(new Event('blur')));
    if(stop==='hidden')await page.evaluate(()=>{
      Object.defineProperty(document,'hidden',{configurable:true,value:true});
      document.dispatchEvent(new Event('visibilitychange'));delete document.hidden;
    });
    if(stop==='tool')await page.evaluate(()=>document.querySelector('#observe').click());
    if(stop==='pause')await page.evaluate(()=>document.querySelector('#run').click());
    if(stop==='switch')await page.evaluate(async()=>{await window.__platform.navigate('joint-impedance');await window.__platform.navigate('cartesian-impedance');});
    // Chromium delivers lostpointercapture when the next pointer event is processed.
    if(stop==='lost'){const p=await actual(page);await page.mouse.move(p.x+72,p.y);}
    await expect.poll(async()=>clear(await read(page))).toBe(true);
    await page.mouse.up();
    if(await page.getByRole('button',{name:'暂停仿真'}).count())await page.getByRole('button',{name:'暂停仿真'}).click();
    await page.getByRole('button',{name:'施力',exact:true}).click();
  }
  await save('gesture-states.json',{initial,preview,force,released,moved,latched,orbit,cleared:['escape','cancel','lost','blur','hidden','tool','pause','switch']});
});

test('P2.1 timing: A/B, pause/resume at force tick, same session, readouts and 1x runtime',async({page})=>{
  await open(page);
  await page.getByRole('button',{name:'同力 A/B · 200 / 800'}).press('Enter');
  await expect(page.getByRole('button',{name:'移动目标'})).toBeDisabled();
  await page.getByRole('button',{name:'暂停仿真'}).click();
  const advanceTo=k=>page.evaluate(k=>window.__platform.advance(k-window.__platform.runtime.tick),k);
  await advanceTo(700);
  const wall=await page.evaluate(()=>({seed:performance.now(),tick:window.__platform.runtime.tick}));
  await page.getByRole('button',{name:'开始仿真'}).click();
  await expect.poll(async()=>(await read(page)).tick,{timeout:12000}).toBeGreaterThan(wall.tick+350);
  await page.getByRole('button',{name:'暂停仿真'}).click();
  const paused=await read(page);
  expect(clear(paused)).toBe(true);
  const perf=await page.evaluate(({seed,tick})=>{
    const frames=window.__compliance.frameTimes().slice(-20).sort((a,b)=>a-b);
    const c=document.querySelector('#viewport canvas'),g=c.getContext('webgl2'),renderer=g.getExtension('WEBGL_debug_renderer_info');
    return {wall_ms:performance.now()-seed,ticks:window.__platform.runtime.tick-tick,
      median_frame_ms:frames[Math.floor(frames.length/2)],dpr:devicePixelRatio,
      css:[c.clientWidth,c.clientHeight],buffer:[c.width,c.height],
      renderer:renderer?g.getParameter(renderer.UNMASKED_RENDERER_WEBGL):null};
  },wall);
  expect(paused.phase).toBe('A');
  await page.evaluate(()=>window.__platform.navigate('id-fourier'));
  await page.evaluate(()=>window.__platform.navigate('cartesian-impedance'));
  expect(await read(page)).toMatchObject({tick:paused.tick,phase:'A'});
  await advanceTo(3500);
  expect(await read(page)).toMatchObject({tick:0,phase:'B'});
  await advanceTo(3500);
  expect(await read(page)).toMatchObject({tick:3500,pair:true,ended:'complete'});
  await expect(page.locator('#p2-result')).toContainText('对照完成');
  await expect(page.locator('#p2-result')).toContainText('受力末段 3.45 mm');
  await expect(page.locator('#p2-result')).toContainText('受力末段 2.16 mm');
  await expect(page.locator('#p2-result')).toContainText('回到 5 mm 内 0.023 s');
  await expect(page.locator('#p2-result')).toContainText('始终在 5 mm 内');
  await expect(page.locator('#viewport canvas')).toHaveCount(1);
  await page.screenshot({path:dir+'compare.png'});
  const comparison=await page.evaluate(()=>{const {A,B}=window.__platform.runtime.pair;return {A:A.result,B:B.result};});
  await save('browser-metrics.json',{comparison,perf});
  const plot=page.locator('#p2-plot');await plot.press('ArrowLeft');
  await expect(page.locator('#p2-readout')).toContainText('3.499 s');

  await page.getByRole('button',{name:'+20 mm 目标阶跃'}).click();
  await page.getByRole('button',{name:'暂停仿真'}).click();
  await advanceTo(3000);
  await expect(page.locator('#p2-result')).toContainText('观察期内未回到 5 mm 内');
  await expect(page.locator('#p2-result')).toContainText('目标 X +20.000 mm · 实际 X +2.449 mm');
  await expect(page.locator('#p2-result')).toContainText('三维末段误差 18.171 mm');
  await page.screenshot({path:dir+'step.png'});
});

for(const [width,height] of [[390,844],[360,800]])test(`P2.1 mobile ${width}x${height}: presets, touch, keyboard and single sheet`,async({browser,baseURL})=>{
  const context=await browser.newContext({baseURL,viewport:{width,height},hasTouch:true,isMobile:true,deviceScaleFactor:2});
  try{
    const page=await context.newPage();await open(page);
    expect(await page.locator('.panel:visible').count()).toBe(1);
    await expect(page.locator('#p2-push')).toBeInViewport({ratio:1});
    await expect(page.locator('#p2-compare')).toBeInViewport({ratio:1});
    await expect(page.locator('#p2-step')).toBeInViewport({ratio:1});
    await page.screenshot({path:dir+`mobile-${width}-flow.png`});
    await page.locator('#p2-settings summary').tap();
    await page.getByLabel('正X 移动 5 mm',{exact:true}).tap();
    expect((await read(page)).target[0]-(await read(page)).p[0]).toBeCloseTo(.005,8);
    await page.getByRole('button',{name:'曲线',exact:true}).tap();
    expect(await page.locator('.panel:visible').count()).toBe(1);
    await expect(page.locator('#p2-plot')).toBeVisible();
    await page.screenshot({path:dir+`mobile-${width}-curves.png`});
    await page.getByRole('button',{name:'单步',exact:true}).press('Enter');
    expect((await read(page)).tick).toBe(1);
  }finally{await context.close();}
});
