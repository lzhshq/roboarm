import {chromium} from '@playwright/test';
import {mkdir,writeFile} from 'node:fs/promises';
import {join} from 'node:path';
import assert from 'node:assert/strict';

const output=process.env.EVIDENCE_DIR??'evidence/前端统一/performance';
const name=process.env.BENCH_NAME??'baseline';
const variant=process.env.BENCH_VARIANT??'current';
const base=process.env.BASE_URL??'http://localhost:5173';
const headless=process.env.BENCH_SOFTWARE==='1';
const realWindow=process.env.BENCH_REAL_WINDOW==='1';
const duration=+(process.env.BENCH_DURATION_MS??4000);
const warmSteps=+(process.env.BENCH_WARM_STEPS??0);
const width=+(process.env.BENCH_WIDTH??1440),height=+(process.env.BENCH_HEIGHT??900);
const args=headless?['--use-angle=swiftshader','--enable-unsafe-swiftshader']:['--ozone-platform=wayland'];
if(realWindow) args.push('--start-maximized');
const browser=await chromium.launch({executablePath:process.env.CHROME_PATH??'/usr/bin/google-chrome',headless,args});
const path=base+'/src/unified-main.js';
const legacyPath=base+'/src/p0-main.js';
function transformLegacy(code){
  const start=code.indexOf('function animate(t) {');
  const end=code.indexOf('\nasync function initialize()',start);
  assert.ok(start>=0&&end>start,'legacy animation function');
  let animation=code.slice(start,end);
  const patches=[
    ['if (!ready) return;', `if (!ready) return;
  const f=window.__benchmark&&lastFrame?{t,raf:t-lastFrame,physics:0,sync:0,render:0,ui:0,other:0,draw:true,steps:0}:null;
  const began=performance.now();let startPhase=began;`],
    ['      step();','      step();\n      if(f)f.steps++;'],
    ['  if (!fault) {','  if(f)f.physics=performance.now()-startPhase;startPhase=performance.now();\n  if (!fault) {'],
    ['  renderer.render(scene, camera);', `  if(f)f.sync=performance.now()-startPhase;startPhase=performance.now();
  renderer.render(scene, camera);
  if(f)f.render=performance.now()-startPhase;startPhase=performance.now();`],
    ['    updateReadouts();','    updateReadouts();\n    if(f)f.ui=performance.now()-startPhase;'],
    ['    lastUI = t;\n  }\n}', `    lastUI = t;
  }
  if(f){f.other=performance.now()-began-f.physics-f.sync-f.render-f.ui;
    window.__benchmark.frames.push({...f,running,sim:runtime.data.time,backlog:accumulator});}
  if(!window.__benchmarkDevice){const gl=renderer.getContext(),debug=gl.getExtension("WEBGL_debug_renderer_info");
    window.__benchmarkDevice=()=>({gpu:debug?gl.getParameter(debug.UNMASKED_RENDERER_WEBGL):gl.getParameter(gl.RENDERER),
      css:[renderer.domElement.clientWidth,renderer.domElement.clientHeight],buffer:[gl.drawingBufferWidth,gl.drawingBufferHeight],
      dpr:devicePixelRatio,policy:gl.getContextAttributes(),triangles:renderer.info.render.triangles,calls:renderer.info.render.calls});}
}`],
  ];
  for(const [before,after] of patches){assert.ok(animation.includes(before),'legacy anchor: '+before);animation=animation.replace(before,after);}
  return code.slice(0,start)+animation+code.slice(end);
}
function transform(code){
  const patches=[
    ['function animate(t) {', `let benchFrame, benchStart;
const phase=(key, fn)=>{const start=performance.now();const result=fn();if(benchFrame)benchFrame[key]+=performance.now()-start;return result;};
function animate(t) {`],
    ['if(loading||!plant){last=t;return;}','if(loading||!plant){last=t;return;}\n  benchFrame=window.__benchmark && last ? {raf:t-last, physics:0,sync:0,render:0,ui:0,other:0,draw:false,steps:0} : null;\n  benchStart=performance.now();'],
    ['      const stopAt = performance.now() + 11;','      const startPhysics=performance.now();\n      const stopAt = performance.now() + 11;'],
    ['        acc -= isIdentification()?.001:rt.dt;', '        acc -= isIdentification()?.001:rt.dt;\n        if(benchFrame)benchFrame.steps++;'],
    ['      if (acc > 0.25) {','      if(benchFrame)benchFrame.physics+=performance.now()-startPhysics;\n      if (acc > 0.25) {'],
    ['    sync();\n    sceneDirty = false;',
      '    phase("sync",sync);\n    sceneDirty = false;'],
    ['    renderer.render(scene, camera);',
      '    phase("render",()=>renderer.render(scene, camera));\n    if(benchFrame)benchFrame.draw=true;'],
    ['    ui();\n    lastUI = t;',
      '    phase("ui",ui);\n    lastUI = t;'],
    ['    lastUI = t;\n  }\n}', `    lastUI = t;
  }
  if(benchFrame) {
    benchFrame.other=performance.now()-benchStart-benchFrame.physics-benchFrame.sync-benchFrame.render-benchFrame.ui;
    window.__benchmark.frames.push({...benchFrame,t,running,sim:isIdentification()?identification.time:plant.data.time,backlog:acc});
  }
  if(!window.__benchmarkDevice){
    const gl=renderer.getContext(),debug=gl.getExtension("WEBGL_debug_renderer_info");
    window.__benchmarkDevice=()=>({gpu:debug?gl.getParameter(debug.UNMASKED_RENDERER_WEBGL):gl.getParameter(gl.RENDERER),
      vendor:debug?gl.getParameter(debug.UNMASKED_VENDOR_WEBGL):gl.getParameter(gl.VENDOR),
      css:[renderer.domElement.clientWidth,renderer.domElement.clientHeight],
      buffer:[gl.drawingBufferWidth,gl.drawingBufferHeight],dpr:devicePixelRatio,
      policy:gl.getContextAttributes(),triangles:renderer.info.render.triangles,calls:renderer.info.render.calls});
  }
}`],
  ];
  for(const [before,after]of patches){
    assert.ok(code.includes(before),'instrumentation anchor: '+before);
    code=code.replace(before,after);
  }
  if(variant==='opaque'||variant==='native'){
    assert.ok(code.includes('antialias:true,preserveDrawingBuffer:true'));
    code=code.replace('antialias:true,preserveDrawingBuffer:true','antialias:true,alpha:false,preserveDrawingBuffer:false');
  }
  if(variant==='native'||variant==='resolution-only'){
    assert.ok(code.includes('Math.min(devicePixelRatio, 1.4, Math.sqrt(1600000 / (width * height)))'));
    code=code.replace('Math.min(devicePixelRatio, 1.4, Math.sqrt(1600000 / (width * height)))',
      'Math.min(devicePixelRatio, Math.max(1, Math.sqrt(8300000 / (width * height))))');
  }
  return code;
}
function stats(list){
  if(!list.length) return null;
  const s=[...list].sort((a,b)=>a-b);
  const pick=p=>s[Math.round((s.length-1)*p)];
  return {median:pick(.5),p95:pick(.95),max:s.at(-1),mean:s.reduce((a,b)=>a+b,0)/s.length};
}
try{
  await mkdir(output,{recursive:true});
  const page=await browser.newPage(realWindow?{viewport:null}:{viewport:{width,height},deviceScaleFactor:+(process.env.BENCH_DPR??1)});
  page.on('pageerror',error=>console.error('page error:',error.message));
  page.on('requestfailed',request=>console.error('request failed:',request.url(),request.failure()));
  const session=await browser.newBrowserCDPSession();
  const deviceInfo=await session.send('SystemInfo.getInfo');
  await page.route(url=>url.href.startsWith(path),async route=>{
    const response=await route.fetch();
    const body=transform(await response.text());
    await route.fulfill({response,body});
  });
  await page.route(url=>url.href.startsWith(legacyPath),async route=>{
    const response=await route.fetch();
    await route.fulfill({response,body:transformLegacy(await response.text())});
  });
  const results=[];
  const jobs=(process.env.BENCH_CASES??'id-fourier,position,joint-impedance').split(',').flatMap(key=>
      key==='id-fourier'||key==='position-chart-ab'?[[key==='position-chart-ab'?'joint-control':key,true],[key==='position-chart-ab'?'joint-control':key,false]]:[[key==='position'?'joint-control':key,true]]);
  for(const [key,chart] of Array.from({length:+(process.env.BENCH_REPEATS??1)},()=>jobs).flat()){
    const legacy=key==='legacy';
    const direction=key==='cartesian-direction';
    const runControl=page.locator(legacy?'#play-button':'#run');
    await page.goto(base+(legacy?'/fr3-joint-legacy.html':'/fr3-model.html')+'?test&referenceCase='+results.length+'#'+(direction?'cartesian-impedance':key));
    try { await page.waitForFunction(()=>!!window.__benchmarkDevice,null,{timeout:12000}); }
    catch (error) { console.error('page status:',await page.locator('#hint').textContent());throw error; }
    await page.bringToFront();
    if(!chart) await page.locator('#data').click();
    if(legacy) {
      await page.locator('#param').click();
      await page.locator('#signals').click();
      await page.getByRole('spinbutton',{name:'J2 目标角度',exact:true}).fill('20');
      await page.getByRole('spinbutton',{name:'J2 目标角度',exact:true}).press('Enter');
    } else if(direction){
      await page.locator('#p2-direction-mode').click();
      await page.locator('#p2-top').click();
    } else if(key==='cartesian-impedance'){
      await page.locator('#p2-settings summary').click();
      await page.locator('#p2-target-0').fill('40');
      await page.locator('#p2-target-0').press('Tab');
      await page.locator('#p2-settings summary').click();
    } else if(key!=='id-fourier') {
      await page.locator('#joint').selectOption('1');
      await page.locator('#target').fill('20');
      await page.locator('#target').press('Enter');
    }
    if(warmSteps) {
      assert.ok(legacy||key==='joint-control','warm-up applies to the 2 ms position model only');
      for(let done=0;done<warmSteps;done+=1000){
        await page.evaluate(({legacy,steps})=>legacy?__P0.step(steps):__platform.advance(steps),
          {legacy,steps:Math.min(1000,warmSteps-done)});
      }
      const target=legacy?page.getByRole('spinbutton',{name:'J2 目标角度',exact:true}):page.locator('#target');
      await target.fill('-20');
      await target.press('Enter');
      await page.waitForTimeout(300);
    }
    const ready=await page.evaluate(()=>({visible:!document.hidden,focused:document.hasFocus(),
      screen:{width:screen.width,height:screen.height,availableWidth:screen.availWidth,availableHeight:screen.availHeight,
        x:screenX,y:screenY,outer:[outerWidth,outerHeight]},...window.__benchmarkDevice()}));
    assert.ok(ready.visible);
    if(process.env.BENCH_SHOT==='1'&&results.length===0){
      await page.screenshot({path:join(output,name+'.png'),scale:'device'});
      await page.waitForTimeout(300);
    }
    await page.evaluate(()=>{window.__benchmark={frames:[]};});
    if(direction){
      await page.locator('#p2-dir-plus').click();
      if(width<=960&&!realWindow)await page.locator('#data').click();
    }else await runControl.click();
    await page.waitForTimeout(duration);
    const run=await page.evaluate(legacy=>({device:window.__benchmarkDevice(),...window.__benchmark,
      final:legacy?__P0.state():__platform.state(),hint:(document.querySelector('#hint')??document.querySelector('#runtime-status')).textContent}),legacy);
    if(!direction||run.final.running)await runControl.click();
    const frames=run.frames.filter(f=>f.running);
    const draws=frames.filter(f=>f.draw);
    const t=frames.at(-1).t-frames[0].t;
    assert.ok(t>2000,JSON.stringify(run.final));
    const aggregates={
      seconds:t/1000,simulationSeconds:frames.at(-1).sim-frames[0].sim,
      simulatedSteps:frames.reduce((sum,f)=>sum+f.steps,0),drawFps:(draws.length-1)/((draws.at(-1).t-draws[0].t)/1000),
      rafMs:stats(frames.map(f=>f.raf)),
      drawIntervalMs:stats(draws.slice(1).map((f,i)=>f.t-draws[i].t)),
      physicsPerFrameMs:stats(frames.map(f=>f.physics)),syncMs:stats(draws.map(f=>f.sync)),
      drawSubmitMs:stats(draws.map(f=>f.render)),updateUiMs:stats(frames.map(f=>f.ui).filter(v=>v>0)),
      otherMs:stats(frames.map(f=>f.other)),backlogSeconds:frames.at(-1).backlog,
    };
    results.push({key,chart,ready,...run,aggregates});
    console.log(JSON.stringify({key,chart,device:run.device,aggregates}));
  }
  await writeFile(join(output,name+'.json'),JSON.stringify({base,headless,realWindow,width,height,variant,duration,warmSteps,
    graphics:{devices:deviceInfo.gpu.devices,status:deviceInfo.gpu.featureStatus},results},null,2)+'\n');
} finally {await browser.close();}
