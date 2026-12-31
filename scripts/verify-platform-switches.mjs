import {chromium} from '@playwright/test';
import assert from 'node:assert/strict';
import {mkdir,writeFile} from 'node:fs/promises';
import {join} from 'node:path';
import {frictionBounds} from '../simulator/friction.js';

const base=process.env.BASE_URL??'http://localhost:5173';
const out=process.env.EVIDENCE_DIR??'evidence/前端统一/regression/dev';
const keys=['joint-control','gravity','joint-impedance','id-fourier','id-friction','id-fit','id-validation','id-measured'];
const browser=await chromium.launch({executablePath:process.env.CHROME_PATH??'/usr/bin/google-chrome',
  args:['--no-sandbox','--use-angle=swiftshader','--enable-unsafe-swiftshader']});
try {
  const page=await browser.newPage({viewport:{width:1280,height:720}});
  await page.goto(base+'/fr3-model.html?test#joint-control');
  await page.waitForFunction(()=>!!window.__platform);
  const route=async key=>{
    await page.evaluate(key=>__platform.navigate(key),key);
    await page.waitForFunction(key=>document.body.dataset.experiment===key,key);
  };
  for (const key of keys) await route(key);
  await route('gravity');
  await page.locator('#alpha').selectOption('0');
  await page.evaluate(()=>__platform.advance(210));
  await route('id-fourier');
  await page.evaluate(()=>__platform.advance(100));
  await route('id-friction');
  await page.evaluate(()=>__platform.advance(111));
  await route('id-measured');
  const cdp=await page.context().newCDPSession(page);
  const sample=async()=>{
    await cdp.send('HeapProfiler.collectGarbage');
    return {...await cdp.send('Memory.getDOMCounters'),...await cdp.send('Runtime.getHeapUsage')};
  };
  const memory=[await sample()];
  const getState=()=>page.evaluate(()=>__platform.state());
  const before=await getState();let maxBoundError=0;
  for(let i=0;i<20;i++){
    const state=await page.evaluate(async keys=>{
      for(const key of keys) await __platform.navigate(key);
      return __platform.state();
    },keys);
    assert.equal(state.canvasCount,1);
    assert.equal(state.navigationEntries,1);
    assert.equal(state.running,false);
    assert.deepEqual(state.camera,before.camera);
    assert.deepEqual(state.sessions,before.sessions);
    assert.deepEqual(state.capture,before.capture);

    await route('gravity');
    const {bounds,velocity}=await page.evaluate(()=>({bounds: Array.from(__platform.plant.model.dof_frictionloss),
      velocity:Array.from(__platform.plant.data.qvel)}));
    const expected=frictionBounds(velocity);
    maxBoundError=Math.max(maxBoundError,...bounds.map((value,j)=>Math.abs(value-expected[j])));
    await route('id-measured');
    if((i+1)%5===0) memory.push(await sample());
  }
  assert.ok(maxBoundError<1e-12);
  assert.equal(memory.at(-1).documents,memory[0].documents);
  assert.ok(memory.at(-1).jsEventListeners<=memory[0].jsEventListeners,JSON.stringify(memory));

  // At the same origin, back and forward revisit all eight screens without creating a navigation entry.
  await route('id-measured');
  for(const key of keys) await route(key);
  for(const key of keys.slice(0,-1).reverse()){
    await page.goBack();
    await page.waitForFunction(key=>document.body.dataset.experiment===key,key);
  }
  for(const key of keys.slice(1)){
    await page.goForward();
    await page.waitForFunction(key=>document.body.dataset.experiment===key,key);
  }
  assert.equal((await getState()).navigationEntries,1);
  const disconnected=await browser.newPage({viewport:{width:1280,height:720}});
  await disconnected.route(base+'/health',request=>request.abort('connectionrefused'));
  await disconnected.goto(base+'/fr3-model.html?test#id-fourier');
  await disconnected.waitForFunction(()=>!!window.__platform);
  await disconnected.getByText('本轮数据与服务',{exact:true}).click();
  await disconnected.getByText(/计算服务未连接/).waitFor({state:'visible'});
  await disconnected.getByRole('button',{name:'单步',exact:true}).click();
  const offlineAcquisitionSteps=await disconnected.evaluate(()=>__platform.state().capture.size);
  assert.equal(offlineAcquisitionSteps,1);
  const result={base,rounds:20,experimentKeys:keys,history:true,maxBoundError,memory,offlineAcquisitionSteps};
  await mkdir(out,{recursive:true});
  await writeFile(join(out,'platform-switches.json'),JSON.stringify(result,null,2)+'\n');
  console.log(JSON.stringify(result));
} finally {
  await browser.close();
}
