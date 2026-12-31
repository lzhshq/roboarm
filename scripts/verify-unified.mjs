import {chromium} from '@playwright/test';
import {mkdir, readFile, writeFile} from 'node:fs/promises';
import {join} from 'node:path';
import assert from 'node:assert/strict';

const destination = process.env.EVIDENCE_DIR ?? 'evidence/统一平台';
const base = process.env.BASE_URL ?? 'http://localhost:5173';
await mkdir(destination, {recursive:true});
const save = (name, value) => writeFile(join(destination,name), JSON.stringify(value,null,2)+'\n');
const browser = await chromium.launch({
  executablePath:process.env.CHROME_PATH ?? '/usr/bin/google-chrome',
  headless:true,
  args:['--no-sandbox','--use-angle=swiftshader','--enable-unsafe-swiftshader'],
});
try {
  const page = await browser.newPage({viewport:{width:1440,height:900}, acceptDownloads:true});
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  await page.goto(base+'/fr3-model.html?test#id-fourier');
  await page.waitForFunction(() => !!window.__platform);
  const result = await page.evaluate(async () => {
    const p = window.__platform;
    const initial = p.state();
    p.advance(6123);
    const before = p.state();
    await p.navigate('joint-impedance');
    p.startCompare();
    p.setRunning(false);
    p.advance(7000);
    const {A,B,complete} = p.runtime.pair;
    const pair = {complete,A:A.result,B:B.result};
    await p.navigate('id-fourier');
    const returned = p.state();
    p.advance(13877);
    const session = p.identification;
    const differences = p.compareUninterruptedCapture();
    const capture = {size:session.capture.size,count:session.capture.count};

    await p.navigate('id-friction');
    p.advance(137);
    const sweepStatus = () => ({time:session.ensureSweep().time,pairs:session.ensureSweep().pairs.length});
    const sweepBefore = sweepStatus();
    await p.navigate('gravity');
    p.advance(100);
    await p.navigate('id-friction');
    const sweepAfter = sweepStatus();
    session.completeAll();
    const friction = session.sweeps.map(sweep => sweep.model);

    const switches = [];
    const keys = ['joint-control','gravity','joint-impedance','id-fourier','id-friction','id-fit','id-validation','id-measured'];
    for (let i = 0; i < 20; i++) {
      await p.navigate(keys[i % keys.length]);
      switches.push(p.state());
    }
    await p.navigate('gravity');
    document.querySelector('#reset').click();
    const gravityReset = p.state();
    await p.navigate('id-fit');
    return {initial,before,returned,pair,capture,differences,sweepBefore,sweepAfter,friction,switches,gravityReset,health:await session.health()};
  });
  await save('switching.json',result);
  assert.equal(result.returned.capture.size,6123);
  assert.equal(result.returned.running,false);
  assert.equal(result.capture.size,20000);
  assert.equal(result.capture.count,111762);
  assert.ok(result.differences.every(v=>v===0));
  assert.deepEqual(result.sweepBefore,result.sweepAfter);
  assert.ok(result.switches.every(state=>state.canvasCount===1&&state.navigationEntries===1&&!state.running));
  assert.ok(result.switches.every(state=>JSON.stringify(state.camera)===JSON.stringify(result.initial.camera)));
  assert.deepEqual(result.gravityReset.capture,result.capture);
  assert.equal(result.gravityReset.sessions.gravity.tick,0);
  assert.equal(result.friction.length,7);
  assert.equal(result.health,true);
  console.log('switching and uninterrupted capture',JSON.stringify({capture:result.capture,differences:result.differences,switches:result.switches.length}));

  // Simulate a lost connection in this browser only. A successful retry below uses the same buffer and real service.
  const fitUrl = base+'/fit';
  const healthUrl = base+'/health';
  const unavailable = route => route.abort('connectionrefused');
  await page.route(fitUrl,unavailable);
  await page.route(healthUrl,unavailable);
  const lost = await page.evaluate(async()=>{
    const session = window.__platform.identification;
    const buffer = session.capture.values;
    const connected = await session.health();
    await session.solve('linear');
    return {connected,error:session.error,size:session.capture.size,sameBuffer:buffer===session.capture.values};
  });
  assert.equal(lost.connected,false);
  assert.match(lost.error,/计算服务/);
  assert.equal(lost.size,20000);
  assert.equal(lost.sameBuffer,true);
  await page.evaluate(async()=>{
    const p=window.__platform;
    await p.navigate('gravity');
    p.advance(17);
  });
  assert.equal(await page.evaluate(()=>window.__platform.runtime.tick),17);
  await page.unroute(fitUrl,unavailable);
  await page.unroute(healthUrl,unavailable);
  await page.evaluate(()=>window.__platform.navigate('id-fit'));

  const fits = {};
  for (const kind of ['linear','two','validate']) {
    console.log('solve',kind);
    await page.evaluate(kind=>{window.__verificationSolve=window.__platform.identification.solve(kind)},kind);
    await page.waitForFunction(()=>!window.__platform.identification.busy,null,{timeout:120000});
    const response = await page.evaluate(kind=>{
      const session = window.__platform.identification;
      return {error:session.error,result:kind==='validate'?session.validation:session.fits[kind]};
    },kind);
    await save(kind+'.json',response);
    assert.equal(response.error,'');
    assert.ok(response.result);
    if (kind==='validate') {
      assert.equal(response.result.scores.length,96);
      console.log('validation rows',response.result.scores.length);
    } else {
      fits[kind] = response.result;
      assert.equal(response.result.info.solver_status,'optimal');
      assert.equal(response.result.info.sample_count,111762);
      console.log(kind,JSON.stringify(response.result.info));
    }
  }

  await page.evaluate(()=>window.__platform.navigate('id-validation'));
  await page.getByLabel('验证方式').selectOption('same_state_low_sliding');
  await page.getByLabel('记录回看时刻').press('End');
  const index = await page.getByLabel('记录回看时刻').inputValue();
  await page.evaluate(async()=>{
    const p = window.__platform;
    await p.navigate('gravity');
    await p.navigate('id-validation');
  });
  assert.equal(await page.getByLabel('验证方式').inputValue(),'same_state_low_sliding');
  assert.equal(await page.getByLabel('记录回看时刻').inputValue(),index);
  await page.getByRole('button',{name:'七轴与全部 96 行统计'}).click();
  assert.equal(await page.locator('#report tbody tr').count(),96);
  await page.getByRole('button',{name:'关闭报告'}).click();
  await page.screenshot({path:join(destination,'automated-validation.png')});
  const downloaded = page.waitForEvent('download');
  await page.getByRole('button',{name:'导出本轮 JSON'}).click();
  const report = JSON.parse(await readFile(await (await downloaded).path(),'utf8'));
  assert.equal(report.steps,20000);
  assert.equal(report.capture.length,700000);
  assert.equal(report.validation.scores.length,96);
  assert.equal(report.friction_version,'fr3-stribeck-v1');

  const asBytes = values => Buffer.from(Float64Array.from(values).buffer);
  const fitHeaders = friction => ({Origin:base,'Content-Type':'application/octet-stream',
    'X-Fit':JSON.stringify({kind:'two',friction})});
  const cacheMiss = await page.request.post(base+'/validate',{headers:{Origin:base},data:{linear:'expired',two:'expired'}});
  assert.equal(cacheMiss.status(),422);
  assert.match((await cacheMiss.json()).error,/缓存/);
  const sixAxes = await page.request.post(fitUrl,{
    headers:fitHeaders(fits.two.friction.slice(0,6)), data:asBytes(report.capture),
  });
  assert.equal(sixAxes.status(),422);
  assert.match((await sixAxes.json()).error,/七个关节/);
  // A new training record with an adjusted motor sample must not mix with the original fit.
  const alternative = report.capture.slice();
  alternative[21] += 0.001;
  const otherFit = await page.request.post(fitUrl, {
    headers:fitHeaders(fits.two.friction), data:asBytes(alternative), timeout:120000,
  });
  assert.equal(otherFit.status(),200);
  const other = await otherFit.json();
  assert.notEqual(other.capture, fits.linear.capture);
  const mismatch = await page.request.post(base+'/validate', {headers:{Origin:base},
    data:{linear:fits.linear.id,two:other.id}});
  assert.equal(mismatch.status(),422);
  assert.match((await mismatch.json()).error,/相同的傅里叶采集记录/);

  // Replay a previously successful response after restarting acquisition while it is in flight.
  let resolveRequest;
  const inFlight = new Promise(resolve=>{resolveRequest=resolve;});
  let sendResponse;
  const releaseResponse = new Promise(resolve=>{sendResponse=resolve;});
  await page.route(fitUrl,async route=>{
    resolveRequest();
    await releaseResponse;
    await route.fulfill({json:fits.linear});
  });
  await page.getByRole('button',{name:'前往参数集辨识 →'}).click();
  await page.getByRole('button',{name:'运行联合线性辨识'}).click();
  await inFlight;
  await page.evaluate(()=>window.__platform.navigate('id-fourier'));
  await page.getByRole('button',{name:'复位仿真',exact:true}).click();
  sendResponse();
  await page.waitForFunction(()=>!window.__platform.identification.busy);
  const invalidated = await page.evaluate(()=>({
    active:window.__platform.state().active,
    capture:window.__platform.identification.capture.size,
    fitCount:Object.keys(window.__platform.identification.fits).length,
  }));
  assert.deepEqual(invalidated,{active:'id-fourier',capture:0,fitCount:0});
  await save('service-and-export.json',{lost,invalidated,cursor:index,
    exported:{steps:report.steps,values:report.capture.length,validationRows:report.validation.scores.length},
    invalidRequests:{stale:{status:cacheMiss.status(),body:await cacheMiss.json()},sixAxes:{status:sixAxes.status(),body:await sixAxes.json()},
      mismatch:{status:mismatch.status(),body:await mismatch.json()}}});
  assert.deepEqual(errors,[]);
  console.log('service loss/recovery, stale fit invalidation, export, 96-row table, replay persistence passed');
} finally {
  await browser.close();
}
