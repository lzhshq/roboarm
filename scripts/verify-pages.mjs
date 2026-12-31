import assert from 'node:assert/strict';
import {mkdir} from 'node:fs/promises';
import {join} from 'node:path';
import {chromium} from '@playwright/test';

const base=new URL(process.env.PAGES_URL??'http://127.0.0.1:4188/roboarm/');
assert.ok(base.pathname.endsWith('/'));
const dir=process.env.EVIDENCE_DIR??'evidence/pages';
await mkdir(dir,{recursive:true});
const browser=await chromium.launch({executablePath:process.env.CHROME_PATH??'/usr/bin/google-chrome',
  args:['--no-sandbox','--use-angle=swiftshader','--enable-unsafe-swiftshader']});
try {
  const page=await browser.newPage({viewport:{width:1440,height:900}});
  const failures=[], requests=[], fontsBlocked=new Set(), assets=new Set();
  const optionalFont=u=>["fonts.googleapis.com","fonts.gstatic.com"].includes(new URL(u).hostname);
  // The original design may ask for Google Fonts. Verify that it works with system fonts alone.
  await page.route(/^https:\/\/fonts\.(?:googleapis|gstatic)\.com\//,r=>{
    fontsBlocked.add(r.request().url());
    return r.abort("internetdisconnected");
  });
  page.on('pageerror',e=>failures.push(e.message));
  page.on('request',r=>{
    const url=new URL(r.url());
    if (optionalFont(url.href)) return;
    if (url.protocol.startsWith('http')) {
      if(url.origin!==base.origin||!url.pathname.startsWith(base.pathname))failures.push('unexpected request '+url.href);
      requests.push(url.pathname.slice(base.pathname.length));
    }
  });
  page.on('requestfailed',r=>{if(!optionalFont(r.url())&&r.failure()?.errorText!=='net::ERR_ABORTED')failures.push(r.url()+': '+r.failure()?.errorText);});
  page.on('response',r=>{
    if(!r.ok()&&r.status()!==304)failures.push(r.status()+' '+r.url());
    const path=new URL(r.url()).pathname;
    if(/\.(wasm|xml|obj|stl|mp4)$/.test(path))assets.add(path);
  });
  const url=path=>new URL(path,base).href;
  const load=async(path,key)=>{await page.goto(url(path));await page.waitForFunction(k=>window.__platform?.state().active===k&&!__platform.state().loading,key,{timeout:45000});};
  await load('?test#joint-control','joint-control');
  const step0=await page.locator('#time').innerText();
  await page.getByRole('button',{name:'单步',exact:true}).click();
  assert.equal(step0,'0.000 s');assert.equal(await page.locator('#time').innerText(),'0.002 s');
  await page.evaluate(()=>__platform.navigate('id-fourier'));
  await page.evaluate(()=>__platform.advance(6123));
  await page.evaluate(()=>__platform.navigate('joint-impedance'));
  await page.evaluate(()=>__platform.advance(100));
  await page.evaluate(()=>__platform.navigate('id-fourier'));
  assert.equal(await page.evaluate(()=>__platform.identification.capture.size),6123);
  await page.evaluate(()=>__platform.advance(13877));
  assert.equal(await page.evaluate(()=>__platform.identification.capture.size),20000);
  assert.equal(await page.evaluate(()=>__platform.state().canvasCount),1);
  assert.equal(await page.evaluate(()=>__platform.state().navigationEntries),1);
  await page.evaluate(()=>__platform.navigate('id-friction'));
  await page.locator('#id-finish-all').click();
  assert.equal(await page.evaluate(()=>__platform.identification.completeSweeps),7);
  await page.evaluate(()=>__platform.navigate('id-fit'));
  assert.match(await page.locator('#id-controls').innerText(),/在线静态版/);
  assert.ok(await page.locator('#id-compute').isDisabled());
  await page.evaluate(()=>__platform.navigate('id-validation'));
  assert.ok(await page.locator('#id-validate').isDisabled());
  assert.equal(new URL(page.url()).pathname,base.pathname);
  await page.reload();
  await page.waitForFunction(()=>window.__platform?.state().active==='id-validation'&&!__platform.state().loading);
  await load('fr3-model.html?test#admittance-controllers','admittance-controllers');
  await page.locator('#p4-elastic').click();
  await page.locator('#p4-run').press('Enter');
  await page.getByRole('button',{name:'暂停仿真',exact:true}).press('Enter');
  await page.evaluate(()=>{__platform.advance(3500-__platform.runtime.tick);__platform.advance(3500);});
  assert.match(await page.locator('#p4-readout').innerText(),/B 20\.475 mm · 反 -3\.29 \/ 合 -3\.29 N/);
  await page.screenshot({path:join(dir,'pages-p4.png')});
  await page.goto(url('#roadmap'));
  await page.waitForURL(url('legacy/#roadmap'));
  assert.ok(await page.locator('#roadmap').isVisible());
  await page.screenshot({path:join(dir,'legacy-home.png')});
  await page.locator('#unit-01 a').click();
  await page.locator('#joint-controls input[type=range]').first().waitFor({timeout:45000});
  assert.equal(await page.locator('#joint-controls input[type=range]').count(),7);
  assert.match(new URL(page.url()).pathname,/\/legacy\/fr3-model\.html$/);
  for(const path of ['fr3-identification.html','parameter-identification.html','identifiability.html','fr3-joint-legacy.html','fr3-torque.html','webgl-check.html']){
    const response=await page.request.get(url(path));
    assert.equal(response.status(),200,path);
  }
  assert.ok([...assets].some(p=>p.endsWith('.wasm')&&!p.includes('/legacy/')));
  assert.ok([...assets].some(p=>p.endsWith('.wasm')&&p.includes('/legacy/')));
  assert.ok([...assets].some(p=>p.endsWith('.obj')&&p.includes('/legacy/')));
  assert.ok([...assets].some(p=>/fr3-torque\.xml$/.test(p)));
  assert.ok(requests.every(p=>!/(^|\/)(health|fit|validate)$/.test(p)));
  assert.deepEqual(failures,[]);
  console.log(JSON.stringify({base:base.href,steps:20000,sweptAxes:7,pairTicks:7000,olderJoints:7,resources:assets.size,optionalFontsBlocked:fontsBlocked.size,failureCount:0}));
}finally{await browser.close();}
