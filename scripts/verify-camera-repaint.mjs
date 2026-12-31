import assert from 'node:assert/strict';
import {mkdir,writeFile} from 'node:fs/promises';
import {join} from 'node:path';
import {chromium} from '@playwright/test';

const base=process.env.BASE_URL??'http://localhost:5173';
const reference=process.env.REFERENCE_URL??'http://localhost:5179/';
const dir=process.env.EVIDENCE_DIR??'evidence/前端统一/performance/camera';
const label=process.env.CHECK_LABEL??'after';
const viewport={width:1440,height:900};
const browser=await chromium.launch({executablePath:process.env.CHROME_PATH??'/usr/bin/google-chrome',
  args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
const records=[];
try {
  await mkdir(dir,{recursive:true});
  for(const [name,url] of [['reference',reference],['joint-control',base+'/fr3-model.html?test#joint-control'],
    ['fourier',base+'/fr3-model.html?test#id-fourier']]){
    const page=await browser.newPage({viewport,reducedMotion:'reduce'});
    // One clear of the depth buffer per Three.js render of these unshadowed scenes.
    await page.addInitScript(()=>{
      window.renderTimes=[];
      const clear=WebGL2RenderingContext.prototype.clear;
      WebGL2RenderingContext.prototype.clear=function(mask){
        if(mask&this.DEPTH_BUFFER_BIT)window.renderTimes.push(performance.now());
        return clear.call(this,mask);
      };
    });
    await page.goto(url);
    const prototype=name==='reference';
    const canvas=page.locator(prototype?'#stage canvas':'#viewport canvas');
    await page.waitForFunction(prototype=>window.renderTimes.length&&
      (prototype?document.querySelector('#loading').hidden:!!window.__platform),prototype,{timeout:12000});
    assert.ok(await canvas.isVisible());
    const sample=()=>page.evaluate(prototype=>({count:window.renderTimes.length,
      camera:prototype?null:__platform.state().camera.position,
      time:document.querySelector(prototype?'#clock':'#time').textContent}),prototype);
    const clip={x:525,y:230,width:500,height:435};
    const still=phase=>page.screenshot({clip,path:join(dir,`${label}-${name}-${phase}.png`)});
    await page.waitForTimeout(350);
    const wheelBefore=await sample();
    await page.mouse.move(720,200);
    await page.mouse.wheel(0,-300);
    await page.waitForTimeout(400);
    const zoomed=await sample();
    await page.locator(prototype?'#home':'#reset-view').click();
    await page.waitForTimeout(350);
    await still('initial');
    await page.mouse.move(720,200);
    await page.mouse.down();
    const before=await sample();
    for(let j=1;j<=12;j++) {
      await page.mouse.move(720+j*9,200+j*2);
      await page.waitForTimeout(32);
    }
    const held=await sample();
    await still('held');
    await page.mouse.up();
    await page.waitForTimeout(450);
    const released=await sample();
    await still('released');
    const result={name,wheelBefore,zoomed,before,held,released,drawWhileHeld:held.count-before.count,
      drawOnWheel:zoomed.count-wheelBefore.count};
    if(!prototype) {
      assert.notDeepEqual(held.camera,before.camera,'drag must genuinely move the camera');
      assert.notDeepEqual(zoomed.camera,wheelBefore.camera,'wheel must genuinely move the camera');
    }
    assert.equal(wheelBefore.time,released.time,'paused camera gestures must not advance simulation');
    records.push(result);
    console.log(JSON.stringify(result));
    await page.close();
  }
  await writeFile(join(dir,`${label}.json`),JSON.stringify(records,null,2)+'\n');
  for(const {name,drawWhileHeld,drawOnWheel} of records){
    assert.ok(drawWhileHeld>3&&drawOnWheel>0,`${name}: camera moved but render did not follow (drag=${drawWhileHeld}, wheel=${drawOnWheel})`);
  }
} finally {
  await browser.close();
}
