import assert from 'node:assert/strict';
import {mkdir,writeFile} from 'node:fs/promises';
import {join} from 'node:path';
import {chromium} from '@playwright/test';

const output=process.env.EVIDENCE_DIR??'evidence/P4';
const base=process.env.BASE_URL??'http://localhost:4173';
const browser=await chromium.launch({headless:false,executablePath:process.env.CHROME_PATH??'/usr/bin/google-chrome',
  args:['--ozone-platform=wayland']});
try{
  await mkdir(output,{recursive:true});
  for(const [width,height,kind] of [[1530,830,'free'],[1530,830,'elastic'],[360,800,'elastic']]){
    const ctx=await browser.newContext({viewport:{width,height},deviceScaleFactor:2});
    try{
      const page=await ctx.newPage();
      await page.goto(base+'/fr3-model.html?p3-measure=detail#admittance-controllers');
      await page.bringToFront();
      await page.locator('#p4-'+kind).click({timeout:25000});
      await page.locator('#p4-run').click();
      if(width<=960)await page.locator('#data').click();
      const metrics=JSON.parse(await page.locator('#p2-measurement').textContent({timeout:130000}));
      for(const [k,v] of Object.entries({reason:'complete',trial:'compliance-pair-'+kind,total_ticks:7000,sim_s:7}))assert.equal(metrics[k],v);
      const readout=await page.locator('#p4-readout').innerText();
      assert.match(readout,/游标 · 力 1\.500 s/);
      assert.match(readout,kind==='elastic'?/B 20\.475 mm · 反 -3\.29 \/ 合 -3\.29 N/:/B 27\.373 mm · 反 0\.00 \/ 合 0\.00 N/);
      const prefix=join(output,`headed-${kind}-${width}x${height}`);
      await page.screenshot({path:prefix+'.png',scale:'css'});
      await writeFile(prefix+'.json',JSON.stringify({metrics,readout},null,2)+'\n');
      console.log(JSON.stringify({kind,css:metrics.css,buffer:metrics.buffer,gpu:metrics.renderer,context:metrics.context,
        wall_s:metrics.elapsed_s,fps:metrics.draw_fps,raf_ms:metrics.callback.median_ms,draw_ms:metrics.median_draw_ms,
        work_p95_ms:metrics.frame_work.p95_ms,timer_median_ms:metrics.timer.median_ms}));
    }finally{await ctx.close();}
  }
}finally{await browser.close();}
