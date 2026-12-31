import assert from 'node:assert/strict';
import {mkdir,writeFile} from 'node:fs/promises';
import {join} from 'node:path';
import {chromium} from '@playwright/test';

const output=process.env.EVIDENCE_DIR??'evidence/P3.3';
const base=process.env.BASE_URL??'http://localhost:4173';
const browser=await chromium.launch({headless:false,executablePath:process.env.CHROME_PATH??'/usr/bin/google-chrome',
  args:['--ozone-platform=wayland']});
try {
  await mkdir(output,{recursive:true});
  for (const [width,height] of [[1530,830],[360,800]]){
    const ctx=await browser.newContext({viewport:{width,height},deviceScaleFactor:2});
    try {
      const page=await ctx.newPage();
      await page.goto(base+'/fr3-model.html?p3-measure=detail#admittance-contact');
      await page.bringToFront();
      await page.locator('#p3-contact-run').click({timeout:25000});
      if(width<=960)await page.locator('#data').click();
      const metrics=JSON.parse(await page.locator('#p2-measurement').textContent({timeout:90000}));
      const spec={reason:'complete',trial:'admittance-contact-elastic',total_ticks:3500,sim_s:3.5};
      for(const [key,value] of Object.entries(spec))assert.equal(metrics[key],value);
      await page.locator('#p3-contact-release').click();
      const readout=await page.locator('#p3-contact-readout').innerText();
      assert.match(readout,/游标 · 1\.500 s.*反 -3\.29.*步前压入 5\.476 mm/);
      await page.screenshot({path:join(output,`headed-${width}x${height}-release.png`),scale:'css'});
      await writeFile(join(output,`headed-${width}x${height}.json`),JSON.stringify({metrics,readout},null,2)+'\n');
      console.log(JSON.stringify({css:metrics.css,buffer:metrics.buffer,gpu:metrics.renderer,context:metrics.context,
        wall_s:metrics.elapsed_s,fps:metrics.draw_fps,raf_ms:metrics.callback.median_ms,draw_ms:metrics.median_draw_ms,
        work_p95_ms:metrics.frame_work.p95_ms,timer_median_ms:metrics.timer.median_ms}));
    } finally {await ctx.close();}
  }
} finally {await browser.close();}
