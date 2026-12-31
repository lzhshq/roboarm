import assert from 'node:assert/strict';
import {mkdir,writeFile} from 'node:fs/promises';
import {join} from 'node:path';
import {chromium} from '@playwright/test';

const output=process.env.EVIDENCE_DIR??'evidence/P3.2';
const base=process.env.BASE_URL??'http://localhost:4173';
const browser=await chromium.launch({headless:false,executablePath:process.env.CHROME_PATH??'/usr/bin/google-chrome',
  args:['--ozone-platform=wayland']});
try {
  await mkdir(output,{recursive:true});
  for (const {width,height,kind} of [{width:1530,height:830,kind:'mass'},{width:360,height:800,kind:'damping'}]){
    const ctx=await browser.newContext({viewport:{width,height},deviceScaleFactor:2});
    try {
      const page=await ctx.newPage();
      await page.goto(base+'/fr3-model.html?p3-measure=detail#admittance-compare');
      await page.bringToFront();
      await page.locator('#p3-ab-'+kind).click({timeout:25000});
      await page.locator('#p3-ab-run').click();
      if(width<=960)await page.locator('#data').click();
      const data=JSON.parse(await page.locator('#p2-measurement').textContent({timeout:130000}));
      assert.equal(data.reason,'complete');
      assert.equal(data.trial,'admittance-compare-'+kind);
      assert.equal(data.ticks,3500);
      assert.equal(data.total_ticks,7000);
      assert.equal(data.sim_s,7);
      const phase=await page.locator('#p3-ab-phase').textContent();
      const readout=await page.locator('#p3-ab-readout').textContent();
      const result=await page.locator('#p3-ab-result').textContent();
      assert.equal(phase,'A/B 完成');
      assert.match(readout,kind==='mass'?/B 1\.055 mm/:/B 1\.142 mm/);
      await writeFile(join(output,`headed-${kind}-${width}x${height}.json`),
        JSON.stringify({metrics:data,phase,readout,result},null,2)+'\n');
      console.log(JSON.stringify({kind,css:data.css,buffer:data.buffer,gpu:data.renderer,context:data.context,
        wall_s:data.elapsed_s,sim_s:data.sim_s,fps:data.draw_fps,raf_ms:data.callback.median_ms,draw_ms:data.median_draw_ms,
        work_p95_ms:data.frame_work.p95_ms,timer_median_ms:data.timer.median_ms}));
    } finally {await ctx.close();}
  }
} finally {await browser.close();}
