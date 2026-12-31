import assert from 'node:assert/strict';
import {mkdir,writeFile} from 'node:fs/promises';
import {chromium} from '@playwright/test';

const output=process.env.EVIDENCE_DIR??'evidence/P3.1';
const base=process.env.BASE_URL??'http://localhost:4173';
const browser=await chromium.launch({headless:false,executablePath:process.env.CHROME_PATH??'/usr/bin/google-chrome',
  args:['--ozone-platform=wayland']});
try{
  await mkdir(output,{recursive:true});
  for(const [width,height] of [[1530,886],[360,800]]){
    const ctx=await browser.newContext({viewport:{width,height},deviceScaleFactor:2});
    try{
      const page=await ctx.newPage();
      await page.goto(base+'/fr3-model.html?p3-measure=detail#admittance');
      await page.bringToFront();
      await page.locator('#p3-push').click({timeout:25000});
      if(width<=960)await page.locator('#data').click();
      const data=JSON.parse(await page.locator('#p2-measurement').textContent({timeout:60000}));
      assert.equal(data.reason,'complete');assert.equal(data.ticks,3500);assert.equal(data.trial,'admittance-default');
      await writeFile(output+`/hardware-${width}x${height}.json`,JSON.stringify(data,null,2)+'\n');
      console.log(JSON.stringify({css:data.css,buffer:data.buffer,gpu:data.renderer,context:data.context,
        wall_s:data.elapsed_s,sim_s:data.sim_s,fps:data.draw_fps,raf_ms:data.callback.median_ms,draw_ms:data.median_draw_ms,
        work_p95_ms:data.frame_work.p95_ms,timer_p95_ms:data.timer.p95_ms}));
    }finally{await ctx.close();}
  }
}finally{await browser.close();}
