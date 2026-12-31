import {chromium} from '@playwright/test';
import {mkdir,writeFile} from 'node:fs/promises';
import assert from 'node:assert/strict';

const output=process.env.EVIDENCE_DIR??'evidence/P2.3';
const base=process.env.BASE_URL??'http://localhost:4173';
const desktop=(process.env.ATTITUDE_DESKTOP??'1530x830').split('x').map(Number);
const browser=await chromium.launch({headless:false,executablePath:process.env.CHROME_PATH??'/usr/bin/google-chrome',
  args:['--ozone-platform=wayland']});
try{
  await mkdir(output,{recursive:true});
  for(const [width,height] of [desktop,[360,800]]){
    const ctx=await browser.newContext({viewport:{width,height},deviceScaleFactor:2});
    try {
      const page=await ctx.newPage();
      await page.goto(base+'/fr3-model.html?p2-measure=detail#cartesian-impedance');
      await page.locator('#p2-attitude-mode').click({timeout:25000});await page.bringToFront();
      const read=async()=>JSON.parse(await page.locator('#p2-measurement').textContent({timeout:30000}));
      await page.locator('#p2-measure-idle').click();
      const idle=await read();assert.equal(idle.reason,'idle-window-complete');
      await page.locator('#p2-pure-couple').click();
      if(width<=960)await page.locator('#data').click();
      const run=await read();assert.equal(run.reason,'complete');assert.equal(run.ticks,3500);
      await writeFile(output+`/hardware-${width}x${height}.json`,JSON.stringify({idle,run},null,2)+'\n');
      console.log(JSON.stringify({css:run.css,buffer:run.buffer,gpu:run.renderer,
        idle:{raf:idle.callback.median_ms,frameP95:idle.frame_work.p95_ms,timer:idle.timer.median_ms},
        run:{elapsed:run.elapsed_s,fps:run.draw_fps,raf:run.callback.median_ms,frameP95:run.frame_work.p95_ms,timer:run.timer.median_ms}}));
    }finally{await ctx.close();}
  }
}finally{await browser.close();}
