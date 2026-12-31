import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {mkdir,readFile,writeFile} from 'node:fs/promises';
import {gzipSync,gunzipSync} from 'node:zlib';
import loadMujoco from '@mujoco/mujoco';
import {createPlant} from '../simulator/stribeck-plant.js';
import {AdmittanceCompareRuntime} from '../browser-check/src/admittance-compare-runtime.js';

const root=new URL('../browser-check/public/',import.meta.url),out=new URL('../evidence/P3.2/',import.meta.url);
await mkdir(out,{recursive:true});
const xml=await readFile(new URL('fr3-torque.xml',root),'utf8'),mujoco=await loadMujoco();
const plant=await createPlant(mujoco,xml,n=>readFile(new URL('assets/'+n,root)),
  JSON.parse(await readFile(new URL('fr3-torque-verification.json',root))));
const rt=new AdmittanceCompareRuntime(plant);
rt.modelHash=createHash('sha256').update(xml).digest('hex');
const oldRows={};
for(const f of ['default','mass','damping'])oldRows[f]=JSON.parse(gunzipSync(
  await readFile(new URL('../evidence/P3.1/'+f+'.json.gz',import.meta.url)))).rows;
const close=(a,b,eps=1e-10)=>assert.ok(Math.abs(a-b)<eps,`${a} vs ${b}`);
const near=(a,b)=>{assert.equal(a.length,b.length);a.forEach((v,i)=>close(v,b[i]));};
const capture=(name,data)=>writeFile(new URL(name+'.json.gz',out),gzipSync(JSON.stringify(data)));
const results={};
for(const kind of ['mass','damping']){
  rt.startComparison(kind);
  for(let i=0;i<7000;i++){
    if(i===3500){assert.equal(rt.tick,0);assert.equal(rt.script.phase,'B');assert.equal(rt.comparison.A.rows.length,3500);}
    rt.step();
  }
  const {A,B,status,sharedInput}=rt.comparison;
  assert.equal(status,'complete');assert.ok(sharedInput);
  assert.deepEqual(A.initial,B.initial);assert.deepEqual(A.settings,B.settings);
  assert.deepEqual(A.friction_config,B.friction_config);assert.equal(A.model_sha256,B.model_sha256);
  assert.deepEqual(Object.keys(A.outer).filter(k=>A.outer[k]!==B.outer[k]),['preset',kind==='mass'?'M':'B']);
  for(const [name,group] of [['A',A],['B',B]]){
    assert.equal(group.rows.length,3500);assert.equal(group.result.saturated_steps,0);
    for(const [i,row] of group.rows.entries()){
      const baseline=oldRows[group.outer.preset][i];
      const force=i>=500&&i<1500?10:0;
      assert.deepEqual(row.F,[force,0,0]);assert.equal(row.reference.f,force);
      for(const k of ['v','q','p','Rd','delayed','motor','ext'])near(row[k],baseline[k]);
      close(row.reference.x,baseline.reference.x);
    }
    const rows=group.rows;
    const peak=key=>rows.reduce((p,r)=>Math.abs(r.reference[key])>Math.abs(p.reference[key])?r:p);
    for(const [key,check] of [['x','referencePeak'],['actual','actualPeak']]){
      close(group.samples[check].mm,1000*peak(key).reference[key]);close(group.samples[check].time_s,peak(key).time);
    }
    close(group.samples.after100.actual_mm,1000*rows[599].reference.actual);
    close(group.samples.release.reference_mm,1000*rows[1499].reference.x);
    close(group.samples.tail.actual_mm,5*rows.slice(-200).reduce((sum,r)=>sum+r.reference.actual,0));
    close(group.result.reference_speed_peak_mm_s,1000*Math.abs(peak('v').reference.v));
    await capture(kind+'-'+name,group);
  }
  results[kind]={status,sharedInput,A:{...A.samples,metrics:A.result},B:{...B.samples,metrics:B.result}};
}
for(const [kind,expected] of [['mass','aborted'],['damping','fault']]){
  rt.startComparison(kind);
  for(let i=0;i<4201;i++)rt.step();
  const before=rt.record();
  if(expected==='aborted')rt.stop();
  else{
    rt.reference={x:.050005,v:.24};
    assert.throws(()=>rt.step(),/导纳参考位移/);
  }
  const c=rt.comparison;
  assert.equal(c.status,expected);assert.equal(c.B,null);assert.equal(c.partial.rows.length,701);
  assert.deepEqual(c.partial.rows,before.rows);assert.deepEqual(c.interruption.tick,701);
  assert.equal(c.interruption.phase,'B');assert.ok(plant.data.qfrc_applied.every(x=>x===0));
  await capture('B-'+expected,c.partial);
}
await writeFile(new URL('numeric.json',out),JSON.stringify({model_sha256:rt.modelHash,results},null,2)+'\n');
console.log('4 complete records, 14,000 matched steps; two partial B records (stop/fault).');
