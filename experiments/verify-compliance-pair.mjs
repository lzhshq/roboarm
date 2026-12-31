import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {mkdir,readFile,writeFile} from 'node:fs/promises';
import {gzipSync,gunzipSync} from 'node:zlib';
import loadMujoco from '@mujoco/mujoco';
import {createPlant} from '../simulator/stribeck-plant.js';
import {CompliancePairRuntime} from '../browser-check/src/compliance-pair-runtime.js';

const root=new URL('../browser-check/public/',import.meta.url),dir=new URL('../evidence/P4/',import.meta.url);
await mkdir(dir,{recursive:true});
const xml=await readFile(new URL('fr3-torque.xml',root),'utf8'),mj=await loadMujoco();
const plant=await createPlant(mj,xml,n=>readFile(new URL('assets/'+n,root)),
  JSON.parse(await readFile(new URL('fr3-torque-verification.json',root))));
const rt=new CompliancePairRuntime(plant);
rt.modelHash=createHash('sha256').update(xml).digest('hex');
const load=async path=>JSON.parse(gunzipSync(await readFile(new URL(path,dir))));
const p2=await load('../P2.1/compare-B.json.gz');
const p3={free:await load('../P3.3/free.json.gz'),elastic:await load('../P3.3/elastic.json.gz')};
const jv=new mj.DoubleBuffer(21),jw=new mj.DoubleBuffer(21),nativeStep=plant.step.bind(plant);
let maxTorqueError=0,steps=0;
plant.step=(cmd,opts)=>{
  mj.mj_jacSite(plant.model,plant.data,jv,jw,rt.siteId);
  const J=jv.GetView(),v=plant.data.qvel;
  const x=plant.data.site_xpos[rt.siteId*3]-rt.anchor[0];
  const dx=J.slice(0,7).reduce((s,x,i)=>s+x*v[i],0);
  const force=plant.tick>=500&&plant.tick<1500?10:0;
  const reaction=rt.surface&&x>.015?-600*(x-.015)-8*Math.max(0,dx):0;
  const ret=nativeStep(cmd,opts);steps++;
  for(let j=0;j<7;j++)maxTorqueError=Math.max(maxTorqueError,Math.abs(plant.data.qfrc_applied[j]-J[j]*(force+reaction)));
  assert.equal(plant.data.ncon,0);
  return ret;
};
const metrics=g=>({after100_mm:1000*g.rows[599].reference.actual,...g.result,
  release:g.rows[1500].contact,events:g.contact_events});
const save=(file,data)=>writeFile(new URL(file+'.json.gz',dir),gzipSync(JSON.stringify(data)));
const summary={runs:{},maxTorqueError:0,steps:0};
let previousA;
for(const env of ['free','elastic']){
  rt.reset({surface:env==='elastic'});rt.start();
  for(let k=0;k<7000&&rt.script;k++){
    if(k===3500){assert.equal(rt.script.phase,'B');assert.equal(rt.tick,0);}
    try{rt.step();}catch(e){await save(env+'-fault',rt.record());throw e;}
  }
  const {A,B,status,sharedPush}=rt.comparison;
  assert.equal(status,'complete');assert.ok(sharedPush);
  for(const key of ['initial','settings','plane','friction_config','delay_steps','dt_s'])assert.deepEqual(A[key],B[key]);
  assert.equal(A.result.touches,0);assert.equal(A.result.peak_reaction_N,0);
  for(const [i,a] of A.rows.entries()){
    const {reference,contact,...physics}=a;
    assert.deepEqual(physics,p2.rows[i]);assert.equal(reference.x,0);assert.equal(contact.reaction,0);
    assert.equal(contact.push,B.rows[i].contact.push);
  }
  if(previousA)assert.deepEqual(previousA,A.rows);
  previousA=A.rows;
  assert.deepEqual(B.rows,p3[env].rows);
  for(const f of ['target','requested','motor','p']){
    const onset=A.rows.findIndex((r,i)=>r[f].some((v,j)=>v!==B.rows[i][f][j]));
    assert.equal(onset,['target','requested'].includes(f)?500:503,f);
  }
  await save(env+'-A',A);await save(env+'-B',B);
  summary.runs[env]={A:metrics(A),B:metrics(B)};
}
assert.equal(steps,14000);assert.ok(maxTorqueError<1e-12);
rt.start();for(let i=0;i<4300;i++)rt.step();
rt.stop();
assert.equal(rt.comparison.status,'aborted');assert.equal(rt.comparison.A.rows.length,3500);
assert.equal(rt.comparison.partial.rows.length,800);assert.equal(rt.comparison.B,null);
assert.ok(plant.data.qfrc_applied.every(v=>v===0));
await save('interrupted-B',rt.comparison.partial);
summary.steps=14000;summary.maxTorqueError=maxTorqueError;
await writeFile(new URL('numeric.json',dir),JSON.stringify(summary,null,2)+'\n');
console.log(JSON.stringify(summary,null,2));
jv.delete();jw.delete();
