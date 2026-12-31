import {mkdir,readFile,writeFile} from 'node:fs/promises';
import {join} from 'node:path';
import {execFileSync} from 'node:child_process';
import assert from 'node:assert/strict';
import load from '@mujoco/mujoco';
import {createPlant} from '../simulator/stribeck-plant.js';
import {frictionBounds,frictionConfig,updateFriction} from '../simulator/friction.js';
import {TorqueRuntime} from '../browser-check/src/stribeck-runtime.js';
import {replaySteps,replayCommand} from '../simulator/replay.js';
const mj=await load(),xml=await readFile('browser-check/public/fr3-torque.xml','utf8'),profile=JSON.parse(await readFile('browser-check/public/fr3-torque-verification.json'));
const p=await createPlant(mj,xml,n=>readFile('browser-check/public/assets/'+n),profile);
const bounds=[0,.05,-.05,.15,-.15,.5,-.5].map(v=>({v,bounds:frictionBounds(Array(7).fill(v))}));
for(const {v,bounds:actual} of bounds)for(let j=0;j<7;j++)assert.ok(Math.abs(actual[j]-(frictionConfig.Fc[j]+(frictionConfig.Fs[j]-frictionConfig.Fc[j])*Math.exp(-((v/.15)**2))))<1e-14);
for(let i=0;i<20;i++) for(const {v,bounds:expected} of [...bounds,...bounds.slice().reverse()]){
  updateFriction(p.model,Array(7).fill(v));
  assert.deepEqual(Array.from(p.model.dof_frictionloss),expected);
}
p.reset();
const commands=Array.from({length:replaySteps},(_,i)=>Array.from(replayCommand(i,p.gravityHold)));
const native=JSON.parse(execFileSync('python3',['-B','simulator/reference_stribeck.py'],{input:JSON.stringify(commands),maxBuffer:8e6}));
const diff=Array(50).fill(0);commands.forEach((cmd,i)=>{p.step(cmd);p.sample(cmd).forEach((v,c)=>diff[c]=Math.max(diff[c],Math.abs(v-native[i][c])))});
const spans=[[0,1],[1,8],[8,15],[15,22],[22,29],[29,36],[36,43],[43,50]],maxima=spans.map(([a,b])=>Math.max(...diff.slice(a,b))),tolerances=[1e-12,0,0,1e-7,1e-6,1e-4,1e-5,1e-6];maxima.forEach((v,i)=>assert.ok(v<=tolerances[i],`${i}: ${v}`));
const rt=new TorqueRuntime(p,'gravity');rt.reset();const home=[...p.data.qpos];for(let i=0;i<5000;i++)rt.step();const drift=Math.max(...p.data.qpos.map((v,j)=>Math.abs(v-home[j])));assert.ok(drift<1e-10);
const ab=[];rt.mode='impedance';for(const K of [60,240]){rt.K.fill(K);rt.D.fill(12);rt.startDisturbance(8);for(let i=0;i<3500;i++)rt.step();ab.push({K,result:rt.result});}
rt.K.fill(120);rt.startStep(10);for(let i=0;i<3000;i++)rt.step();const step=rt.result;
rt.reset();
assert.ok(rt.setTarget(6,rt.target[6]+0.8));
const saturation=Array.from({length:6},()=>{
  const r=rt.step();
  return {tick:r.tick,requested:r.requested[6],delayed:r.delayed[6],motor:r.motor[6],flag:r.saturated[6]};
});
assert.ok(saturation.every(r=>Math.abs(r.motor)<=12));
assert.ok(saturation.slice(0,3).every(r=>!r.flag));
assert.equal(saturation[3].flag,true);
assert.equal(saturation[3].motor,12);
rt.mode='gravity';
rt.start('push',{joint:1,force:10,duration:0.5,axis:0});
for(let i=0;i<501;i++)rt.step();
const push={count:rt.rows.filter(r=>r.F[0]===10).length,nextForce:rt.rows.at(-1).F,nextTorque:rt.rows.at(-1).external};
assert.equal(push.count,500);
assert.ok([...push.nextForce,...push.nextTorque].every(v=>v===0));
const output=process.env.EVIDENCE_DIR??'evidence/统一平台';
await mkdir(output,{recursive:true});
await writeFile(join(output,'stribeck-numerical.json'),JSON.stringify({version:frictionConfig.version,bounds,maxima,tolerances,gravityDrift:drift,ab,step,saturation,push,roundTrips:20},null,2));
console.log(JSON.stringify({maxima,drift,ab,step,saturation,push}));
