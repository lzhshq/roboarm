import load from '@mujoco/mujoco';
import {readFile,writeFile} from 'node:fs/promises';
import assert from 'node:assert/strict';
import {createPlant} from '../simulator/stribeck-plant.js';
import {updateFriction} from '../simulator/friction.js';
import {createCapture} from '../browser-check/src/identification/capture.mjs';
import {fr3FourierReferenceAt as reference} from '../experiments/fr3-fourier-excitation.mjs';
const mj=await load(),profile=JSON.parse(await readFile('browser-check/public/fr3-torque-verification.json'));
const p=await createPlant(mj,await readFile('browser-check/public/fr3-torque.xml','utf8'),n=>readFile('browser-check/public/assets/'+n),profile);
const data=new mj.MjData(p.model),origin=Float64Array.from(p.data.qpos),adapter={model:p.model,origin,setFriction:v=>updateFriction(p.model,v)};
const cap=createCapture(mj,adapter,data,reference),cases=[];
for(const velocity of [0,.02,-.02,.05,-.05,.15,-.15,.5,-.5]){
 p.reset();cap.reset();for(const slot of p.delay)slot.set(p.gravityHold);
 data.qvel.fill(velocity);p.data.qvel.fill(velocity);p.data.ctrl.set(data.ctrl);mj.mj_forward(p.model,data);mj.mj_forward(p.model,p.data);p.data.qacc_warmstart.set(data.qacc_warmstart);
 const diff={q:0,v:0,a:0,bound:0,motor:0};
 for(let i=0;i<60;i++){
  const ref=reference(i*.001,origin),g=p.gravityTorque(),cmd=Array.from(g,(v,j)=>v+120*(ref.q[j]-p.data.qpos[j])+12*(ref.qd[j]-p.data.qvel[j]));
  cap.advance();const captureBound=Array.from(p.model.dof_frictionloss);p.step(cmd);
  for(let j=0;j<7;j++){for(const [field,a,b] of [['q',data.qpos,p.data.qpos],['v',data.qvel,p.data.qvel],['a',data.qacc,p.data.qacc],['motor',data.qfrc_actuator,p.data.qfrc_actuator],['bound',captureBound,p.bound]])diff[field]=Math.max(diff[field],Math.abs(a[j]-b[j]));}
 }
 cases.push({initialVelocity:velocity,steps:60,maxima:diff});for(const v of Object.values(diff))assert.ok(v<1e-9,JSON.stringify(cases.at(-1)));
}
await writeFile('evidence/统一平台/same-state.json',JSON.stringify(cases,null,2));console.log(cases);
