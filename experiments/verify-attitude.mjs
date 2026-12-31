import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {mkdir,readFile,writeFile} from 'node:fs/promises';
import {gzipSync,gunzipSync} from 'node:zlib';
import loadMujoco from '@mujoco/mujoco';
import {createPlant} from '../simulator/stribeck-plant.js';
import {CartesianRuntime,attitudePresets,defaults} from '../browser-check/src/cartesian-runtime.js';
import {cartesianControl,dot,multiply,rotationLog,worldRotation} from '../browser-check/src/cartesian-controller.js';

const root=new URL('../browser-check/public/',import.meta.url),dir=new URL('../evidence/P2.3/',import.meta.url);
await mkdir(dir,{recursive:true});
const xml=await readFile(new URL('fr3-torque.xml',root),'utf8');
const mj=await loadMujoco();
const plant=await createPlant(mj,xml,n=>readFile(new URL('assets/'+n,root)),JSON.parse(await readFile(new URL('fr3-torque-verification.json',root))));
const rt=new CartesianRuntime(plant);
rt.modelHash=createHash('sha256').update(xml).digest('hex');
rt.setView('attitude');
const eq=(a,b,t=1e-9)=>assert.ok(a.length===b.length&&a.every((x,i)=>Math.abs(x-b[i])<=t),JSON.stringify({a,b,t}));
const zero=[0,0,0], summaries={}, records={};
const s=rt.readStation(),d=Math.PI/36,rd0=s.R;
const signCases=[-1,0,1].map(sign=>{
  const w=Math.cos(sign*d/2),z=Math.sin(sign*d/2),R=(w,z)=>[1-2*z*z,-2*z*w,0,2*z*w,1-2*z*z,0,0,0,1];
  const world=multiply(R(w,z),rd0);
  const e=rotationLog(world,rd0),control=cartesianControl(s,{...defaults,target:s.p,Rd:world});
  eq(e,[0,0,sign*d]);eq(control.M,[0,0,sign*d*20]);
  eq(world,multiply(R(-w,-z),rd0));eq(world,multiply(worldRotation(2,sign*d),rd0));
  if(sign)assert.ok(Math.hypot(...rotationLog(multiply(rd0,R(w,z)),world))>.08);
  return {sign,e,Mc:control.M};
});
// Independent station Jacobian to check pure moment, its sign, and virtual work under motion.
const jv=new mj.DoubleBuffer(21),jw=new mj.DoubleBuffer(21);
const independent=[];
for(const [j,offset] of [[0,.0],[1,.31],[3,-.27]]){
  rt.reset();plant.data.qpos[j]+=offset;
  mj.mj_forward(plant.model,plant.data);
  plant.data.qvel.set([.11,-.23,.31,.17,-.41,.53,-.13]);
  const state=rt.readStation();
  mj.mj_jacSite(plant.model,plant.data,jv,jw,rt.siteId);
  const native=Array.from(jw.GetView());
  for(const axis of [0,1,2])for(const sign of [-1,1]){
    const M=zero.map((_,a)=>a===axis?sign*2:0),t=state.Jw.map(c=>dot(c,M));
    eq(t,native.slice(7*axis,7*(axis+1)).map(x=>sign*2*x));
    eq([dot(t,Array.from(plant.data.qvel))],[dot(state.w,M)]);
    independent.push({j,axis,sign,max_error:Math.max(...t.map((n,i)=>Math.abs(n-sign*2*native[7*axis+i])))});
  }
}
jv.delete();jw.delete();
const angle=(A,B)=>{
  const trace=A.reduce((v,x,i)=>v+x*B[i],0);
  return Math.acos(Math.max(-1,Math.min(1,(trace-1)/2)))*180/Math.PI;
};
for(const [id,preset] of Object.entries(attitudePresets)){
  rt.start('attitude',id);
  for(let k=0;k<preset.total;k++)rt.step();
  const record=rt.record(),{rows,initial,result}=record;
  records[id]=record;
  assert.equal(rt.ended,'complete');assert.equal(rows.length,preset.total);assert.equal(rt.tick,preset.total);
  for(const r of rows){
    assert.deepEqual(r.target,initial.p);assert.deepEqual(r.F,zero);
    const inLoad=preset.off&&r.k>=preset.on&&r.k<preset.off;
    assert.deepEqual(r.M,inLoad?[0,0,2]:zero);
    eq(r.delayed,r.k>=3?rows[r.k-3].requested:rows[0].gravity,1e-8);
    eq(r.motor,r.delayed,1e-8);
    eq(r.Rd,preset.angle_deg&&r.k>=preset.on?multiply(worldRotation(2,d),initial.R):initial.R);
    if(!inLoad)eq(r.ext,Array(7).fill(0));
  }
  if(preset.angle_deg){
    eq(rows[500].Mc,[0,0,20*d]);
    eq(rows[502].motor,rows[499].motor);
    eq(rows[503].motor,rows[500].requested);
  }else{
    eq(rows[500].ext,[2,0,2,0,.0000127,0,-2],1e-6);
    eq(rows[500].Mc,zero);
    assert.ok(rows.slice(preset.off).every(r=>r.M.every(x=>x===0)));
  }
  const last=rows.at(-1);
  eq([result.peak_turn_deg,result.final_error_deg,result.peak_drift_mm],
     [Math.max(...rows.map(r=>angle(r.R,initial.R))),angle(last.R,last.Rd),
      Math.max(...rows.map(r=>1000*Math.hypot(...r.p.map((x,j)=>x-initial.p[j]))))],1e-6);
  assert.equal(result.saturated_steps,0);
  summaries[id]={...result,first_command:{Mc:rows[500].Mc,external_joint_Nm:rows[500].ext,requested_joint_Nm:rows[500].requested}};
  await writeFile(new URL(id+'.json.gz',dir),gzipSync(JSON.stringify(record)));
}
assert.deepEqual(records['rotation-step'].initial,records['pure-couple'].initial);
if(process.argv[2])records.drag=JSON.parse(gunzipSync(await readFile(process.argv[2])));
const replays={};
for(const [id,record] of Object.entries(records)){
  rt.reset({settings:record.settings});eq(record.initial.q,rt.initial.q);
  const max={p:0,q:0,requested:0};
  for(const r of record.rows){
    rt.configure(r);rt.anchor=r.anchor;rt.target=r.target;rt.Rd=r.Rd;
    rt.force=()=>({F:r.F,M:r.M});
    const next=rt.step();
    for(const key of Object.keys(max))max[key]=Math.max(max[key],...next[key].map((x,i)=>Math.abs(x-r[key][i])));
  }
  assert.ok(Math.max(...Object.values(max))<1e-9);
  replays[id]={ticks:record.rows.length,max};
}
rt.start('attitude','pure-couple');
for(let k=0;k<600;k++)rt.step();
assert.ok(plant.data.qfrc_applied.some(Boolean));rt.stop();
assert.equal(rt.ended,'aborted');assert.ok(plant.data.qfrc_applied.every(x=>x===0));
rt.step();assert.deepEqual(rt.rows.at(-1).M,zero);
rt.reset();assert.equal(rt.rotateTarget(rt.Rd,2,21*Math.PI/180),false);
rt.configure({...defaults,kr:30,dr:1});
assert.equal(rt.rotateTarget(rt.Rd,2,15*Math.PI/180),true);
for(let k=0;k<2000;k++)rt.step();
const gainEdge={ticks:rt.tick,peak_deg:Math.max(...rt.rows.map(r=>r.attitude_rad))*180/Math.PI,
  saturated_steps:rt.rows.filter(r=>r.saturated.some(Boolean)).length};
rt.reset({settings:defaults});rt.Rd=worldRotation(2,Math.PI);
assert.throws(()=>rt.step(),/姿态误差/);
assert.equal(rt.fault.tick,0);assert.ok(plant.data.qfrc_applied.every(x=>x===0));
rt.reset();rt.force=()=>({F:zero,M:[0,0,Infinity]});
assert.throws(()=>rt.step(),/外力或力偶无效/);
rt.reset();plant.delay[0][6]=1000;
const limited=rt.step();assert.ok(limited.saturated[6]);eq([limited.motor[6]],[plant.limits[6][1]]);
rt.reset();assert.equal(rt.fault,null);
const result={model_sha256:rt.modelHash,dt_s:rt.dt,signCases,pure_moment_jacobian:independent,summaries,replays,
  protection:{cleared_on_stop:true,target_angle_limit_deg:20,angular_fault_threshold_deg:30,rejected_nonfinite_moment:true,gainEdge,
    requested_J7_Nm:1000,clamped_J7_Nm:limited.motor[6]}};
await writeFile(new URL('numeric.json',dir),JSON.stringify(result,null,2)+'\n');
console.log(JSON.stringify(result.summaries,null,2));
