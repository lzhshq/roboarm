import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {mkdir,readFile,writeFile} from 'node:fs/promises';
import {gzipSync} from 'node:zlib';
import loadMujoco from '@mujoco/mujoco';
import {createPlant} from '../simulator/stribeck-plant.js';
import {CartesianRuntime,directionPresets} from '../browser-check/src/cartesian-runtime.js';
import {directional,ellipsoidRadii,norm,worldZAxes} from '../browser-check/src/cartesian-controller.js';

const root=new URL('../browser-check/public/',import.meta.url),dir=new URL('../evidence/P2.2/',import.meta.url);
await mkdir(dir,{recursive:true});
const xml=await readFile(new URL('fr3-torque.xml',root),'utf8');
const mj=await loadMujoco();
const plant=await createPlant(mj,xml,n=>readFile(new URL('assets/'+n,root)),JSON.parse(await readFile(new URL('fr3-torque-verification.json',root))));
const rt=new CartesianRuntime(plant);
rt.modelHash=createHash('sha256').update(xml).digest('hex');
rt.setView('direction');
const zeros=[0,0,0],q=(a,b,t=1e-9)=>assert.ok(a.length===b.length&&a.every((x,i)=>Math.abs(x-b[i])<=t),JSON.stringify({a,b,t}));
const mean=a=>a.reduce((s,v)=>s+v,0)/a.length;
const records={},results={};
for(const [key,preset] of Object.entries(directionPresets)){
  rt.start('direction',key);
  for(let k=0;k<3500;k++)rt.step();
  const record=rt.record();records[key]=record;
  const {rows,result,initial,settings}=record;
  assert.equal(rt.ended,'complete');assert.ok(!rt.fault);assert.equal(rows.length,3500);
  assert.equal(result.saturated_steps,0);assert.equal(record.dt_s,.001);assert.equal(record.delay_steps,3);
  assert.deepEqual(initial,records['world-x'].initial);
  const F=zeros.map((_,i)=>i===preset.axis?10:0);
  for(const r of rows){
    assert.deepEqual(r.F,r.k>=500&&r.k<1500?F:zeros);assert.deepEqual(r.M,zeros);
    assert.deepEqual(r.target,initial.p);assert.deepEqual(r.Rd,initial.R);
    q(r.delayed,r.k>=3?rows[r.k-3].requested:rows[0].gravity,1e-7);
    q(r.motor,r.delayed,1e-8);
    assert.ok(r.ext.every(Number.isFinite));
  }
  const end=rows.slice(1300,1500);
  const world=zeros.map((_,i)=>mean(end.map(r=>(r.p[i]-initial.p[i])*1000)));
  q(result.controller_mean_N,zeros.map((_,i)=>mean(end.map(r=>r.Fc[i]))));
  const t=preset.angle*Math.PI/180,c=Math.cos(t),s=Math.sin(t);
  q(result.world_mean_mm,world);q(result.principal_mean_mm,[c*world[0]+s*world[1],-s*world[0]+c*world[1],world[2]]);
  const along=rows.slice(500,1500).map(r=>(r.p[preset.axis]-initial.p[preset.axis])*1000);
  q([result.peak_mm,result.loaded_pp_mm,result.residual_mm],[
    Math.max(...along.map(Math.abs)),Math.max(...along.slice(-200))-Math.min(...along.slice(-200)),
    mean(rows.slice(-200).map(r=>norm(r.p.map((x,i)=>(x-initial.p[i])*1000))))]);
  const radius=ellipsoidRadii(settings.K);
  q(radius,preset.isotropic?Array(3).fill(Math.sqrt(.0002)):[.02,.01,.01]);
  const energy=settings.K.map((k,i)=>k*radius[i]**2/2);q(energy,[.04,.04,.04]);
  const [idealX,idealY]=preset.isotropic?[25,0]:preset.angle?[31.25,Math.sign(preset.angle)*18.75]:
    preset.axis===0?[50,0]:[0,12.5];
  q(result.ideal_mm,[idealX,idealY,0]);
  results[key]={F,initial,C:settings.C,K:settings.K,half_axes_mm:radius.map(x=>1000*x),...result};
  if(preset.group==='angled'){
    results[key].lateral_joint_balance=[0,2].map(i=>({
      joint:i+1,drive_Nm:mean(end.map(r=>r.motor[i]+r.ext[i]-r.gravity[i])),
      dry_friction_Nm:mean(end.map(r=>r.dry[i])),
    }));
    for(const j of results[key].lateral_joint_balance)assert.ok(Math.abs(j.drive_Nm+j.dry_friction_Nm)<1e-6);
  }
  await writeFile(new URL(key+'.json.gz',dir),gzipSync(JSON.stringify(record)));
}
const C=worldZAxes(45);
q(directional(C,[200,800,800],[1,0,0]),[500,-300,0]);
q(directional(C,[200,800,800],[0,1,0]),[-300,500,0]);
q(directional(C,[400,400,400],[1,2,3]),[400,800,1200]);
assert.ok(Math.abs(results.plus.world_mean_mm[1])<.001&&Math.abs(results.minus.world_mean_mm[1])<.001);
q([results.plus.controller_mean_N[1],results.minus.controller_mean_N[1]],[.7523,-.7523],.0001);
for(let k=0;k<3500;k++)q(records['iso-plus'].rows[k].q,records['iso-minus'].rows[k].q);
const input=records.plus;
rt.reset({settings:input.settings});
let replay=0;
for(const r of input.rows){
  rt.force=()=>({F:r.F,M:r.M});
  const next=rt.step();
  replay=Math.max(replay,...next.p.map((x,i)=>Math.abs(x-r.p[i])),...next.q.map((x,i)=>Math.abs(x-r.q[i])));
}
assert.equal(replay,0);
const snapshot={tick:rt.tick,pose:rt.pose,target:rt.target,Rd:rt.Rd,q:[...plant.data.qpos],v:[...plant.data.qvel]};
rt.setTarget(rt.target.map((x,i)=>x+(i===0?.01:0)),{running:true});
rt.force=()=>({F:[10,0,0],M:zeros});rt.step();
const state={tick:rt.tick,pose:rt.pose,target:rt.target,Rd:rt.Rd,q:[...plant.data.qpos],v:[...plant.data.qvel]};
assert.notDeepEqual(state,snapshot);assert.ok(rt.pending);assert.ok(rt.F.some(Boolean));assert.ok(plant.data.qfrc_applied.some(Boolean));
assert.ok(rt.setFrame('flange'));
assert.deepEqual({tick:rt.tick,pose:rt.pose,target:rt.target,Rd:rt.Rd,q:[...plant.data.qpos],v:[...plant.data.qvel]},state);
assert.deepEqual(rt.C,state.pose.R);assert.equal(rt.pending,null);assert.deepEqual(rt.F,zeros);assert.ok(plant.data.qfrc_applied.every(x=>x===0));
const frozen=rt.C.slice();
for(let i=0;i<20;i++)rt.step();
assert.deepEqual(rt.C,frozen);assert.notDeepEqual(rt.pose.R,frozen);
assert.ok(rt.setFrame('world'));q(rt.C,[1,0,0,0,1,0,0,0,1]);
const totals={model_sha256:rt.modelHash,dt_s:rt.dt,ticks_per_preset:3500,force_ticks:[500,1500],
  exact_replay_plus_max_abs:replay,frame_change_preserved_pose_and_cleared_force:true,frozen_after_20_ticks:true,results};
await writeFile(new URL('numeric.json',dir),JSON.stringify(totals,null,2)+'\n');
for(const [key,r] of Object.entries(results))console.log(key,r.world_mean_mm.map(x=>x.toFixed(3)).join(','),r.ideal_mm,r.saturated_steps);
