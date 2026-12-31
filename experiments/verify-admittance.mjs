import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {mkdir,readFile,writeFile} from 'node:fs/promises';
import {gzipSync,gunzipSync} from 'node:zlib';
import loadMujoco from '@mujoco/mujoco';
import {createPlant} from '../simulator/stribeck-plant.js';
import {AdmittanceRuntime,admittancePresets} from '../browser-check/src/admittance-runtime.js';

const root=new URL('../browser-check/public/',import.meta.url);
const dir=new URL('../evidence/P3.1/',import.meta.url);
await mkdir(dir,{recursive:true});
const xml=await readFile(new URL('fr3-torque.xml',root),'utf8'), mj=await loadMujoco();
const plant=await createPlant(mj,xml,n=>readFile(new URL('assets/'+n,root)),
  JSON.parse(await readFile(new URL('fr3-torque-verification.json',root))));
const rt=new AdmittanceRuntime(plant),h=.001;
rt.modelHash=createHash('sha256').update(xml).digest('hex');
const near=(a,b,tol=1e-9)=>assert.ok(Math.abs(a-b)<=tol,`${a}, ${b} (tol ${tol})`);
const nearV=(a,b,tol)=>{assert.equal(a.length,b.length);a.forEach((v,i)=>near(v,b[i],tol));};
const expected={default:[10.091886,24.997499,125.303096],mass:[7.541813,24.982893,110.335289],
  damping:[7.257661,24.652965,85.662502]};
function continuous(t,{M,B,K}){
  const alpha=B/(2*M),d=alpha**2-K/M;
  const step=s=>{
    if(s<=0)return 0;
    const beta=Math.sqrt(Math.abs(d));
    const decay=d>=0?Math.cosh(beta*s)+alpha/beta*Math.sinh(beta*s):Math.cos(beta*s)+alpha/beta*Math.sin(beta*s);
    return 10/K*(1-Math.exp(-alpha*s)*decay);
  };
  return step(t-.5)-step(t-1.5);
}
const jv=new mj.DoubleBuffer(21),jw=new mj.DoubleBuffer(21);
const original=plant.step.bind(plant);
let physicalSteps=0,input=[0,0,0],check=false,lastNativeError=0;
plant.step=(cmd,opts)=>{
  if(check){
    physicalSteps++;
    mj.mj_jacSite(plant.model,plant.data,jv,jw,rt.siteId);
    const j=jv.GetView();
    const ext=Array.from({length:7},(_,i)=>input[0]*j[i]+input[1]*j[i+7]+input[2]*j[i+14]);
    lastNativeError=Math.max(lastNativeError,...ext.map((x,i)=>Math.abs(x-opts.externalTorque[i])));
    nearV(ext,opts.externalTorque,1e-9);
    // Requested motor torque is gravity plus the finite-stiffness tracking wrench only.
    // Independent Jacobian/velocity and positional spring for the X-push cases.
    // At onset the robot still has the home orientation and zero angular velocity.
    if(rt.tick===500){
      const qv=Array.from(plant.data.qvel),state=rt.readStation();
      const F=state.p.map((x,i)=>800*(rt.target[i]-x)-40*qv.reduce((n,v,col)=>n+v*j[i*7+col],0));
      const gravity=Array.from(plant.gravityTorque());
      for(let i=0;i<7;i++)near(cmd[i],gravity[i]+F.reduce((n,f,a)=>n+f*j[a*7+i],0),1e-9);
    }
    original(cmd,opts);
    nearV(Array.from(plant.data.qfrc_applied),ext,1e-9);
  }else original(cmd,opts);
};
const results={}, records={};
let initial;
for(const [name,preset] of Object.entries(admittancePresets)){
  rt.reset({preset:name});rt.start();
  initial??=rt.initial;assert.deepEqual(rt.initial,initial);
  let x=0,v=0,peak=0,maxContinuous=0;
  physicalSteps=0;lastNativeError=0;check=true;
  for(let k=0;k<3500;k++){
    const f=k>=500&&k<1500?10:0, x0=x,v0=v;
    // Compute the update independently using the equivalent difference equation.
    v=(1-h*preset.B/preset.M)*v-h*preset.K/preset.M*x+h*f/preset.M;
    x+=h*v;
    input=[f,0,0];const row=rt.step(),r=row.reference;
    assert.equal(row.k,k);near(row.time,(k+1)*h);near(r.x0,x0);near(r.v0,v0);
    near(r.x,x);near(r.v,v);near(r.f,f);nearV(row.F,input);nearV(row.M,[0,0,0]);
    nearV(row.Rd,initial.R);nearV(row.target,[initial.p[0]+x,...initial.p.slice(1)]);
    near(r.actual,row.p[0]-initial.p[0]);near(r.error,x-r.actual);
    nearV(row.delayed,k>=3?rt.rows[k-3].requested:rt.rows[0].gravity);
    row.motor.forEach((m,i)=>near(m,Math.max(plant.limits[i][0],Math.min(plant.limits[i][1],row.delayed[i]))));
    peak=Math.max(peak,Math.abs(v));
    maxContinuous=Math.max(maxContinuous,Math.abs(x-continuous((k+1)*h,preset)));
  }
  check=false;
  assert.equal(physicalSteps,3500);assert.equal(rt.ended,'complete');assert.equal(rt.fault,null);
  const rows=rt.rows,first=rows[500],samples=[1000*rows[599].reference.x,1000*rows[1499].reference.x,1000*peak];
  nearV(samples,expected[name],.00001);assert.ok(maxContinuous<.00011);
  if(name==='default')nearV([first.reference.a,first.reference.v,first.reference.x],[5,.005,.000005]);
  assert.ok(first.ext.some(x=>Math.abs(x)>.01));
  for(let k=500;k<503;k++)nearV(rows[k].motor,rows[499].motor);
  nearV(rows[503].motor,first.requested);
  assert.ok(rows[1500].ext.every(x=>x===0));assert.ok(rows[1500].reference.x>0);
  records[name]=rt.record();
  const sample=k=>({k,time_s:rows[k].time,reference_mm:1000*rows[k].reference.x,actual_mm:1000*rows[k].reference.actual});
  const refPeakRow=rows.reduce((best,row)=>Math.abs(row.reference.x)>Math.abs(best.reference.x)?row:best);
  results[name]={...rt.result,reference_checks:samples,max_continuous_difference_mm:maxContinuous*1000,
    native_Jv_max_Nm:lastNativeError,physicalSteps,first_nonzero_tick:first.k,first_delayed_tick:503,
    after_100ms:sample(599),at_release:sample(1499),reference_peak_sample:sample(refPeakRow.k),
    final_pose_mm:rows.at(-1).p.map((p,i)=>1000*(p-initial.p[i]))};
  await writeFile(new URL(name+'.json.gz',dir),gzipSync(JSON.stringify(records[name])));
}
jv.delete();jw.delete();
const replays={};
if(process.argv[2])records.drag=JSON.parse(gunzipSync(await readFile(process.argv[2])));
for(const [name,record] of Object.entries(records)){
  assert.equal(record.model_sha256,rt.modelHash);
  rt.reset(record.outer);
  let position=0,velocity=0,torque=0,reference=0;
  for(const source of record.rows){
    rt.force=()=>({F:source.F});
    const row=rt.step();
    const dist=(a,b)=>Math.max(...a.map((x,i)=>Math.abs(x-b[i])));
    position=Math.max(position,dist(row.p,source.p));
    velocity=Math.max(velocity,dist(row.v,source.v));
    torque=Math.max(torque,dist(row.requested,source.requested));
    reference=Math.max(reference,Math.abs(row.reference.x-source.reference.x));
  }
  assert.ok(Math.max(position,velocity,torque,reference)<1e-8);
  replays[name]={ticks:record.rows.length,position,velocity,torque,reference};
}
rt.reset({axis:1,preset:'default'});rt.force=()=>({F:[200,-20,300]});
const negative=rt.step();
nearV(negative.F,[0,-10,0]);near(negative.reference.x,-.000005);
rt.clearForce();
assert.deepEqual(rt.reference,{x:negative.reference.x,v:negative.reference.v});
assert.ok(plant.data.qfrc_applied.every(x=>x===0));
const released=rt.step();
near(released.reference.f,0);assert.ok(released.reference.x<negative.reference.x);
rt.reset({axis:0});rt.step();near(rt.reference.x,0);near(rt.reference.v,0);
rt.start();while(rt.tick<720)rt.step();rt.stop();
assert.equal(rt.ended,'aborted');assert.equal(rt.result,null);
assert.ok(plant.data.qfrc_applied.every(x=>x===0));
const edgeCases=[
  {label:'displacement',state:{x:.04999,v:.1},F:[10,0,0],error:/位移/},
  {label:'velocity',state:{x:-.049,v:.2499},F:[10,0,0],error:/速度/},
  {label:'nonfinite',state:{x:0,v:0},F:[Infinity,0,0],error:/外力无效/},
];
const protection={};
for(const {label,state,F,error} of edgeCases){
  rt.reset();rt.step();const q=Array.from(plant.data.qpos),v=Array.from(plant.data.qvel),tick=rt.tick;
  rt.reference=state;rt.force=()=>({F});
  assert.throws(()=>rt.step(),error);assert.equal(rt.tick,tick);assert.equal(rt.fault.tick,tick);
  assert.equal(rt.reference,state);nearV(Array.from(plant.data.qpos),q);nearV(Array.from(plant.data.qvel),v);
  assert.ok(plant.data.qfrc_applied.every(x=>x===0));
  protection[label]=rt.fault;
}
rt.reset();assert.equal(rt.fault,null);
const summary={dt:h,model_sha256:rt.modelHash,results,replays,protection};
await writeFile(new URL('numeric.json',dir),JSON.stringify(summary,null,2)+'\n');
console.log(JSON.stringify(summary,null,2));
