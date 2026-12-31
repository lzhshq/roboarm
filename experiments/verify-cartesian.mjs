import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {mkdir,readFile,writeFile} from 'node:fs/promises';
import {gzipSync,gunzipSync} from 'node:zlib';
import {resolve,sep} from 'node:path';
import {pathToFileURL} from 'node:url';
import loadMujoco from '@mujoco/mujoco';
import {createPlant} from '../simulator/stribeck-plant.js';
import {CartesianRuntime,defaults} from '../browser-check/src/cartesian-runtime.js';
import {cartesianControl,directional,dot,multiply,norm,rotationLog,wrenchTorque} from '../browser-check/src/cartesian-controller.js';

const root=new URL('../browser-check/public/',import.meta.url);
const dir=process.env.P2_REPLAY_OUTPUT?pathToFileURL(resolve(process.env.P2_REPLAY_OUTPUT)+sep):
  new URL('../evidence/P2.1/',import.meta.url);
await mkdir(dir,{recursive:true});
const xml=await readFile(new URL('fr3-torque.xml',root),'utf8');
const profile=JSON.parse(await readFile(new URL('fr3-torque-verification.json',root),'utf8'));
const mj=await loadMujoco(),plant=await createPlant(mj,xml,n=>readFile(new URL('assets/'+n,root)),profile);
const rt=new CartesianRuntime(plant), {model,data}=plant;
rt.modelHash=createHash('sha256').update(xml).digest('hex');
const summary={model_sha256:rt.modelHash};
const distance=(a,b)=>Math.max(...a.map((v,i)=>Math.abs(v-b[i])));
const approx=(a,b,t=1e-8)=>assert.ok(distance(a,b)<=t,JSON.stringify({a,b,t}));
const save=async(name,record)=>writeFile(new URL(name+'.json.gz',dir),gzipSync(JSON.stringify(record)));
const advance=(n)=>{for(let i=0;i<n;i++)rt.step();};
advance(5000);
approx(rt.rows[0].Fc,[0,0,0]);approx(rt.rows[0].Mc,[0,0,0]);
const hold=Math.max(...rt.rows.map(r=>norm(r.p.map((x,i)=>x-r.target[i]))));
assert.ok(hold<.001);
summary.C01={ticks:rt.tick,peak_hold_mm:hold*1000};
const jac1=new mj.DoubleBuffer(21),jac2=new mj.DoubleBuffer(21);
const home=rt.initial.q;
const offsets=[[0,0,0,0,0,0,0],[.2,-.4,.3,-.3,.2,.5,-.3],[-.3,.6,-.2,.4,-.1,-.4,.2]];
summary.C02=[];summary.C03=[];summary.C06=[];
const zeros=[0,0,0];
for(const offset of offsets){
  data.qpos.set(home.map((x,i)=>x+offset[i]));
  data.qvel.set([.11,-.23,.31,.17,-.41,.53,-.13]);
  mj.mj_fwdPosition(model,data);
  const s=rt.readStation();
  mj.mj_jacSite(model,data,jac1,jac2,rt.siteId);
  const jv=Array.from(jac1.GetView()),jw=Array.from(jac2.GetView());
  const col=J=>Array.from({length:7},(_,i)=>[J[i],J[i+7],J[i+14]]);
  const native={Jv:col(jv),Jw:col(jw)};
  approx(s.Jv.flat(),native.Jv.flat());approx(s.Jw.flat(),native.Jw.flat());
  let maxTorqueError=0;
  for(const axis of [0,1,2])for(const sign of [-1,1])for(const moment of [false,true]){
    const input=zeros.map((_,i)=>i===axis?sign*(moment?2:10):0);
    const [F,M]=moment?[zeros,input]:[input,zeros];
    const tau=wrenchTorque(s,F,M), ref=wrenchTorque(native,F,M);
    approx(tau,ref);maxTorqueError=Math.max(maxTorqueError,distance(tau,ref));
  }
  summary.C02.push({p:s.p,jacobian_max_error:Math.max(distance(s.Jv.flat(),native.Jv.flat()),distance(s.Jw.flat(),native.Jw.flat())),maxTorqueError});
  const F=[2,-.7,.31],M=[.12,-.66,2],qd=Array.from(data.qvel);
  const measured=dot(wrenchTorque(s,F,M),qd),expected=dot(F,jv.reduce((v,x,i)=>(v[Math.floor(i/7)]+=x*qd[i%7],v),[0,0,0]))+
    dot(M,jw.reduce((v,x,i)=>(v[Math.floor(i/7)]+=x*qd[i%7],v),[0,0,0]));
  approx([measured],[expected]);summary.C03.push(Math.abs(measured-expected));
  for(const theta of [0,Math.PI/4]){
    const C=[Math.cos(theta),-Math.sin(theta),0,Math.sin(theta),Math.cos(theta),0,0,0,1];
    const c=cartesianControl(s,{...defaults,D:[15,45,75],C,target:s.p,Rd:s.R});
    const power=dot(c.F,s.v)+dot(c.M,s.w);
    assert.ok(power<=1e-12);summary.C06.push(power);
  }
}
jac1.delete();jac2.delete();
rt.reset();
const s=rt.readStation();
approx(s.p,[.5544995,0,.6245024],1e-6);
approx(wrenchTorque(s,[10,0,0],zeros),[0,2.9150243,0,.2449757,0,1.07,0],1e-6);
approx(wrenchTorque(s,[0,10,0],zeros),[5.5449948,0,5.5449948,0,1.0700056,0,0],1e-6);
approx(wrenchTorque(s,zeros,[0,0,2]),[2,0,2,0,.0000127,0,-2],1e-6);
const rz=t=>[Math.cos(t),-Math.sin(t),0,Math.sin(t),Math.cos(t),0,0,0,1];
summary.C05=[1,-1,0].map(sign=>{
  const rotation=multiply(rz(sign*Math.PI/36),s.R);
  const e=rotationLog(rotation,s.R);
  approx(e,[0,0,sign*Math.PI/36]);
  const c=cartesianControl(s,{...defaults,target:s.p,Rd:rotation});
  approx(c.M,[0,0,sign*1.745329251994],1e-9);
  const fromQuat=(w,z)=>[1-2*z*z,-2*z*w,0,2*z*w,1-2*z*z,0,0,0,1];
  const w=Math.cos(sign*Math.PI/72),z=Math.sin(sign*Math.PI/72);
  approx(rotationLog(multiply(fromQuat(-w,-z),s.R),s.R),e);
  return {e,M:c.M};
});
summary.C07=[1,-1].map(sign=>{
  const C=rz(sign*Math.PI/4), ref=directional(C,[1/200,1/800,1/800],[10,0,0]);
  approx(ref,[.03125,sign*.01875,0]);approx(directional(C,[400,400,400],[1,2,3]),[400,800,1200]);
  return {ideal_mm:ref.map(x=>1000*x),world_X:directional(C,defaults.K,[1,0,0])};
});

rt.start('step');advance(3000);
const step=rt.record(),row=step.rows[500];
assert.equal(rt.ended,'complete');
approx(row.spring,[8,0,0]);approx(row.requested.map((x,i)=>x-row.gravity[i]),[0,2.3320194,0,.1959806,0,.856,0],1e-6);
for(let k=500;k<503;k++)approx(step.rows[k].motor,step.rows[499].motor);
approx(step.rows[503].motor,row.requested);
assert.ok(step.rows.every(r=>norm(r.F)===0&&norm(r.ext)===0));
summary.C04={force:row.spring,increment:row.requested.map((x,i)=>x-row.gravity[i]),first_motor_tick:503,metrics:step.result};
await save('step',step);
rt.configure(defaults);rt.start('push');advance(3500);await save('push',rt.record());
summary.push=rt.result;
rt.start('compare');advance(7000);
const {A,B,complete}=rt.pair;
assert.ok(complete);
assert.deepEqual(A.initial,B.initial);
assert.deepEqual({...A.settings,K:null},{...B.settings,K:null});
assert.deepEqual(A.settings.K,[200,800,800]);assert.deepEqual(B.settings.K,[800,800,800]);
for (let k=0;k<3500;k++){
  assert.deepEqual(A.rows[k].F,B.rows[k].F);
  assert.deepEqual(A.rows[k].F,[k>=500&&k<1500?10:0,0,0]);
}
assert.ok(A.result.loaded_mean_mm>B.result.loaded_mean_mm);
assert.equal(B.result.always_in_band,true);
assert.equal(B.result.recovery_s,null);
assert.equal(A.result.always_in_band,false);
approx([A.result.recovery_s],[.023]);
const independentMetrics=record=>{
  const {rows}=record;
  const x=rows.slice(1300,1500).map(r=>(r.p[0]-record.initial.p[0])*1000);
  const errors=rows.map(r=>Math.hypot(...r.p.map((p,i)=>(p-r.target[i])*1000)));
  const average=x=>x.reduce((a,b)=>a+b,0)/x.length;
  approx([record.result.loaded_mean_mm,record.result.loaded_pp_mm,record.result.peak_error_mm,record.result.residual_mm],
    [average(x),Math.max(...x)-Math.min(...x),Math.max(...errors),average(errors.slice(-200))]);
};
independentMetrics(A);independentMetrics(B);
summary.C09={A:A.result,B:B.result};
await save('compare-A',A);await save('compare-B',B);
// Replay the applied wrench and accepted target at each tick through the same controller.
const records=[['A',A],['B',B]];
if(process.argv[2])records.push(['browser_drag',JSON.parse(gunzipSync(await readFile(process.argv[2])))]);
for(const [name,record] of records){
  assert.equal(record.model_sha256,rt.modelHash);
  rt.reset({settings:record.settings});
  approx(rt.initial.q,record.initial.q);
  let dp=0,dq=0,dtau=0;
  for(const input of record.rows){
    rt.configure(input);
    rt.anchor=input.anchor;rt.target=input.target;rt.Rd=input.Rd;
    rt.force=()=>({F:input.F,M:input.M});
    const r=rt.step();
    dp=Math.max(dp,distance(r.p,input.p));dq=Math.max(dq,distance(r.q,input.q));
    dtau=Math.max(dtau,distance(r.requested,input.requested));
  }
  approx([dp,dq,dtau],[0,0,0]);
  summary['replay_'+name]={ticks:record.rows.length,dp,dq,dtau};
}
rt.start('compare');advance(3600);rt.stop();
assert.equal(rt.ended,'aborted');assert.equal(rt.pair.complete,false);assert.ok(rt.pair.A);assert.equal(rt.pair.B,null);
rt.reset({settings:defaults});advance(3);
const checkpoint=rt.state();
rt.force=()=>({F:[NaN,0,0],M:zeros});
assert.throws(()=>rt.step(),/外力或力偶无效/);
assert.equal(rt.tick,checkpoint.tick);approx(rt.pose.p,checkpoint.p);
assert.equal(rt.fault.tick,3);assert.ok(data.qfrc_applied.every(x=>x===0));
const rejected=rt.setTarget(rt.anchor.map((x,i)=>x+(i===0?.06:0)));
assert.equal(rejected,false);
rt.reset();assert.equal(rt.fault,null);
assert.equal(rt.setTarget(rt.anchor.map((x,i)=>x+(i===0?.06:0))),false);
// Free control at the edge of the editable gains, with the same stepwise force.
rt.configure({...defaults,K:[1000,1000,1000],D:[10,10,10]});rt.reset();
rt.force=()=>({F:[10,0,0],M:zeros});advance(1000);rt.clearForce();advance(2000);
const edge={ticks:rt.tick,peak_mm:1000*Math.max(...rt.rows.map(r=>norm(r.p.map((x,i)=>x-r.anchor[i])))),limited:rt.rows.filter(r=>r.saturated.some(Boolean)).length};
rt.reset({settings:defaults});
data.qpos[6]=rt.ranges[6][1]+.01;mj.mj_fwdPosition(model,data);
assert.throws(()=>rt.step(),/关节越界/);
rt.reset();
assert.equal(rt.fault,null);
// Local planar singularity: the anchors of the parallel J2/J4/J6 axes
// become collinear. Bracket the sign change using real MuJoCo kinematics.
const collinearity=angle=>{
  data.qpos.set(home);data.qpos[3]=angle;
  mj.mj_fwdPosition(model,data);
  const a=data.xanchor,u=[a[9]-a[3],a[11]-a[5]],v=[a[15]-a[3],a[17]-a[5]];
  return u[0]*v[1]-u[1]*v[0];
};
const [low,high]=rt.ranges[3];
let near=null,lo=low,sign=Math.sign(collinearity(lo));
for(let j=1;j<=64&&!near;j++){
  let hi=low+(high-low)*j/64;
  const nextSign=Math.sign(collinearity(hi));
  if(sign!==nextSign){
    for(let i=0;i<50;i++){
      const mid=(lo+hi)/2;
      if(Math.sign(collinearity(mid))===sign)lo=mid;else hi=mid;
    }
    near=(lo+hi)/2;
  }else {lo=hi;sign=nextSign;}
}
if(near!==null){
  collinearity(near);
  assert.throws(()=>rt.step(),/运动方向退化/);
  rt.reset();
}
plant.delay[0][6]=1000;
const clipped=rt.step();
assert.ok(clipped.saturated[6]);
approx([clipped.motor[6]],[plant.limits[6][1]]);
summary.C12={aborted_B:true,rejected_offset_over_50mm:true,nonfinite_tick:checkpoint.tick,reset:true,j7_limit:true,
  singular_j4_rad:near,requested_j7_nm:1000,actual_j7_nm:clipped.motor[6],edge};
await writeFile(new URL('numeric.json',dir),JSON.stringify(summary,null,2)+'\n');
console.log(JSON.stringify(summary,null,2));
