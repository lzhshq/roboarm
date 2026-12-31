import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {mkdir,readFile,writeFile} from 'node:fs/promises';
import {gzipSync,gunzipSync} from 'node:zlib';
import loadMujoco from '@mujoco/mujoco';
import {createPlant} from '../simulator/stribeck-plant.js';
import {AdmittanceContactRuntime,flangeContact} from '../browser-check/src/admittance-contact-runtime.js';

const root=new URL('../browser-check/public/',import.meta.url),dir=new URL('../evidence/P3.3/',import.meta.url);
await mkdir(dir,{recursive:true});
const xml=await readFile(new URL('fr3-torque.xml',root),'utf8'),mj=await loadMujoco();
const plant=await createPlant(mj,xml,n=>readFile(new URL('assets/'+n,root)),
  JSON.parse(await readFile(new URL('fr3-torque-verification.json',root))));
const rt=new AdmittanceContactRuntime(plant);
rt.modelHash=createHash('sha256').update(xml).digest('hex');
const old=JSON.parse(gunzipSync(await readFile(new URL('../evidence/P3.1/default.json.gz',import.meta.url))));
const save=(name,data)=>writeFile(new URL(name+'.json.gz',dir),gzipSync(JSON.stringify(data)));
const near=(a,b,tol=1e-10)=>assert.ok(Math.abs(a-b)<=tol,`${a} vs ${b}`);
const stateOnly=({contact,...r})=>r;
const jv=new mj.DoubleBuffer(21),jw=new mj.DoubleBuffer(21);
const nativeStep=plant.step.bind(plant);
let steps=0,expected,lastTorqueError=0,lastVelocityError=0,extWrites=0;
plant.step=(cmd,opts)=>{
  steps++;
  mj.mj_jacSite(plant.model,plant.data,jv,jw,rt.siteId);
  const jac=jv.GetView(),vel=plant.data.qvel;
  const x=plant.data.site_xpos[rt.siteId*3]-rt.initial.p[0];
  const v=Array.from(vel).reduce((s,dq,j)=>s+jac[j]*dq,0);
  const depth=rt.surface?Math.max(0,x-.015):0;
  const environment=depth===0?0:-600*depth-(v>0?8*v:0);
  const push=plant.tick>=500&&plant.tick<1500?10:0;
  const total=push+environment;
  const ext=Array.from({length:7},(_,j)=>jac[j]*total);
  lastTorqueError=Math.max(lastTorqueError,...ext.map((value,j)=>Math.abs(value-opts.externalTorque[j])));
  const ret=nativeStep(cmd,opts);
  ext.forEach((value,j)=>near(plant.data.qfrc_applied[j],value));
  assert.ok(plant.data.xfrc_applied.every(x=>x===0));assert.equal(plant.data.ncon,0);
  extWrites++;
  expected={x,v,depth,environment,total,push};
  return ret;
};
assert.equal(flangeContact(.015,1,0,true).reaction,0);
near(flangeContact(.017,-.1,0,true).reaction,-1.2);
assert.equal(flangeContact(.013,-.1,0,true).reaction,0);
assert.equal(flangeContact(.017,.1,0,false).reaction,0);

const records={};
for(const surface of [false,true]){
  rt.reset({surface});rt.start();
  for(let k=0;k<3500&&rt.script;k++){
    const x0=rt.reference.x,v0=rt.reference.v;
    let r;
    try{r=rt.step();}
    catch(e){
      const evidence=rt.record();
      await save(surface?'elastic-fault':'free-fault',evidence);
      console.error(JSON.stringify({fault:evidence.fault,raw:evidence.raw_fault,accepted_steps:evidence.rows.length}));
      throw e;
    }
    const c=r.contact;
    near(c.y,expected.x);near(c.w,expected.v);near(c.reaction,expected.environment);
    near(c.penetration,expected.depth);near(c.total,expected.total);
    assert.equal(c.push,expected.push);assert.equal(r.reference.f,c.total);assert.deepEqual(r.F,[c.total,0,0]);
    assert.deepEqual(c.applied_torque,r.ext);
    const v1=v0+.001*(c.total-60*v0-400*x0)/2;
    near(r.reference.v,v1);near(r.reference.x,x0+.001*v1);
    lastVelocityError=Math.max(lastVelocityError,Math.abs(c.w-expected.v));
    if(!surface||k<762)assert.deepEqual(stateOnly(r),old.rows[k]);
  }
  assert.equal(rt.tick,3500);assert.equal(rt.ended,'complete');
  assert.equal(rt.result.saturated_steps,0);
  const record=rt.record();records[surface?'elastic':'free']=record;
  await save(surface?'elastic':'free',record);
}
assert.equal(steps,7000);assert.equal(extWrites,7000);
const {elastic,free}=records,{touch,release,separate}=elastic.contact_events;
assert.equal(touch,762);assert.equal(release,1500);
assert.ok(separate!==null);
near(elastic.rows[761].contact.y,.014982742,5e-10);
near(elastic.rows[762].contact.y,.015080135,5e-10);
near(elastic.rows[762].contact.w,.097383369,5e-10);
near(elastic.rows[762].contact.reaction,-.827148,5e-7);
near(elastic.rows[762].contact.total,9.172852,5e-7);
assert.equal(elastic.rows[release].contact.push,0);
assert.equal(elastic.rows[separate].contact.reaction,0);

// Exercise a raw over-limit sample without writing the injected pose into the plant.
rt.start();
for(let k=0;k<900;k++)rt.step();
const before=rt.record(),tick=rt.tick,read=rt.readStation.bind(rt);
rt.readStation=()=>{rt.readStation=read;return {...read(),p:[rt.anchor[0]+.04,...rt.pose.p.slice(1)],v:[.5,0,0]};};
assert.throws(()=>rt.step(),/虚拟面力保护/);
assert.equal(rt.rawFault.k,tick);near(rt.rawFault.reaction,-19);near(rt.rawFault.total,-9);
assert.equal(steps,7900);assert.deepEqual(rt.rows,before.rows);
assert.ok(plant.data.qfrc_applied.every(x=>x===0));
await save('force-protection',rt.record());
const result={model_sha256:rt.modelHash,physical_steps:7000,free:{events:free.contact_events,...free.result},
  elastic:{events:elastic.contact_events,...elastic.result},
  first_contact:elastic.rows[touch].contact,release:elastic.rows[release].contact,separation:elastic.rows[separate].contact,
  max_native_torque_error_Nm:lastTorqueError,max_native_velocity_error_m_s:lastVelocityError,raw_protection:rt.rawFault};
await writeFile(new URL('numeric.json',dir),JSON.stringify(result,null,2)+'\n');
console.log(JSON.stringify(result,null,2));
jv.delete();jw.delete();
