import {cartesianControl,difference,dot,identity,idealDisplacement,independentDirections,multiply,norm,principalComponents,rotationLog,station,worldRotation,worldZAxes,wrenchTorque,zero3} from './cartesian-controller.js';
export const defaults=Object.freeze({K:Object.freeze([200,800,800]),D:Object.freeze([40,40,40]),kr:20,dr:3});
const copy=Array.from;
const mean=a=>a.reduce((s,x)=>s+x,0)/a.length;
const finite=a=>a.every(Number.isFinite);
const worldPush=Object.freeze([10,0,0]);
const zCouple=Object.freeze([0,0,2]), degrees=180/Math.PI;
export const attitudePresets=Object.freeze({
  'rotation-step':Object.freeze({id:'rotation-step',on:500,total:3000,axis:2,angle_deg:5}),
  'pure-couple':Object.freeze({id:'pure-couple',on:500,off:1500,total:3500,axis:2,M:zCouple}),
});
export function attitudeMetrics(rows,initial,trial,dt){
  const turn=r=>rotationLog(r.R,initial.R);
  const error=r=>r.attitude_rad*degrees;
  const peak=pick=>rows.reduce((a,r)=>Math.max(a,pick(r)),0);
  const last=rows.at(-1), tolerance=.5;
  let recovery=null,alwaysInBand=null;
  if(trial.off){
    alwaysInBand=peak(error)<=tolerance;
    const post=rows.slice(trial.off);
    let i=post.length;
    while(i>0&&error(post[i-1])<=tolerance)i--;
    if(!alwaysInBand&&post.length-i>=200)recovery=post[i].time-trial.off*dt;
  }
  return {peak_turn_deg:peak(r=>norm(turn(r))*degrees),target_deg:rotationLog(last.Rd,initial.R)[trial.axis]*degrees,
    final_axis_deg:turn(last)[trial.axis]*degrees,final_error_deg:error(last),
    peak_drift_mm:1000*peak(r=>norm(difference(r.p,initial.p))),
    final_drift_mm:1000*norm(difference(last.p,initial.p)),band_deg:tolerance,always_in_band:alwaysInBand,
    recovery_s:recovery,saturated_steps:rows.filter(r=>r.saturated.some(Boolean)).length};
}
const forceAxis=axis=>[0,1,2].map(i=>i===axis?10:0);
export const directionPresets=Object.freeze({
  'world-x':{label:'世界轴 · +X',group:'world',angle:0,axis:0},
  'world-y':{label:'世界轴 · +Y',group:'world',angle:0,axis:1},
  'plus':{label:'+45° · +X',group:'angled',angle:45,axis:0},
  'minus':{label:'−45° · +X',group:'angled',angle:-45,axis:0},
  'iso-plus':{label:'等向 +45° · +X',group:'iso',angle:45,axis:0,isotropic:true},
  'iso-minus':{label:'等向 −45° · +X',group:'iso',angle:-45,axis:0,isotropic:true},
});
export function cartesianMetrics(rows, kind, F=[10,0,0]) {
  const affected=rows.filter(r=>r.k>=500&&(kind==='step'||r.k<1500));
  const u=F.map(x=>x/norm(F));
  const dx=r=>kind==='direction'?dot(difference(r.p,r.target),u):r.p[0]-r.anchor[0];
  const tail=affected.slice(-200).map(dx);
  const start=kind==='step'?500:1500;
  const post=rows.filter(r=>r.k>=start);
  const error=r=>norm(difference(r.p,r.target));
  const peakError=Math.max(...rows.map(error));
  const alwaysInBand=peakError<=.005;
  let first=0;
  for(let i=0;i<post.length;i++) if(error(post[i])>.005) first=i+1;
  return {
    peak_mm:1000*Math.max(...affected.map(r=>Math.abs(dx(r)))),
    loaded_mean_mm:1000*mean(tail), loaded_pp_mm:1000*(Math.max(...tail)-Math.min(...tail)),
    peak_error_mm:1000*peakError,
    target_x_mm:1000*(rows.at(-1).target[0]-rows.at(-1).anchor[0]),
    tail_x_mm:1000*mean(rows.slice(-200).map(r=>r.p[0]-r.anchor[0])),
    residual_mm:1000*mean(rows.slice(-200).map(error)),
    always_in_band:alwaysInBand,
    recovery_s:!alwaysInBand&&post.length-first>=200?post[first].time-start*.001:null,
    attitude_peak_deg:Math.max(...rows.map(r=>r.attitude_rad))*180/Math.PI,
    attitude_tail_deg:mean(rows.slice(-200).map(r=>r.attitude_rad))*180/Math.PI,
    saturated_steps:rows.filter(r=>r.saturated.some(Boolean)).length,
  };
}
export class CartesianRuntime {
  constructor(plant){
    this.plant=plant;this.dt=plant.dt;this.run=0;this.history=[];
    this.view='position';this.showEllipsoid=true;this.directionResults={};
    this.attitudeResults={};this.attitudeAxis=2;
    const site=plant.model.site('attachment_site');
    try{this.siteId=site.id;}finally{site.delete();}
    this.ranges=Array.from({length:7},(_,i)=>{
      const j=plant.model.jnt('fr3_joint'+(i+1));
      try{return copy(j.range);}finally{j.delete();}
    });
    this.configure(defaults);
    this.reset();
  }
  configure({K,D,kr,dr,C=identity,frame='world',angle=0}){
    this.K=copy(K);this.D=copy(D);this.kr=kr;this.dr=dr;this.C=copy(C);this.frame=frame;this.angle=angle;
  }
  settings(){return {K:copy(this.K),D:copy(this.D),kr:this.kr,dr:this.dr,C:copy(this.C),frame:this.frame,angle:this.angle};}
  setView(view){
    if(view===this.view||this.fault)return;
    this.stop();
    if(this.view==='position'){
      this.positionSettings=this.settings();
      if(this.rows.length>this.viewStart)this.positionRecord={...this.record(),rows:this.rows.slice(this.viewStart)};
    }else if(this.view==='direction')this.directionSettings=this.settings();
    else if(this.view==='attitude'){
      this.attitudeSettings=this.settings();
      this.attitudeRd=this.Rd;
      if(this.rows.length>this.viewStart)this.attitudeRecord={...this.record(),rows:this.rows.slice(this.viewStart)};
      this.Rd=this.translationRd;
    }
    if(view==='attitude'){this.translationRd=this.Rd;this.Rd=this.attitudeRd??this.Rd;}
    this.view=view;
    this.configure((view==='direction'?this.directionSettings:view==='attitude'?this.attitudeSettings:this.positionSettings)??defaults);
    this.events.push({tick:this.tick,kind:'view',view,settings:this.settings()});
    this.viewStart=this.rows.length;
  }
  setFrame(frame,angle=this.angle){
    if(!['world','flange','rotated'].includes(frame)||!Number.isFinite(angle)||Math.abs(angle)>180||this.fault)
      return false;
    this.stop();
    this.trial=null;
    this.frame=frame;this.angle=angle;
    this.C=copy(frame==='flange'?this.pose.R:frame==='rotated'?worldZAxes(angle):identity);
    this.events.push({tick:this.tick,kind:'frame',frame,angle,C:copy(this.C)});
    return true;
  }
  reset({keepPair=false,settings}={}){
    if(this.rows?.length) this.history.push(this.record());
    if(!keepPair)this.pair=null;
    if(settings)this.configure(settings);
    this.plant.reset();
    const d=this.plant.data;
    this.pose=this.readStation();
    this.anchor=copy(this.pose.p);this.target=copy(this.anchor);this.Rd=copy(this.pose.R);
    this.attitudeRd=null;this.translationRd=this.Rd;
    this.pending=null;this.force=null;this.F=zero3();this.M=zero3();
    this.rows=[];this.events=[];this.script=null;this.trial=null;this.result=null;this.fault=null;this.ended='free';
    this.viewStart=0;this.runView=this.view;
    this.initial={q:copy(d.qpos),v:copy(d.qvel),p:copy(this.anchor),R:copy(this.Rd)};
    for(const slot of this.plant.delay)slot.set(this.plant.gravityHold);
    this.valid={q:copy(d.qpos),v:copy(d.qvel),ctrl:copy(d.ctrl),warm:copy(d.qacc_warmstart),target:this.target,Rd:this.Rd};
    this.run++;
  }
  get tick(){return this.plant.tick;}
  readStation(){return station(this.plant.data,this.siteId);}
  state(){return {time:this.tick*this.dt,tick:this.tick,p:this.pose.p,target:this.target,F:this.F};}
  setTarget(p,{running=false}={}){
    if(this.script||this.fault||p.length!==3||!finite(p)||norm(difference(p,this.anchor))>.050000001)return false;
    if(running)this.pending=copy(p);else {this.target=copy(p);this.pending=null;}
    return true;
  }
  rotateTarget(base,axis,radians){
    if(this.view!=='attitude'||this.script||this.fault||![0,1,2].includes(axis)||!Number.isFinite(radians))return false;
    const next=multiply(worldRotation(axis,radians),base);
    if(norm(rotationLog(next,this.initial.R))>Math.PI/9+1e-9)return false;
    this.Rd=next;return true;
  }
  recordRotation(){
    this.events.push({tick:this.tick,kind:'attitude-target',Rd:copy(this.Rd)});
  }
  holdCurrent(){
    if(this.script||this.fault)return;
    this.anchor=copy(this.pose.p);this.target=copy(this.anchor);this.pending=null;
  }
  clearMotion(){this.pending=null;this.clearForce();}
  clearForce(){this.force=null;this.F=zero3();this.M=zero3();this.plant.data.qfrc_applied.fill(0);}
  stop(){
    this.clearMotion();
    if(this.script){this.script=null;this.ended='aborted';}
  }
  start(kind,option){
    if(kind==='attitude'){
      const preset=attitudePresets[option];
      if(!preset)throw Error('未知姿态预设');
      this.reset({keepPair:true,settings:defaults});
      this.attitudeAxis=preset.axis;
      this.trial={...preset,group:'attitude'};
      this.script={kind,total:preset.total,phase:null};
      this.ended='running';return;
    }
    if(kind==='direction'){
      const preset=directionPresets[option];
      if(!preset&&!['custom-x','custom-y'].includes(option))throw Error('未知方向预设');
      const axis=preset?.axis??(option==='custom-y'?1:0);
      const settings=preset?{...defaults,K:preset.isotropic?[400,400,400]:defaults.K,C:worldZAxes(preset.angle),
        frame:preset.angle?'rotated':'world',angle:preset.angle}:this.settings();
      this.reset({keepPair:true,settings});
      this.trial={id:option,label:preset?.label??'当前配置 · +'+['X','Y'][axis],group:preset?.group??'custom',F:forceAxis(axis),on:500,off:1500};
      this.script={kind,total:3500,phase:null};
      this.ended='running';return;
    }
    if(!['push','compare','step'].includes(kind))throw Error('未知预设');
    const K=kind==='step'?[400,400,400]:defaults.K;
    this.reset({settings:kind==='push'?this.settings():{...defaults,K}});
    if(kind==='compare')this.pair={A:null,B:null,complete:false};
    this.script={kind:kind==='compare'?'push':kind,total:kind==='step'?3000:3500,phase:kind==='compare'?'A':null};
    this.ended='running';
  }
  finish(script){
    if(script.kind==='attitude'){
      this.result=attitudeMetrics(this.rows,this.initial,this.trial,this.dt);
      this.script=null;this.ended='complete';this.clearMotion();
      this.attitudeResults[this.trial.id]=this.record();
      return;
    }
    this.result=cartesianMetrics(this.rows,script.kind,this.trial?.F);
    this.script=null;this.ended='complete';this.clearMotion();
    if(script.kind==='direction'){
      const {on,off,F,id}=this.trial,loaded=this.rows.slice(on,off).slice(-200);
      const world=[0,1,2].map(i=>1000*mean(loaded.map(r=>r.p[i]-r.target[i])));
      Object.assign(this.result,{world_mean_mm:world,principal_mean_mm:principalComponents(this.C,world),
        ideal_mm:idealDisplacement(this.C,this.K,F).map(x=>1000*x),
        controller_mean_N:[0,1,2].map(i=>mean(loaded.map(r=>r.Fc[i])))});
      this.directionResults[id]=this.record();
      return;
    }
    if(!script.phase){this.lastPreset=this.record();return;}
    this.pair[script.phase]=this.record();
    if(script.phase==='A' && !this.result.saturated_steps){
      this.reset({keepPair:true,settings:{...defaults,K:[800,800,800]}});
      this.script={...script,phase:'B'};this.ended='running';
    }else if(script.phase==='B')this.pair.complete=!this.result.saturated_steps;
  }
  prepareStep(s,script,k){
    return script ? {F:script.kind==='direction'&&k>=this.trial.on&&k<this.trial.off?this.trial.F:
      script.kind==='push'&&k>=500&&k<1500?worldPush:zero3(),
      M:script.kind==='attitude'&&this.trial.M&&k>=this.trial.on&&k<this.trial.off?this.trial.M:zero3()}
      : this.force?.(s.p)??{F:zero3(),M:zero3()};
  }
  step(){
    if(this.fault)return;
    const {model,data:d,mujoco:mj}=this.plant,k=this.tick,script=this.script;
    const slot=copy(this.plant.delay[k%this.plant.delay.length]);
    const beforeTarget=this.target,beforeRd=this.Rd,q0=d.qpos,v0=d.qvel;
    try{
      if(!finite([...q0,...v0,...this.target,...this.K,...this.D,...this.C,...this.Rd,this.kr,this.dr]))
        throw Error('非有限状态或控制参数');
      for(let j=0;j<7;j++)if(q0[j]<this.ranges[j][0]-1e-7||q0[j]>this.ranges[j][1]+1e-7)
        throw Error('J'+(j+1)+' 关节越界');
      if(this.K.some(x=>x<100||x>1000)||this.D.some(x=>x<10||x>100)||this.kr<5||this.kr>30||this.dr<1||this.dr>6)
        throw Error('增益超出允许范围');
      if(script?.kind==='step'&&k===500)this.target=this.anchor.map((x,i)=>x+(i===0?.02:0));
      if(script?.kind==='attitude'&&this.trial.angle_deg&&k===this.trial.on)
        this.Rd=multiply(worldRotation(this.trial.axis,this.trial.angle_deg/degrees),this.initial.R);
      if(this.pending){
        const delta=difference(this.pending,this.target), n=norm(delta), f=n?Math.min(1,.05*this.dt/n):1;
        this.target=this.target.map((x,i)=>x+delta[i]*f);
        if(f===1)this.pending=null;
      }
      const s=this.readStation();
      if(!independentDirections(s))throw Error('法兰运动方向退化，请复位');
      const {F,M,target,reference}=this.prepareStep(s,script,k);
      if(target)this.target=target;
      const c=cartesianControl(s,this);
      if(norm(c.e)>.15||norm(c.eR)>Math.PI/6)throw Error('法兰位置或姿态误差超过保护阈值');
      if(F.length!==3||M.length!==3||!finite([...F,...M])||norm(F)>20.000001||norm(M)>2.000001)
        throw Error('外力或力偶无效');
      const ext=wrenchTorque(s,F,M), gravity=copy(this.plant.gravityTorque());
      const requested=gravity.map((g,i)=>g+c.torque[i]);
      this.plant.step(requested,{externalTorque:ext});
      const motor=copy(d.qfrc_actuator),q=copy(d.qpos),v=copy(d.qvel);
      const dry=copy(this.plant.dry),friction_bound=copy(this.plant.bound);
      mj.mj_fwdPosition(model,d);
      if(d.ncon)throw Error('发生模型接触');
      for(let j=0;j<7;j++)if(q[j]<this.ranges[j][0]-1e-7||q[j]>this.ranges[j][1]+1e-7)
        throw Error('J'+(j+1)+' 关节越界');
      this.pose=this.readStation();
      const attitude_rad=norm(rotationLog(this.Rd,this.pose.R));
      if(!finite([...this.pose.p,attitude_rad])||norm(difference(this.pose.p,this.target))>.15||attitude_rad>Math.PI/6)
        throw Error('法兰位置或姿态误差超过保护阈值');
      this.F=F;this.M=M;
      const row={k,time:d.time,anchor:this.anchor,target:this.target,Rd:this.Rd,K:copy(this.K),D:copy(this.D),C:copy(this.C),kr:this.kr,dr:this.dr,
        p:this.pose.p,R:this.pose.R,attitude_rad,q,v,before_p:s.p,before_R:s.R,
        world_v:s.v,world_omega:s.w,F,M,Fc:c.F,Mc:c.M,spring:c.spring,
        gravity,requested,delayed:slot,motor,ext,dry,friction_bound,
        saturated:slot.map((x,i)=>x<this.plant.limits[i][0]||x>this.plant.limits[i][1])};
      this.valid={q,v,ctrl:copy(d.ctrl),warm:copy(d.qacc_warmstart),target:this.target,Rd:this.Rd};
      if(reference)this.acceptReference(reference,row);
      this.rows.push(row);
      if(script&&this.tick===script.total)this.finish(script);
      return row;
    }catch(e){
      d.qpos.set(this.valid.q);d.qvel.set(this.valid.v);d.ctrl.set(this.valid.ctrl);
      d.qacc_warmstart.set(this.valid.warm);d.time=k*this.dt;this.plant.tick=k;
      this.plant.delay[k%this.plant.delay.length].set(slot);
      this.target=finite(beforeTarget)?beforeTarget:this.valid.target;
      this.Rd=finite(beforeRd)?beforeRd:this.valid.Rd;
      this.clearMotion();
      this.plant.restoreFriction();
      mj.mj_forward(model,d);
      this.pose=this.readStation();
      this.script=null;this.ended='fault';this.result=null;
      this.fault={tick:k,reason:e.message};
      throw e;
    }
  }
  record(){
    return {schema:'roboarm-cartesian-1',run_id:this.run,model_sha256:this.modelHash,dt_s:this.dt,delay_steps:this.plant.delay.length,
      timing:'k is the zero-based command tick; time and p/R/q/v are after that step', rotation:'row-major; local to world',
      friction:'fr3-stribeck-v1',friction_config:this.plant.frictionConfig,point:'attachment_site',frame:'world',
      units:{p:'m',angle:'rad',time:'s',force:'N',torque:'N·m',K:'N/m',D:'N·s/m',kr:'N·m/rad',dr:'N·m·s/rad'},
      initial:this.initial,settings:this.settings(),end:this.ended,result:this.result,fault:this.fault,
      trial:this.trial,events:this.events.slice(),rows:this.rows.slice()};
  }
}
