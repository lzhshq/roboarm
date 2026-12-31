import {createCapture,limit,stride} from './capture.mjs';
import {createPlant,sweep,period} from './friction.mjs';
import {fr3FourierReferenceAt} from '../../../experiments/fr3-fourier-excitation.mjs';
import {frictionConfig,updateFriction} from '../../../simulator/friction.js';

export const staticSite = import.meta.env.VITE_IDENTIFICATION_MODE === 'static';

// A session owns all mutable MuJoCo data. Switching only pauses its clock.
export class IdentificationSession {
  constructor(mj,model) {
    this.mj=mj;this.model=model;this.plant=createPlant(mj,model);
    const home = model.key('home');
    try { this.homeId = home.id; }
    finally { home.delete(); }
    this.data=new mj.MjData(model);this.preview=new mj.MjData(model);
    this.capture=createCapture(mj,this.plant,this.data,fr3FourierReferenceAt);
    this.capture.reset(); this.sweeps=Array(7).fill(null);this.axis=2;
    this.revision=0;this.frictionRevision=0;this.fits={};this.validation=null;
    this.busy='';this.error='';this.connected=staticSite?false:null;this.route='linear';
    this.trial=0;this.scope='same_state_sliding';this.joint=1;this.field=0;this.cursor=0;
    this.speed=4;this.fault=null;this.view='id-fourier';
  }
  get completeSweeps(){return this.sweeps.filter(s=>s?.finished&&s.model).length;}
  get matched(){return this.fits.linear&&this.fits.two&&this.fits.linear.capture===this.fits.two.capture;}
  get viewData(){return this.view==='id-friction' ? this.plant.state : this.view==='id-fourier'&&!this.review ? this.data : this.preview;}
  get time(){return this.view==='id-friction'?(this.sweeps[this.axis]?.time??0):this.capture.size*.001;}
  ensureSweep(){return this.sweeps[this.axis]??=sweep(this.plant,this.axis);}
  advance(){
    if(this.fault)throw Error(this.fault);
    try{
      if(this.view==='id-fourier'&&!this.capture.complete&&!this.review)this.capture.advance();
      else if(this.view==='id-friction'){
        const s=this.ensureSweep();s.advance(Math.min(period,s.time+.001*this.speed));
      }
    }catch(e){this.fault=e.message;throw e;}
  }
  get finished(){return this.view==='id-fourier'?this.capture.complete:this.view==='id-friction'?this.ensureSweep().finished:true;}
  invalidateFriction(){this.frictionRevision++;delete this.fits.two;this.validation=null;this.error='';}
  reset(){
    this.fault=null;this.error='';
    if(this.view==='id-friction'){this.sweeps[this.axis]=null;this.invalidateFriction();this.ensureSweep();}
    else if(this.view==='id-fourier'){this.revision++;this.capture.reset();this.fits={};this.validation=null;this.cursor=0;this.review=false;}
  }
  completeAxis(){this.ensureSweep().advance(period);this.invalidateFriction();}
  completeAll(){for(let j=0;j<7;j++){const s=this.sweeps[j]??=sweep(this.plant,j);if(!s.finished)s.advance(period);}this.invalidateFriction();this.pose();}
  async health(){if(staticSite)return false;try{const r=await fetch('/health');const d=await r.json();this.connected=r.ok&&d.connected===true;}catch{this.connected=false;}return this.connected;}
  async solve(kind){
    if(staticSite)return;
    if(this.busy)return;
    if(!this.capture.complete){this.error='请先完成 20 秒傅里叶采集';return;}
    if(kind==='two'&&this.completeSweeps!==7){this.error='两步法需要七轴完整扫速';return;}
    if(kind==='validate'&&!this.matched){this.error='需要同一轮记录的两条拟合路线';return;}
    const revision=this.revision,frictionRevision=this.frictionRevision;
    this.busy=kind==='validate'?'三轨迹留出验证':kind==='linear'?'联合线性求解':'两步法求解';this.error='';this.onchange?.();
    try{
      const r=await fetch(kind==='validate'?'/validate':'/fit',kind==='validate'?{
        method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({linear:this.fits.linear.id,two:this.fits.two.id}),
      }:{method:'POST',headers:{'Content-Type':'application/octet-stream','X-Fit':JSON.stringify({kind,...(kind==='two'?{friction:this.sweeps.map(s=>s.model.p)}:{})})},body:this.capture.values.buffer});
      if(!r.headers.get('content-type')?.includes('application/json')) {
        this.connected = false;
        throw Error('计算服务未连接，请启动 npm run platform 后重试');
      }
      const result=await r.json();if(!r.ok)throw Error(result.error??'计算失败');this.connected=true;
      if(revision!==this.revision||(kind!=='linear'&&frictionRevision!==this.frictionRevision))return;
      if(kind==='validate')this.validation=result;
      else{if(result.info.sample_count!==this.capture.count)throw Error('采集方程计数不一致');this.fits[kind]=result;this.validation=null;}
    } catch (error) {
      if (revision === this.revision && (kind === 'linear' || frictionRevision === this.frictionRevision)) {
        if (error instanceof TypeError) {
          this.connected = false;
          this.error = '计算服务未连接，请检查本机服务后重试';
        } else this.error = error.message;
      }
    }
    finally{this.busy='';this.onchange?.();}
  }
  pose(){
    if(this.view==='id-friction'){const s=this.ensureSweep();this.plant.solve(this.axis,s.offset,s.v);return;}
    if(this.view==='id-fourier'&&!this.review)return;
    if(this.view==='id-validation'&&this.trial===3){this.mj.mj_resetDataKeyframe(this.model,this.preview,this.homeId);updateFriction(this.model,this.preview.qvel);this.mj.mj_forward(this.model,this.preview);return;}
    let q,v;
    if(this.view==='id-validation'&&this.validation&&this.trial<3){
      const r=this.validation.replay[this.trial],i=Math.min(r.q.length-1,this.cursor);q=r.q[i];v=r.v[i];
    }else if(this.capture.size){const i=Math.min(this.capture.size-1,this.cursor),k=i*stride;q=this.capture.values.slice(k,k+7);v=this.capture.values.slice(k+7,k+14);}
    else {
      this.mj.mj_resetDataKeyframe(this.model,this.preview,this.homeId);
      updateFriction(this.model,this.preview.qvel);
      this.mj.mj_forward(this.model,this.preview);
      return;
    }
    this.preview.qpos.set(q);this.preview.qvel.set(v);updateFriction(this.model,v);this.mj.mj_forward(this.model,this.preview);
  }
  export(){return {friction_version:frictionConfig.version,friction_assumption:{vs:frictionConfig.vs,exponent:frictionConfig.exponent},steps:this.capture.size,equations:this.capture.count,
    capture_columns:['q_rad','dq_rad_s','qdd_rad_s2','motor_nm','sliding'],capture:Array.from(this.capture.values.slice(0,this.capture.size*stride)),
    sweeps:this.sweeps.map((s,j)=>s?{joint:j+1,time:s.time,finished:s.finished,pairs:s.pairs,fit:s.model}:null),fits:this.fits,validation:this.validation};}
}
