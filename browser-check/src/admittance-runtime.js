import {CartesianRuntime} from './cartesian-runtime.js';
import {difference,norm,zero3} from './cartesian-controller.js';

export const admittancePresets=Object.freeze({
  default:Object.freeze({M:2,B:60,K:400}),
  mass:Object.freeze({M:4,B:60,K:400}),
  damping:Object.freeze({M:2,B:100,K:400}),
});
export const admittanceLimits=Object.freeze({force:10,x:.05,v:.25});
export const admittancePush=Object.freeze({id:'push-x',on:500,off:1500,total:3500});
const tracking=Object.freeze({K:[800,800,800],D:[40,40,40],kr:20,dr:3});
const along=(axis,value)=>[0,1,2].map(i=>i===axis?value:0);

export function advanceReference({x,v},{M,B,K},f,dt){
  const a=(f-B*v-K*x)/M;
  const nextV=v+dt*a,nextX=x+dt*nextV;
  if(![a,nextV,nextX].every(Number.isFinite))throw Error('导纳参考出现非有限值');
  if(Math.abs(nextX)>admittanceLimits.x)throw Error('导纳参考位移超过 50 mm');
  if(Math.abs(nextV)>admittanceLimits.v)throw Error('导纳参考速度超过 250 mm/s');
  return {x:nextX,v:nextV,a};
}

export function admittanceMetrics(rows,trial){
  const mean=(set,key)=>set.reduce((sum,r)=>sum+r.reference[key],0)/set.length;
  const peak=key=>rows.reduce((max,r)=>Math.max(max,Math.abs(r.reference[key])),0);
  const loaded=rows.slice(trial.off-200,trial.off),tail=rows.slice(-200);
  return {
    reference_peak_mm:1000*peak('x'), actual_peak_mm:1000*peak('actual'),
    reference_speed_peak_mm_s:1000*peak('v'),
    loaded_reference_mm:1000*mean(loaded,'x'),loaded_actual_mm:1000*mean(loaded,'actual'),
    tail_reference_mm:1000*mean(tail,'x'),tail_actual_mm:1000*mean(tail,'actual'),
    peak_error_mm:1000*peak('error'),tail_error_mm:1000*mean(tail,'error'),
    peak_3d_error_mm:1000*peak('error3d'),peak_lateral_mm:1000*peak('lateral'),
    saturated_steps:rows.filter(r=>r.saturated.some(Boolean)).length,
  };
}

export class AdmittanceRuntime extends CartesianRuntime {
  reset({axis=this.axis??0,preset=this.preset??'default'}={}){
    super.reset({settings:tracking});
    this.view='admittance';
    this.axis=axis;this.preset=preset;
    this.reference={x:0,v:0};
  }
  start({preset=this.preset,keepComparison=false}={}){
    this.reset({axis:0,preset,keepComparison});
    this.trial={...admittancePush};
    this.script={kind:'admittance',total:this.trial.total};
    this.ended='running';
  }
  projectForce(F){
    if(F?.length!==3||!F.every(Number.isFinite))throw Error('仿真外力无效');
    const limit=admittanceLimits.force;
    return along(this.axis,Math.max(-limit,Math.min(limit,F[this.axis])));
  }
  stepInput(s,script,k){
    const raw=script?along(0,k>=this.trial.on&&k<this.trial.off?10:0):(this.force?.(s.p)?.F??zero3());
    return this.projectForce(raw);
  }
  prepareStep(s,script,k){
    const F=this.stepInput(s,script,k),f=F[this.axis];
    const {x,v}=this.reference;
    const next=this.nextReference(f);
    const target=this.anchor.map((p,i)=>i===this.axis?p+next.x:p);
    return {F,M:zero3(),target,reference:{x0:x,v0:v,...next,f,axis:this.axis}};
  }
  nextReference(f){return advanceReference(this.reference,admittancePresets[this.preset],f,this.dt);}
  acceptReference(reference,row){
    const offset=difference(row.p,this.anchor), actual=offset[this.axis];
    this.reference={x:reference.x,v:reference.v};
    row.reference={...reference,actual,error:reference.x-actual,
      error3d:norm(difference(row.target,row.p)),lateral:norm(offset.map((p,i)=>i===this.axis?0:p))};
  }
  finish(){
    this.result=admittanceMetrics(this.rows,this.trial);
    this.script=null;this.ended='complete';this.clearMotion();
  }
  record(){
    return {...super.record(),schema:'roboarm-admittance-1',
      outer:{preset:this.preset,axis:this.axis,...admittancePresets[this.preset]},
      reference_units:{x:'m',v:'m/s',a:'m/s²',f:'N',M:'kg',B:'N·s/m',K:'N/m'}};
  }
}
