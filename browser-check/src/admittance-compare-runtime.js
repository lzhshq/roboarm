import {AdmittanceRuntime,admittancePush} from './admittance-runtime.js';

export const comparisonOptions=Object.freeze(['mass','damping']);
export const groupLabel={default:'2 kg · 60 N·s/m',mass:'4 kg · 60 N·s/m',damping:'2 kg · 100 N·s/m'};
const mm=x=>1000*x;
const sample=row=>({time_s:row.time,reference_mm:mm(row.reference.x),actual_mm:mm(row.reference.actual),
  error_mm:mm(row.reference.error)});

export function groupMetrics(rows){
  const peak=key=>rows.reduce((best,r)=>Math.abs(r.reference[key])>Math.abs(best.reference[key])?r:best);
  const average=(rs,key)=>mm(rs.reduce((sum,r)=>sum+r.reference[key],0)/rs.length);
  const tail=rows.slice(-200);
  return {
    after100:sample(rows[599]),release:sample(rows[1499]),
    referencePeak:{mm:mm(peak('x').reference.x),time_s:peak('x').time},
    actualPeak:{mm:mm(peak('actual').reference.actual),time_s:peak('actual').time},
    tail:{reference_mm:average(tail,'x'),actual_mm:average(tail,'actual'),error_mm:average(tail,'error')},
    tail_span_mm:mm(Math.max(...tail.map(r=>r.reference.actual))-Math.min(...tail.map(r=>r.reference.actual))),
  };
}

export class AdmittanceCompareRuntime extends AdmittanceRuntime {
  reset(options={}){
    super.reset(options);
    if(!options.keepComparison)this.comparison=null;
    this.comparisonKind??='mass';
  }
  startComparison(kind=this.comparisonKind){
    if(!comparisonOptions.includes(kind))throw Error('未知导纳对照');
    super.start({preset:'default',keepComparison:true});
    this.comparisonKind=kind;
    this.comparison={kind,phase:'A',status:'running',A:null,B:null,interruption:null,sharedInput:false};
    this.script.phase='A';
  }
  finish(script){
    super.finish(script);
    const compare=this.comparison,phase=script.phase;
    compare[phase]={...this.record(),samples:groupMetrics(this.rows)};
    if(phase==='A'){
      if(this.result.saturated_steps){
        compare.status='limited';compare.interruption={phase,tick:this.tick,reason:'A 组发生电机限幅'};
        return;
      }
      super.start({preset:compare.kind,keepComparison:true});
      compare.phase='B';
      this.script.phase='B';
      return;
    }
    const a=compare.A.rows,b=compare.B.rows;
    compare.sharedInput=a.length===admittancePush.total&&a.length===b.length&&
      a.every((r,i)=>r.k===b[i].k&&r.F.every((v,j)=>v===b[i].F[j]));
    compare.status=!compare.sharedInput?'mismatch':this.result.saturated_steps?'limited':'complete';
  }
  record(){
    return {...super.record(),comparison:this.comparison?{kind:this.comparison.kind,phase:this.comparison.phase,
      status:this.comparison.status,interruption:this.comparison.interruption}:null};
  }
  stop(){
    const phase=this.script?.phase;
    super.stop();
    if(phase)this.interrupt(phase,'aborted','用户停止');
  }
  interrupt(phase,status,reason){
    this.comparison.status=status;
    this.comparison.interruption={phase,tick:this.tick,reason};
    this.comparison.partial=this.record();
  }
  step(){
    const phase=this.script?.phase;
    try{return super.step();}
    catch(e){if(phase)this.interrupt(phase,'fault',e.message);throw e;}
  }
}
