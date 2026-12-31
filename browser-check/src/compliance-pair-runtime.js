import {AdmittanceContactRuntime} from './admittance-contact-runtime.js';

export class CompliancePairRuntime extends AdmittanceContactRuntime{
  reset(options={}){
    super.reset({surface:this.surface??false,...options});
    this.comparison=null;
  }
  start(){
    super.start();
    this.comparison={status:'running',phase:'A',A:null,B:null,sharedPush:false,interruption:null};
    this.script.phase='A';
  }
  nextReference(f){
    return this.script?.phase==='A'?{x:0,v:0,a:0}:super.nextReference(f);
  }
  finish(script){
    super.finish();
    const c=this.comparison,{phase}=script;
    c[phase]=this.record();
    if(this.result.saturated_steps){
      c.status='limited';c.interruption={phase,k:this.tick,reason:'电机力矩限幅'};
      return;
    }
    if(phase==='A'){
      super.start();
      this.comparison=c;
      c.phase=this.script.phase='B';
    }else{
      c.sharedPush=c.A.rows.length===c.B.rows.length&&c.A.rows.every((r,i)=>r.k===c.B.rows[i].k&&r.contact.push===c.B.rows[i].contact.push);
      c.status=c.sharedPush?'complete':'mismatch';
    }
  }
  interrupt(phase,status,reason){
    const c=this.comparison;
    c.status=status;c.interruption={phase,k:this.tick,reason};c.partial=this.record();
  }
  stop(){
    const phase=this.script?.phase;
    super.stop();
    if(phase)this.interrupt(phase,'aborted','用户停止');
  }
  step(){
    const phase=this.script?.phase;
    try{return super.step();}
    catch(e){if(phase)this.interrupt(phase,'fault',e.message);throw e;}
  }
  record(){
    const group=this.comparison?.phase??null;
    const record=super.record();
    return {...record,schema:'roboarm-compliance-pair-1',group,
      controller:group==='A'?'fixed-target-impedance':'admittance-with-same-inner-loop',
      outer:group==='A'?null:record.outer};
  }
}
