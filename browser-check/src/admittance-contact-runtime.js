import {AdmittanceRuntime,admittanceLimits} from './admittance-runtime.js';

export const elasticPlane=Object.freeze({d:.015,K:600,B:8});

export function flangeContact(y,w,push,enabled){
  const penetration=enabled?Math.max(0,y-elasticPlane.d):0;
  const reaction=penetration>0?-(elasticPlane.K*penetration+elasticPlane.B*Math.max(0,w)):0;
  return {y,w,penetration,push,reaction,total:push+reaction};
}

export function contactMetrics(rows,dt){
  const events={touch:null,release:null,separate:null};
  let separations=0,touches=0,loaded=0,penetration=0,reaction=0,prev=false;
  for(const r of rows){
    const {penetration:d,reaction:f,push}=r.contact;
    const pressed=d>0;
    if(pressed){
      loaded++;
      if(!prev){touches++;events.touch??=r.k;}
    }else if(prev){separations++;events.separate??=r.k;}
    if(!push&&rows[r.k-1]?.contact.push>0)events.release=r.k;
    penetration=Math.max(penetration,d);
    reaction=Math.max(reaction,-f);
    prev=pressed;
  }
  return {events,touches,separations,contact_s:loaded*dt,peak_penetration_mm:1000*penetration,
    peak_reaction_N:reaction,still_in_contact:prev};
}

export class AdmittanceContactRuntime extends AdmittanceRuntime{
  reset({surface=this.surface??true}={}){
    super.reset({axis:0,preset:'default'});
    this.surface=surface;
    this.episode={touch:null,release:null,separate:null};
    this.rawFault=null;this.pendingContact=null;this.appliedContact=null;
  }
  start(){
    super.start({preset:'default'});
    this.trial={...this.trial,surface:this.surface};
  }
  stepInput(s,script,k){
    if(!script)return [0,0,0];
    const push=k>=this.trial.on&&k<this.trial.off?10:0;
    const c=flangeContact(s.p[0]-this.anchor[0],s.v[0],push,this.surface);
    if(!Object.values(c).every(Number.isFinite)||Math.abs(c.reaction)>admittanceLimits.force||Math.abs(c.total)>admittanceLimits.force){
      this.rawFault={k,...c};
      throw Error(`虚拟面力保护：反力 ${c.reaction} N，合力 ${c.total} N`);
    }
    this.pendingContact=c;
    return [c.total,0,0];
  }
  acceptReference(reference,row){
    super.acceptReference(reference,row);
    const c=this.pendingContact;
    row.contact={...c,applied_torque:Array.from(this.plant.data.qfrc_applied)};
    const previous=this.rows.at(-1)?.contact;
    if(c.penetration>0)this.episode.touch??=row.k;
    if(c.penetration===0&&previous?.penetration>0)this.episode.separate??=row.k;
    if(!c.push&&previous?.push>0)this.episode.release??=row.k;
    this.appliedContact=c;
  }
  clearForce(){
    super.clearForce();
    this.appliedContact=null;
  }
  step(){
    if(this.script)return super.step();
  }
  finish(){
    super.finish();
    const contact=contactMetrics(this.rows,this.dt);
    // The force log is sampled before each step; the final pose is sampled after.
    contact.still_in_contact=this.surface&&this.pose.p[0]-this.anchor[0]>elasticPlane.d;
    this.result={...this.result,...contact};
  }
  record(){
    return {...super.record(),schema:'roboarm-admittance-contact-1',surface:this.surface,plane:elasticPlane,
      contact_events:{...this.episode},raw_fault:this.rawFault};
  }
}
