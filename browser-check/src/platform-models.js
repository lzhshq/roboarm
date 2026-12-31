import {JointRuntime,MODEL_SHA256} from './p0-runtime.js';
export async function loadModel(mj,url) {
  const response=await fetch(url);if(!response.ok)throw Error('模型资源 '+response.status);
  const xml=await response.text(),vfs=new mj.MjVFS();
  try{
    await Promise.all([...new Set([...xml.matchAll(/<mesh\b[^>]*\bfile="([^"]+)"/g)].map(x=>x[1]))].map(async n=>{
      const r=await fetch('./assets/'+n);if(!r.ok)throw Error('网格 '+r.status);vfs.addBuffer('assets/'+n,new Uint8Array(await r.arrayBuffer()));
    }));
    return {model:mj.MjModel.from_xml_string(xml.replace(/meshdir="[^"]*"/,'meshdir="assets"'),vfs),xml};
  }finally{vfs.delete();}
}
export class PositionSession extends JointRuntime {
  constructor(mj,model){super(mj,model);this.mode='position';this.K=Array(7).fill(0);this.D=Array(7).fill(0);this.ended='free';this.script=null;this.pair=null;this.result=null;this.force=null;this.modelHash=MODEL_SHA256;}
  exportData(){return {...super.exportData(),rows:this.rows};}
  clearForce(){this.force=null;this.data.qfrc_applied.fill(0);}
  stop(){this.clearForce();}
  reset(){super.reset();this.ended='free';}
  step(){try{const row=super.step();Object.assign(row,{saturated:Array(7).fill(false),F:[0,0,0],source:'none',external:Array(7).fill(0),gravity:Array(7).fill(0),motor:[...this.data.qfrc_actuator]});return row;}catch(e){this.ended='fault';throw e;}}
}
