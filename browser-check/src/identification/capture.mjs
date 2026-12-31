// One row per pre-step state: q, dq, ddq, actual motor torque, sliding mask.
export const dt=.001, limit=20000, stride=35
export function createCapture(mj,plant,data,reference) {
  const {model,origin,setFriction}=plant
  const gravity=new mj.MjData(model)
  const home=model.key('home')
  const homeId=home.id
  home.delete()
  const dryType=mj.mjtConstraint.mjCNSTR_FRICTION_DOF.value
  const delay=Array.from({length:3},()=>new Float64Array(7))
  const limits=Array.from(model.actuator_ctrlrange)
  let values,index,count
  function reset(){
    values=new Float64Array(limit*stride)
    index=0;count=0
    mj.mj_resetDataKeyframe(model,data,homeId)
    setFriction(data.qvel)
    mj.mj_forward(model,data)
    for(const cmd of delay)cmd.set(data.qfrc_bias)
    data.ctrl.set(delay[0])
    mj.mj_forward(model,data)
  }
  function advance(){
    if(index>=limit)throw Error('本轮采集已完成')
    const offset=index*stride,ref=reference(index*dt,origin)
    const q=data.qpos,v=data.qvel
    values.set(q,offset);values.set(v,offset+7)
    gravity.qpos.set(q)
    mj.mj_fwdPosition(model,gravity)
    mj.mj_fwdVelocity(model,gravity)
    const g=gravity.qfrc_bias,cmd=delay[index%3]
    data.ctrl.set(cmd)
    for(let j=0;j<7;j++)cmd[j]=g[j]+120*(ref.q[j]-q[j])+12*(ref.qd[j]-v[j])
    setFriction(v)
    mj.mj_forward(model,data)
    mj.mj_step(model,data)
    // Force and acceleration still refer to the state before mj_step.
    values.set(data.qacc,offset+14)
    values.set(data.qfrc_actuator,offset+21)
    const types=data.efc_type,ctrl=data.ctrl
    if(data.ncon)throw Error('遇到接触，请复位重试')
    for(let k=0;k<data.nefc;k++)if(types[k]!==dryType)throw Error('出现额外约束，请复位重试')
    for(let j=0;j<7;j++){
      if(ctrl[j]<limits[2*j]||ctrl[j]>limits[2*j+1])throw Error('电机力矩超过限制，请复位重试')
      if(Math.abs(values[offset+7+j])>=.05){values[offset+28+j]=1;count++}
    }
    for(let k=offset;k<offset+28;k++)if(!Number.isFinite(values[k]))throw Error('样本包含无效数值')
    index++
    return ref
  }
  return {reset,advance,get count(){return count},get values(){return values},get size(){return index},
    get complete(){return index===limit},dispose(){gravity.delete()}}
}
