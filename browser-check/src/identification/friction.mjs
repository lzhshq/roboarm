import {updateFriction,checkFrictionModel} from "../../../simulator/friction.js";
// Independent states, not a forward rollout. The order spreads out speeds early.
// At each speed the return pass visits exactly the same 21 offsets in reverse.
export const speeds = [.16,.45,.07,.65,.12,.035,.27,.05,.35,.095,.21,.55,.02]
export const offsets = Array.from({length:21},(_,i)=>(i-10)*.02)
export const pairCount = speeds.length * offsets.length
export const period = speeds.reduce((s,v)=>s+.8/v,0)

// Both forward dynamics and prescribed sweeps update the same dry-friction law.
export function createPlant(mj,model) {
  const state=new mj.MjData(model)
  const home=model.key('home')
  try { mj.mj_resetDataKeyframe(model,state,home.id) }
  finally { home.delete() }
  const origin=Float64Array.from(state.qpos)
  checkFrictionModel(model)
  const setFriction=v=>updateFriction(model,v)
  function solve(axis,offset,v){
    state.qpos.set(origin)
    state.qpos[axis]+=offset
    state.qvel.fill(0)
    state.qvel[axis]=v
    state.qacc.fill(0)
    // Frozen reference plant, matching fr3_blind_two_step.collect_training.
    // Neither this hidden bound nor its transition speed goes into the estimator.
    setFriction(state.qvel)
    mj.mj_inverse(model,state)
    const torque=state.qfrc_inverse[axis]
    if(state.ncon||!Number.isFinite(torque)||torque<=model.actuator_ctrlrange[2*axis]||torque>=model.actuator_ctrlrange[2*axis+1])
      throw Error('接触、力矩越界或计算异常，请复位后重试')
    return torque
  }
  return {solve,state,model,setFriction,origin}
}

// Nonnegative least squares for three columns. Enumerate active sets and
// orthogonalize each small system. Each velocity has equal numbers of pairs.
function solveAt(rows,t){
  const cols=[rows.map(()=>1),rows.map(p=>p.v)]
  cols.push(rows.map(p=>Math.exp(-((p.v/t)**2))))
  const y=rows.map(p=>p.mean)
  const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0)
  let best={loss:Infinity}
  for(let mask=1;mask<1<<cols.length;mask++){
    const ids=cols.map((_,k)=>k).filter(k=>mask&(1<<k))
    const basis=[],r=[],z=[],p=[0,0,0,t]
    for(const i of ids){
      let v=cols[i].slice(),line=[]
      for(const u of basis){
        const w=dot(v,u)
        line.push(w)
        v=v.map((x,k)=>x-w*u[k])
      }
      const norm=Math.sqrt(dot(v,v))
      if(norm<1e-10)break
      const u=v.map(x=>x/norm)
      basis.push(u);r.push([...line,norm]);z.push(dot(u,y))
    }
    if(z.length!==ids.length)continue
    for(let k=ids.length-1;k>=0;k--){
      for(let a=k+1;a<ids.length;a++)z[k]-=r[a][k]*p[ids[a]]
      p[ids[k]]=z[k]/r[k][k]
    }
    if(p.some(x=>x<0||!Number.isFinite(x)))continue
    const loss=rows.reduce((sum,g)=>sum+(predict(p,g.v)-g.mean)**2,0)
    if(loss<best.loss)best={p,loss}
  }
  return best
}
export function predict([c,b,d,t],v){
  return c+b*v+d*Math.exp(-((v/t)**2))
}
export function fit(rows){
  const samples=rows.flatMap(g=>g.pairs)
  const score=({p})=>({p,rmse:Math.sqrt(samples.reduce((sum,s)=>sum+(predict(p,s.v)-s.half)**2,0)/samples.length)})
  if(rows.length<5)return null
  const grid=Array.from({length:24},(_,i)=>.01*100**(i/23))
  const candidates=grid.map(t=>solveAt(rows,t))
  let best=candidates.reduce((a,b)=>a.loss<b.loss?a:b)
  const k=candidates.indexOf(best)
  let lo=grid[Math.max(0,k-1)],hi=grid[Math.min(23,k+1)]
  // Bounded scalar search with exponent 2, as in the offline fit.
  const ratio=(Math.sqrt(5)-1)/2
  let a=solveAt(rows,hi-ratio*(hi-lo)), b=solveAt(rows,lo+ratio*(hi-lo))
  while(hi-lo>1e-12){
    if(a.loss<b.loss){hi=b.p[3];b=a;a=solveAt(rows,hi-ratio*(hi-lo))}
    else {lo=a.p[3];a=b;b=solveAt(rows,lo+ratio*(hi-lo))}
  }
  for(const c of [a,b])if(c.loss<best.loss)best=c
  return score(best)
}

export function sweep(plant,axis){
  let at=0
  const events=[]
  for(const v of speeds){
    for(const sign of [1,-1]){
      for(let i=0;i<21;i++){
        const slot=sign===1?i:20-i
        events.push({at:at+i*.02/v,sign,v,slot,offset:offsets[slot]})
      }
      at+=.4/v
    }
  }
  const pos=[],groups=[],pairs=[]
  const state={axis,time:0,groups,pairs,model:null,finished:false,v:0,offset:-.2,torque:0}
  let next=0
  state.advance=time=>{
    if(!Number.isFinite(time)||time<state.time)throw Error('扫速时刻无效')
    state.time=Math.min(time,period)
    while(next<events.length&&events[next].at<=state.time+1e-10){
      const {sign,v,slot,offset}=events[next++]
      const value=plant.solve(axis,offset,v*sign)
      if(sign>0)pos[slot]=value
      else {
        const plus=pos[slot]
        pairs.push({v,offset,plus,minus:value,half:(plus-value)/2})
        if(slot===0){
          const batch=pairs.slice(-21)
          groups.push({v,pairs:batch,mean:batch.reduce((a,b)=>a+b.half,0)/21})
          state.model=fit(groups)
        }
      }
    }
    const now=events[next-1]
    state.finished=next===events.length
    state.v=now.v*now.sign
    state.offset=state.finished?-.2:now.offset+state.v*(state.time-now.at)
    state.torque=plant.solve(axis,state.offset,state.v)
    return state
  }
  return state.advance(0)
}
