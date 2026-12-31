import {difference,norm,rotationLog} from './cartesian-controller.js';
const q=id=>document.getElementById(id);
const axes=['X','Y','Z'],degrees=180/Math.PI;
const f=(x,n=3)=>(Math.abs(x)<.5*10**-n?0:x).toFixed(n);
const label={'rotation-step':'+Z 目标 +5°','pure-couple':'+Z 纯力偶 2 N·m'};
const colors={actual:'#0878e7',desired:'#a66016',moment:'#087e70',error:'#8051ad',drift:'#425569'};
export function installAttitudeUI(rt,{start,refresh,say,axisView,pause}){
  q('p2-attitude-controls').innerHTML=`
    <div class="p2-attitude-presets"><button id="p2-rotation-step">+Z 目标 +5°</button>
    <button id="p2-pure-couple">+Z 纯力偶 2 N·m</button></div>
    <p class="p2-note">预设从 home 开始。姿态目标与纯力偶绕法兰中心，位置目标保持；实际中心可漂移。</p>
    <div class="p2-direction-view"><label>世界旋转轴 <select id="p2-rotation-axis">${axes.map((a,i)=>`<option value="${i}">+${a}</option>`).join('')}</select></label>
    <button id="p2-attitude-top" type="button">沿轴观察</button></div>
    <div class="p2-attitude-nudge"><button id="p2-rot-minus">目标 −1°</button><button id="p2-rot-plus">目标 +1°</button><button id="p2-rot-home">恢复初始姿态</button></div>
    <p class="p2-note">实线：实际法兰轴；虚线：目标法兰轴。红 X、绿 Y、蓝 Z。暂停时力偶仅预览，运行后重新拖动施加。</p>`;
  q('p2-attitude-data').innerHTML=`
    <div id="p2-attitude-legend" aria-label="姿态曲线图例">
      <span style="--c:${colors.actual}">实际角</span><span style="--c:${colors.desired}">目标角</span><span style="--c:${colors.error}">姿态误差</span>
      <span style="--c:${colors.moment}">外加纯力偶</span><span style="--c:${colors.drift}">中心漂移</span>
    </div>
    <canvas id="p2-attitude-plot" width="620" height="368" tabindex="0" aria-label="姿态曲线，方向键查看采样"></canvas>
    <output id="p2-attitude-readout" class="p2-note"></output>
    <div id="p2-attitude-result"></div>`;
  for(const id of Object.keys(label))q('p2-'+id).onclick=()=>{cursor=null;start('attitude',id);};
  q('p2-rotation-axis').onchange=e=>{pause();rt.attitudeAxis=+e.target.value;refresh();};
  q('p2-attitude-top').onclick=()=>axisView(rt.attitudeAxis);
  const change=(base,step)=>{
    if(!rt.rotateTarget(base,rt.attitudeAxis,step/degrees))say('目标姿态相对 home 限于 20°，或预设正在锁定。');
    else rt.recordRotation();
    refresh();
  };
  q('p2-rot-minus').onclick=()=>change(rt.Rd,-1);
  q('p2-rot-plus').onclick=()=>change(rt.Rd,1);
  q('p2-rot-home').onclick=()=>change(rt.initial.R,0);
  const plot=q('p2-attitude-plot'),g=plot.getContext('2d');
  const rowSet=()=>rt.rows.length>rt.viewStart||rt.script||rt.viewStart===0?{rows:rt.rows,start:rt.viewStart,initial:rt.initial}:
    {rows:rt.attitudeRecord?.rows??rt.rows,start:0,initial:rt.attitudeRecord?.initial??rt.initial};
  let cursor=null,paintKey='',resultKey='';
  const cache=new WeakMap();
  function samples(rows,start,initial){
    let data=cache.get(rows);
    if(!data||data.start!==start){data={start,n:start,points:[]};cache.set(rows,data);}
    for(;data.n<rows.length;data.n++){
      const r=rows[data.n];
      data.points.push({actual:rotationLog(r.R,initial.R).map(x=>x*degrees),target:rotationLog(r.Rd,initial.R).map(x=>x*degrees),
        error:r.attitude_rad*degrees,M:r.M,drift:1000*norm(difference(r.p,initial.p)),time:r.time});
    }
    return data.points;
  }
  function draw(){
    if(q('curves').hidden||!plot.clientWidth)return;
    const {rows,start,initial}=rowSet(), a=rt.attitudeAxis;
    const points=samples(rows,start,initial), fallback={
      actual:rotationLog(rt.pose.R,rt.initial.R).map(x=>x*degrees),target:rotationLog(rt.Rd,rt.initial.R).map(x=>x*degrees),
      M:rt.M,error:norm(rotationLog(rt.Rd,rt.pose.R))*degrees,drift:1000*norm(difference(rt.pose.p,rt.initial.p)),time:rt.tick*rt.dt,
    };
    const v=cursor==null?points.at(-1)??fallback:points[Math.min(cursor,points.length-1)]??fallback;
    const key=JSON.stringify([rt.run,a,start,points.length,cursor,rt.ended,rt.script?.total,fallback]);
    if(key===paintKey)return;
    paintKey=key;
    const startTime=rows[start]?rows[start].k*rt.dt:0;
    const end=rt.script?.kind==='attitude'?rt.script.total*rt.dt:Math.max(startTime+.001,points.at(-1)?.time??1);
    const x=t=>74+(plot.width-90)*(t-startTime)/(end-startTime);
    g.clearRect(0,0,plot.width,plot.height);g.font='18px system-ui';
    const channel=(y,h,unit,curves,min,max)=>{
      for(const [fn] of curves)for(const p of points){const n=fn(p);min=Math.min(min,n);max=Math.max(max,n);}
      const scale=n=>y+h-h*(n-min)/(max-min);
      g.fillStyle='#526477';g.fillText(unit,8,y+24);
      for(const tick of [min,max]){
        g.fillText(f(tick,1),10,scale(tick)+6);g.strokeStyle='#dbe7f5';g.lineWidth=1;
        g.beginPath();g.moveTo(x(startTime),scale(tick));g.lineTo(x(end),scale(tick));g.stroke();
      }
      for(const [fn,color,dashed] of curves){
        g.strokeStyle=color;g.fillStyle=color;g.lineWidth=2.3;g.setLineDash(dashed?[6,4]:[]);g.beginPath();
        if(startTime===0&&points.length)g.moveTo(x(0),scale(0));
        for(const p of points)g.lineTo(x(p.time),scale(fn(p)));
        if(!points.length)g.fillRect(x(startTime)-2,scale(fn(fallback))-2,5,5);
        g.stroke();g.setLineDash([]);
      }
      if(points.length){
        g.strokeStyle='#8295aa';g.lineWidth=1;g.beginPath();g.moveTo(x(v.time),y);g.lineTo(x(v.time),y+h);g.stroke();
      }
    };
    channel(16,99,'°',[[p=>p.actual[a],colors.actual],[p=>p.target[a],colors.desired,true],[p=>p.error,colors.error,true]],-5,5);
    channel(136,82,'N·m',[[p=>p.M[a],colors.moment]],-2,2);
    channel(242,83,'mm',[[p=>p.drift,colors.drift]],0,.25);
    g.fillText(f(startTime,2)+' s',74,354);g.fillText(f(end,2)+' s',plot.width-68,354);
    q('p2-attitude-readout').textContent=`${f(v.time)} s · 世界 ${axes[a]} 实际 ${f(v.actual[a])}° / 目标 ${f(v.target[a])}° · 误差 ${f(v.error)}° · 力偶 ${f(v.M[a])} N·m · 漂移 ${f(v.drift)} mm`;
  }
  const n=()=>{const {rows,start}=rowSet();return rows.length-start;};
  plot.onkeydown=e=>{
    if(!['ArrowLeft','ArrowRight'].includes(e.key))return;
    e.preventDefault();cursor=Math.max(0,Math.min(n()-1,(cursor??n()-1)+(e.key==='ArrowLeft'?-1:1)));draw();
  };
  plot.onpointermove=e=>{
    const r=plot.getBoundingClientRect();
    cursor=Math.max(0,Math.min(n()-1,Math.round(((e.clientX-r.left)/r.width*plot.width-74)/(plot.width-90)*(n()-1))));draw();
  };
  plot.onpointerleave=()=>{cursor=null;draw();};
  return {
    draw,refresh(){
      const locked=!!rt.script||!!rt.fault;
      for(const id of [...Object.keys(label),'rotation-axis','rot-minus','rot-plus','rot-home'])q('p2-'+id).disabled=locked;
      q('p2-rotation-axis').value=rt.attitudeAxis;
      const records=Object.values(rt.attitudeResults).sort((a,b)=>b.run_id-a.run_id);
      const sig=records.map(r=>r.run_id).join();
      if(sig!==resultKey){
        resultKey=sig;
        q('p2-attitude-result').innerHTML=records.map(({trial,result:m})=>{
          const recovery=m.always_in_band?'始终在 0.5° 内':m.recovery_s==null?'观察期内未回到 0.5° 内':`撤力后 ${f(m.recovery_s)} s 回到 0.5° 内`;
          return `<div class="p2-result-row"><b>${label[trial.id]}</b>
            <span>目标 Z ${f(m.target_deg)}° · 末态实际 Z ${f(m.final_axis_deg)}°</span>
            <span>最大转角 ${f(m.peak_turn_deg)}° · 末态姿态误差 ${f(m.final_error_deg)}°</span>
            <span>法兰中心漂移峰值 ${f(m.peak_drift_mm)} mm · 末态 ${f(m.final_drift_mm)} mm · 限幅 ${m.saturated_steps} 步</span>
            ${trial.off?`<span>${recovery}</span>`:''}</div>`;
        }).join('');
      }
      draw();
    },
  };
}
