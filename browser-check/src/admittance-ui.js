import './admittance.css';

const el=id=>document.getElementById(id);
const axisName=['X','Y','Z'];
const f=(x,d=3)=>(Math.abs(x)<.5*10**-d?0:x).toFixed(d);
const labels={default:'M 2 kg · B 60 N·s/m',mass:'M 4 kg · B 60 N·s/m',damping:'M 2 kg · B 100 N·s/m'};
const blue='#0878e7',orange='#a66016',green='#087e70';

export function installAdmittanceUI(rt,{start,configure}){
  el('controls').innerHTML=`
    <div class="p3-mode"><button type="button" aria-pressed="true">外力输入</button><button type="button" id="p3-compare-mode">虚拟质量与阻尼</button></div>
    <button id="p3-push" type="button">沿 X 推 1 秒 · 10 N</button>
    <p class="p3-note">从 home 开始，0.500–1.500 s 沿世界 +X 施力。自由手拖可换轴，限于 ±10 N。</p>
    <label>外环配置 <select id="p3-config">${Object.entries(labels).map(([k,label])=>`<option value="${k}">${label}</option>`).join('')}</select></label>
    <div class="p3-info"><span>世界轴 <b id="p3-axis-readout"></b> · 虚拟刚度 400 N/m</span><button id="p3-default" type="button">恢复默认值</button></div>
    <p class="p3-note">换轴或换配置从 home 重新开始。橙环是参考位置，蓝点是实际法兰，灰十字是平衡点。</p>
    <details><summary>内环增益与读数说明</summary><p class="p3-note">平移刚度 800 N/m、阻尼 40 N·s/m；转动刚度 20 N·m/rad、阻尼 3 N·m·s/rad。外力作用于机械臂，实际位移可偏离参考。力曲线来自仿真施加值。</p></details>`;
  el('p3-data').innerHTML=`
    <div id="p3-legend" aria-label="导纳曲线图例"><span>实际位移</span><span>参考位移</span><span>仿真外力</span></div>
    <canvas id="p3-plot" width="620" height="324" tabindex="0" aria-label="两轨曲线，左右方向键移动采样游标"></canvas>
    <output id="p3-readout"></output><div id="p3-result"></div>`;
  let cursor=null,key='',summaryKey='';
  el('p3-push').onclick=()=>{cursor=null;start();};
  el('p3-config').onchange=e=>{cursor=null;configure({preset:e.target.value});};
  el('p3-default').onclick=()=>{cursor=null;configure({preset:'default',axis:0});};
  const plot=el('p3-plot'),g=plot.getContext('2d');
  const values=()=>rt.rows.length;
  let forceRows,scanned=0,edges=[],spans=[],openSpan=null;
  function scanForce(){
    if(forceRows!==rt.rows){
      forceRows=rt.rows;scanned=0;edges=[];spans=[];openSpan=null;
    }
    for(;scanned<forceRows.length;scanned++){
      const row=forceRows[scanned],hasForce=row.reference.f!==0;
      if(hasForce===(openSpan!==null))continue;
      edges.push(scanned);
      if(hasForce)openSpan=row.k*rt.dt;
      else{spans.push([openSpan,row.k*rt.dt]);openSpan=null;}
    }
  }
  function draw(){
    if(el('curves').hidden||!plot.clientWidth)return;
    const n=values();
    const index=Math.min(n-1,cursor??n-1);
    const row=rt.rows[index], r=row?.reference??{x:0,actual:0,error:0,f:0};
    const id=`${rt.run}:${n}:${index}:${rt.ended}`;
    if(id===key)return;
    key=id;
    const duration=Math.max(rt.trial?.total*rt.dt||.001,rt.tick*rt.dt,n===0?3.5:0);
    const left=60,right=592,x=t=>left+(right-left)*t/duration;
    const stride=Math.max(1,Math.ceil(n/500));
    const points=[];
    for(let i=0;i<n;i+=stride)points.push(rt.rows[i]);
    if(n&&points.at(-1)!==rt.rows[n-1])points.push(rt.rows[n-1]);
    scanForce();
    const forcePoints=Array.from(new Set([...points,...edges.map(i=>rt.rows[i])])).sort((a,b)=>a.k-b.k);
    let extent=5;
    for(const p of points)extent=Math.max(extent,Math.abs(p.reference.x*1000),Math.abs(p.reference.actual*1000));
    extent=5*Math.ceil(extent/5);
    g.clearRect(0,0,plot.width,plot.height);g.font='17px system-ui';
    function rowPlot(top,height,unit,range,series){
      const y=a=>top+(range-a)*height/(2*range);
      g.fillStyle='#526477';g.fillText(unit,8,top+20);
      for(const v of [range,0,-range]){
        g.fillText(String(v),8,y(v)+4);
        g.strokeStyle='#dbe7f5';g.lineWidth=1;g.beginPath();g.moveTo(left,y(v));g.lineTo(right,y(v));g.stroke();
      }
      g.save();g.beginPath();g.rect(left,top,right-left,height);g.clip();
      g.fillStyle='#087e7014';
      for(const [start,end] of spans)g.fillRect(x(start),top,x(end)-x(start),height);
      if(openSpan!==null)g.fillRect(x(openSpan),top,x(rt.tick*rt.dt)-x(openSpan),height);
      for(const [pick,color,dash,step] of series){
        const samples=step?forcePoints:points;
        g.strokeStyle=color;g.lineWidth=2.8;g.setLineDash(dash);g.beginPath();g.moveTo(x(0),y(0));
        let previous=0;
        for(const p of samples){
          const value=pick(p.reference);
          if(step){g.lineTo(x(p.k*rt.dt),y(previous));g.lineTo(x(p.k*rt.dt),y(value));}
          g.lineTo(x(p.time),y(value));previous=value;
        }
        if(!n){g.fillStyle=color;g.fillRect(left,Math.round(y(0))-2,5,5);}
        g.stroke();
      }
      g.setLineDash([]);g.lineWidth=1;g.strokeStyle='#667f9d';
      if(row){g.beginPath();g.moveTo(x(row.time),top);g.lineTo(x(row.time),top+height);g.stroke();}
      g.restore();
    }
    rowPlot(16,130,'mm',extent,[[r=>1000*r.actual,blue,[]],[r=>1000*r.x,orange,[7,5]]]);
    rowPlot(177,114,'N',10,[[r=>r.f,green,[],true]]);
    g.fillStyle='#526477';g.fillText('0 s',left,316);g.textAlign='right';g.fillText(f(duration,3)+' s',right,316);g.textAlign='left';
    el('p3-readout').textContent=`${f(row?.time??0)} s · 世界 ${axisName[rt.axis]} · 参考 ${f(1000*r.x)} / 实际 ${f(1000*r.actual)} mm · 误差 ${f(1000*r.error)} mm · 仿真外力 ${f(r.f,2)} N`;
  }
  plot.onkeydown=e=>{
    if(!['ArrowLeft','ArrowRight'].includes(e.key)||!values())return;
    e.preventDefault();cursor=Math.max(0,Math.min(values()-1,(cursor??values()-1)+(e.key==='ArrowLeft'?-1:1)));draw();
  };
  plot.onpointermove=e=>{
    const b=plot.getBoundingClientRect(),n=values();
    const t=Math.max(0,Math.min(1,((e.clientX-b.left)/b.width*620-60)/532))*Math.max(rt.trial?.total*rt.dt||.001,rt.tick*rt.dt);
    cursor=Math.max(0,Math.min(n-1,Math.round(t/rt.dt)-1));draw();
  };
  plot.onpointerleave=()=>{cursor=null;draw();};
  return {draw,refresh(){
    for(const id of ['p3-push','p3-config','p3-default'])el(id).disabled=!!rt.fault||!!rt.script;
    el('p3-config').value=rt.preset;
    el('p3-axis-readout').textContent=axisName[rt.axis];
    const m=rt.result;
    const id=`${rt.run}:${rt.ended}`;
    if(id!==summaryKey){
      summaryKey=id;
      el('p3-result').innerHTML=m?`
        <b>本轮 · ${labels[rt.preset]}</b>
        <span>峰值 · 参考 ${f(m.reference_peak_mm)} / 实际 ${f(m.actual_peak_mm)} mm</span>
        <span>受力末 200 ms · ${f(m.loaded_reference_mm)} / ${f(m.loaded_actual_mm)} mm</span>
        <span>实验末 200 ms · ${f(m.tail_reference_mm)} / ${f(m.tail_actual_mm)} mm</span>
        <span>三维误差峰值 ${f(m.peak_3d_error_mm)} mm · 横向漂移峰值 ${f(m.peak_lateral_mm)} mm · 限幅 ${m.saturated_steps} 步</span>`
        :rt.ended==='aborted'?'本轮已中止，保留已记录曲线。':'';
    }
    draw();
  }};
}
