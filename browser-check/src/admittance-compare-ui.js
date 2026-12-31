import {groupLabel} from './admittance-compare-runtime.js';

const el=id=>document.getElementById(id), n=3500, dt=.001;
const f=(x,d=3)=>(Math.abs(x)<.5*10**-d?0:x).toFixed(d);
const signed=x=>(x>=.0005?'+':'')+f(x);
const signals={actual:'实测 X',x:'参考 X',error:'跟踪误差 X'};
const questions={mass:'同样推 1 秒，加大虚拟质量后，起步慢了，最大位移也一定更小吗？',
  damping:'同样推 1 秒，加大阻尼后，峰值位移和撤力后的末段偏移都会变小吗？'};
const blue='#0878e7',orange='#a66016',green='#087e70';

export function installAdmittanceComparisonUI(rt,{start,configure}){
  el('controls').innerHTML=`
    <div class="p3-mode"><button type="button" id="p3-input-mode">外力输入</button><button type="button" aria-pressed="true">虚拟质量与阻尼</button></div>
    <p class="p3-note" id="p3-ab-question"></p>
    <div class="p3-mode"><button id="p3-ab-mass" type="button">改质量</button><button id="p3-ab-damping" type="button">改阻尼</button></div>
    <button id="p3-ab-run" type="button">运行 A/B</button>
    <output id="p3-ab-phase"></output>
    <div id="p3-ab-config" class="p3-note"></div>
    <p class="p3-note">各组从同一 home 开始 · 世界 +X 10 N · 0.500–1.500 s · K 400 N/m</p>
    <details><summary>共用内环</summary><p class="p3-note">平移 800 N/m、40 N·s/m；转动 20 N·m/rad、3 N·m·s/rad。</p></details>`;
  el('p3-data').innerHTML=`
    <div class="p3-ab-toolbar"><label>上轨 <select id="p3-ab-signal">${Object.entries(signals).map(([key,label])=>`<option value="${key}">${label}</option>`).join('')}</select></label>
    <div id="p3-legend" aria-label="对照曲线图例"><span>A 实线</span><span>B 虚线</span><span id="p3-ab-force-legend">仿真外力</span></div></div>
    <canvas id="p3-ab-plot" width="620" height="255" tabindex="0" aria-label="A/B 曲线，方向键移动同一步游标"></canvas>
    <div class="p3-ab-toolbar" aria-label="快捷读数"><button id="p3-ab-early" type="button">受力 100 ms</button><button id="p3-ab-release" type="button">撤力边界</button><button id="p3-ab-tail" type="button">实验末段</button></div>
    <output id="p3-ab-readout"></output><div id="p3-ab-result"></div>`;
  let signal='actual',cursor=null,tail=false,finished=null,key='',summaryKey='';
  const g=el('p3-ab-plot').getContext('2d'),plot=g.canvas;
  el('p3-ab-run').onclick=()=>{cursor=null;tail=false;finished=null;start();};
  for(const k of ['mass','damping'])el('p3-ab-'+k).onclick=()=>{cursor=null;tail=false;finished=null;configure(k);};
  el('p3-ab-signal').onchange=e=>{signal=e.target.value;draw();};
  function seek(k,average=false){cursor=k;tail=average;draw();}
  el('p3-ab-early').onclick=()=>seek(599);
  el('p3-ab-release').onclick=()=>seek(1499);
  el('p3-ab-tail').onclick=()=>seek(3499,true);
  const dataset=()=>{
    const c=rt.comparison;
    if(!c)return [[],[]];
    return [c.A?.rows??(c.phase==='A'?rt.rows:[]),c.B?.rows??(c.phase==='B'?rt.rows:[])];
  };
  function draw(){
    if(el('curves').hidden||!plot.clientWidth)return;
    const c=rt.comparison,[a,b]=dataset();
    if(c?.status==='complete'&&finished!==c){finished=c;cursor=599;tail=false;}
    const k=cursor??Math.max(0,(c?.phase==='B'?b:a).length-1);
    const cache=`${rt.run}:${a.length}:${b.length}:${signal}:${k}:${tail}:${c?.status}`;
    if(cache===key)return;
    key=cache;
    const left=65,right=597, x=t=>left+(right-left)*t/3.5;
    const select=row=>1000*row.reference[signal];
    const sample=rows=>rows.filter((_,i)=>i%7===0||i===rows.length-1);
    const traces=[sample(a),sample(b)];
    const extent=5*Math.ceil(Math.max(5,...traces.flatMap(rows=>rows.map(r=>Math.abs(select(r)))))/5);
    const y=(v,top,height,range)=>top+height*(range-v)/(2*range);
    const line=(color,x1,y1,x2,y2)=>{g.beginPath();g.strokeStyle=color;g.moveTo(x1,y1);g.lineTo(x2,y2);g.stroke();};
    function grid(top,height,range,unit){
      g.fillStyle='#526477';g.fillText(unit,7,top+20);
      g.lineWidth=1;
      for(const v of [range,0,-range]){
        const py=y(v,top,height,range);
        g.fillText(String(v),7,py+5);line(v===0?'#a4b8ce':'#dbe7f5',left,py,right,py);
      }
    }
    function path(rows,top,height,range,pick,color,dash,force=false){
      if(!rows.length)return;
      g.strokeStyle=color;g.lineWidth=2.6;g.setLineDash(dash);g.beginPath();g.moveTo(x(0),y(0,top,height,range));
      let last=0;
      for(const row of rows){
        const v=pick(row);
        if(force){const px=x(row.k*dt);g.lineTo(px,y(last,top,height,range));g.lineTo(px,y(v,top,height,range));}
        g.lineTo(x(row.time),y(v,top,height,range));last=v;
      }
      g.stroke();g.setLineDash([]);
    }
    g.clearRect(0,0,plot.width,plot.height);g.font='17px system-ui';
    grid(15,108,extent,'mm');grid(151,72,10,'N');
    if(a.length>500){
      g.fillStyle='#087e7016';
      const w=x(Math.min(a.length,1500)*dt)-x(.5);
      g.fillRect(x(.5),15,w,108);g.fillRect(x(.5),151,w,72);
    }
    path(traces[0],15,108,extent,select,blue,[]);
    path(traces[1],15,108,extent,select,orange,[8,5]);
    const force=rows=>[rows[0],rows[500],rows[1500],rows.at(-1)].filter(Boolean);
    path(force(a),151,72,10,r=>r.reference.f,c?.sharedInput?green:blue,[],true);
    if(!c?.sharedInput)path(force(b),151,72,10,r=>r.reference.f,orange,[8,5],true);
    if(a.length||b.length)line('#667f9d',x((k+1)*dt),13,x((k+1)*dt),224);
    g.fillStyle='#526477';g.fillText('0 s',left,249);g.textAlign='right';g.fillText('3.500 s',right,249);g.textAlign='left';
    const read=(rows,group)=>{
      if(tail)return c?.[group]?.samples?f(c[group].samples.tail[signal==='x'?'reference_mm':signal==='actual'?'actual_mm':'error_mm'])+' mm':'未采到';
      return rows[k]?f(select(rows[k]))+' mm':'未采到';
    };
    const forceAt=rows=>rows[k]?`${f(rows[k].reference.f,1)} N`:'未采到';
    const forceRead=tail?'':c?.sharedInput?` · 共用外力 ${forceAt(a)}`:
      a[k]||b[k]?` · 外力 A ${forceAt(a)} / B ${forceAt(b)}`:'';
    el('p3-ab-readout').textContent=`${tail?'末 200 ms 均值':f((a.length||b.length?(k+1)*dt:0))+' s'} · ${signals[signal]} · A ${read(a,'A')} / B ${read(b,'B')}${forceRead}`;
    const legend=el('p3-ab-force-legend');
    legend.textContent=c?.sharedInput?'共用仿真外力':'仿真外力 · 分组未核对';
    legend.dataset.shared=String(!!c?.sharedInput);
  }
  plot.onkeydown=e=>{
    if(!['ArrowLeft','ArrowRight'].includes(e.key))return;
    e.preventDefault();
    seek(Math.max(0,Math.min(n-1,(cursor??Math.max(...dataset().map(a=>a.length-1),0))+(e.key==='ArrowLeft'?-1:1))));
  };
  plot.onpointermove=e=>{
    const b=plot.getBoundingClientRect();
    const t=((e.clientX-b.left)/b.width*620-65)/532;
    seek(Math.max(0,Math.min(n-1,Math.round(t*n)-1)));
  };
  return {draw,refresh(){
    const c=rt.comparison,option=rt.comparisonKind,active=!!rt.script;
    for(const k of ['mass','damping']){el('p3-ab-'+k).disabled=active||!!rt.fault;el('p3-ab-'+k).setAttribute('aria-pressed',String(k===option));}
    el('p3-ab-run').disabled=active||!!rt.fault;
    el('p3-ab-question').textContent=questions[option];
    el('p3-ab-config').textContent=`A ${groupLabel.default} / B ${groupLabel[option]}`;
    const statuses={complete:'A/B 完成',running:`${c?.phase} 组 · ${rt.tick} / 3500 步`,mismatch:'输入不一致',limited:`${c?.phase} 组 · 电机限幅`,
      aborted:`${c?.interruption?.phase} 组中止 · 第 ${c?.interruption?.tick} 步`,
      fault:`${c?.interruption?.phase} 组故障 · 最后有效 tick ${c?.interruption?.tick}`};
    el('p3-ab-phase').textContent=c?statuses[c.status]:'就绪 · 先运行 A';
    const signature=`${rt.run}:${c?.status}:${c?.interruption?.tick}`;
    if(signature!==summaryKey){
      summaryKey=signature;
      const out=el('p3-ab-result');
      if(c?.status==='complete'){
        const {A,B}=c,a=A.samples,b=B.samples;
        const row=(title,x,y,ax='',bx='')=>`<tr><th scope="row">${title}</th><td>${f(x)}${ax}</td><td>${f(y)}${bx}</td><td>${signed(y-x)}</td></tr>`;
        const diffs=[b.after100.actual_mm-a.after100.actual_mm,b.actualPeak.mm-a.actualPeak.mm,b.tail.actual_mm-a.tail.actual_mm];
        const behavior=v=>Math.abs(v)<.001?'与 A 的差小于 0.001 mm':v<0?'小于 A':'大于 A';
        const varying=[a,b].some(s=>s.tail_span_mm>=.1);
        out.innerHTML=`<table><caption>世界 X · mm，时间自各组开始计</caption><thead><tr><th>本轮指标</th><th>A</th><th>B</th><th>B−A</th></tr></thead><tbody>
          ${row('100 ms 实测',a.after100.actual_mm,b.after100.actual_mm)}
          ${row('参考峰值',a.referencePeak.mm,b.referencePeak.mm,'<small>'+f(a.referencePeak.time_s)+' s</small>','<small>'+f(b.referencePeak.time_s)+' s</small>')}
          ${row('实测峰值',a.actualPeak.mm,b.actualPeak.mm,'<small>'+f(a.actualPeak.time_s)+' s</small>','<small>'+f(b.actualPeak.time_s)+' s</small>')}
          ${row('末段实测均值',a.tail.actual_mm,b.tail.actual_mm)}</tbody></table>
          <p>本轮 B 的 100 ms 实测位移${behavior(diffs[0])}，实测峰值${behavior(diffs[1])}，末段均值${behavior(diffs[2])}。${varying?'末段仍有波动，均值不表示已经稳定。':''}</p>
          <details><summary>完整读数与限幅</summary>
            <p>受力 100 ms 参考 ${f(a.after100.reference_mm)} / ${f(b.after100.reference_mm)} mm；撤力边界参考 ${f(a.release.reference_mm)} / ${f(b.release.reference_mm)} mm，实测 ${f(a.release.actual_mm)} / ${f(b.release.actual_mm)} mm。</p>
            <p>参考峰值速率 ${f(A.result.reference_speed_peak_mm_s)} / ${f(B.result.reference_speed_peak_mm_s)} mm/s；跟踪误差峰值 ${f(A.result.peak_error_mm)} / ${f(B.result.peak_error_mm)} mm；横向漂移峰值 ${f(A.result.peak_lateral_mm)} / ${f(B.result.peak_lateral_mm)} mm；限幅 ${A.result.saturated_steps} / ${B.result.saturated_steps} 步。</p>
          </details>`;
      }else{
        out.textContent=c&&c.status!=='running'?`${statuses[c.status]}。保留已采数据，本轮无双组结论。`:'';
      }
    }
    draw();
  }};
}
