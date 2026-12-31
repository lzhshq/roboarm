import {difference,ellipsoidRadii,principalComponents} from './cartesian-controller.js';
import {directionPresets} from './cartesian-runtime.js';

const q=id=>document.getElementById(id);
const f=(x,n=2)=>(Math.abs(x)<.5*10**-n?0:x).toFixed(n);
const triple=(p,n)=>p.map(x=>f(x,n)).join(' / ');
const node=tag=>document.createElement(tag);
const worldAxes=['X','Y','Z'];
const principalColors=['#bc4358','#237b69','#6e57ab'];
const mm=(p,anchor)=>difference(p,anchor).map(x=>1000*x);

export function installDirectionUI(rt,{start,pause,refresh,topView,say}){
  q('p2-direction-controls').innerHTML=`
    <div class="p2-direction-presets">
      ${Object.entries(directionPresets).map(([key,p])=>`<button id="p2-dir-${key}" data-trial="${key}">${p.label}</button>`).join('')}
    </div>
    <p class="p2-note">预设从 home 开始，同为 10 N，0.500–1.500 s。</p>
    <div class="p2-direction-view"><button id="p2-top" type="button">俯视 XY</button>
      <label><input id="p2-ellipsoid" type="checkbox" checked>等能椭球</label></div>
    <div class="p2-direction-frame"><label for="p2-frame">刚度主轴</label>
      <select id="p2-frame"><option value="world">世界轴</option><option value="flange">冻结法兰轴</option>
      <option value="rotated">绕世界 Z 旋转</option></select></div>
    <div id="p2-frame-extra" class="p2-direction-view">
      <label id="p2-angle-label" for="p2-angle">角度 ° <input id="p2-angle" type="number" min="-180" max="180" step="1"></label>
      <button id="p2-freeze" type="button">重新冻结当前法兰</button></div>
    <p class="p2-note" id="p2-energy"></p>
    <details id="p2-direction-settings"><summary>主轴增益与当前配置试推</summary>
      <div class="p2-direction-gains"><span>主轴</span><span>K N/m</span><span>D N·s/m</span>
      ${worldAxes.map((axis,i)=>`<b>${i+1}</b><input id="p2-dir-K-${i}" aria-label="主轴 ${i+1} 刚度 N/m" type="number" min="100" max="1000" step="10">
        <input id="p2-dir-D-${i}" aria-label="主轴 ${i+1} 阻尼 N·s/m" type="number" min="10" max="100" step="1">`).join('')}</div>
      <div class="p2-direction-presets"><button id="p2-dir-custom-x" data-trial="custom-x">当前配置 · +X</button>
        <button id="p2-dir-custom-y" data-trial="custom-y">当前配置 · +Y</button></div>
    </details>`;
  q('p2-direction-data').innerHTML=`
    <canvas id="p2-xy" width="620" height="360" role="img" aria-label="世界 XY 等比例实测轨迹，含目标、主轴与施力方向"></canvas>
    <div id="p2-xy-legend" class="p2-note"></div>
    <output id="p2-xy-readout" class="p2-note"></output>
    <div id="p2-direction-result"></div>`;
  const dom=q('p2-direction-controls'),chart=q('p2-xy'),g=chart.getContext('2d');
  dom.onclick=e=>{const id=e.target.closest('[data-trial]')?.dataset.trial;if(id)start('direction',id);};
  const frame=(key,angle)=>{
    if(rt.fault)return;
    pause();
    if(rt.setFrame(key,angle)){
      say(key==='flange'?'已暂停并撤力 · 主轴已冻结在当前法兰方向':
        '已暂停并撤力 · 主轴已更新，目标位姿保持');
      refresh();
    }
  };
  q('p2-frame').onchange=e=>frame(e.target.value);
  q('p2-freeze').onclick=()=>frame('flange');
  q('p2-angle').onchange=e=>{
    const a=e.target.valueAsNumber;
    if(!Number.isFinite(a)||Math.abs(a)>180){say('主轴旋转角允许 −180° 至 180°。');return refresh();}
    frame('rotated',a);
  };
  q('p2-top').onclick=topView;
  q('p2-ellipsoid').onchange=e=>{rt.showEllipsoid=e.target.checked;refresh();};
  for(const key of ['K','D'])for(let i=0;i<3;i++){
    const el=q('p2-dir-'+key+'-'+i);
    el.onchange=()=>{
      const v=el.valueAsNumber;
      if(Number.isFinite(v)&&v>=+el.min&&v<=+el.max&&!rt.script&&!rt.fault){
        rt[key][i]=v;rt.events.push({tick:rt.tick,kind:key,axis:i,value:v});
      }else{el.value=rt[key][i];say('增益超出输入范围，或预设锁定中。');}
      refresh();
    };
  }
  const paths=new WeakMap();
  const pathOf=(rows,start,anchor)=>{
    let p=paths.get(rows);
    if(!p||p.start!==start||p.anchor!==anchor){
      p={start,n:start,anchor,curve:new Path2D(),range:0};
      p.curve.moveTo(...mm(rows[start]?.before_p??anchor,anchor).slice(0,2));
      paths.set(rows,p);
    }
    for(;p.n<rows.length;p.n++){
      const [x,y]=mm(rows[p.n].p,anchor);
      p.curve.lineTo(x,y);
      p.range=Math.max(p.range,Math.abs(x),Math.abs(y));
    }
    return p;
  };
  let lastPaint='',lastResults='',lastLegend='';
  const trial=()=>rt.viewStart===0?rt.trial:null;
  const compare=()=>Object.values(rt.directionResults).find(r=>trial()&&
    r.trial.group===trial().group&&r.trial.id!==trial().id&&r.trial.group!=='custom');
  const draw=()=>{
    if(q('curves').hidden||!chart.clientWidth)return;
    const current=trial(), other=compare();
    const actualF=rt.F, shownF=actualF.some(Boolean)?actualF:current?.F;
    const key=JSON.stringify([rt.run,rt.rows.length,rt.viewStart,rt.C,rt.target,rt.anchor,rt.K,rt.pose.p,rt.F,shownF,other?.run_id]);
    if(key===lastPaint)return;
    lastPaint=key;
    const live=pathOf(rt.rows,rt.viewStart,rt.anchor);
    const previous=other&&pathOf(other.rows,0,other.initial.p);
    const t=mm(rt.target,rt.anchor),p=mm(rt.pose.p,rt.anchor);
    const extent=Math.max(5,live.range,previous?.range??0,Math.abs(t[0]),Math.abs(t[1]),Math.abs(p[0]),Math.abs(p[1]));
    const limit=Math.ceil(extent*1.15/5)*5;
    // Each plotted millimetre occupies exactly the same number of pixels on both axes.
    const [cx,cy]=[330,170],scale=130/limit;
    const X=x=>cx+x*scale,Y=y=>cy-y*scale;
    g.clearRect(0,0,chart.width,chart.height);
    g.font='20px system-ui';g.lineWidth=1;g.fillStyle='#4e6177';
    const line=(x,y,u,v,color)=>{g.strokeStyle=color;g.beginPath();g.moveTo(x,y);g.lineTo(u,v);g.stroke();};
    for(const tick of [-limit,-limit/2,0,limit/2,limit]){
      const c=tick===0?'#aabbd0':'#dce7f3';
      line(X(tick),Y(-limit),X(tick),Y(limit),c);line(X(-limit),Y(tick),X(limit),Y(tick),c);
      g.textAlign='center';g.fillText(f(tick,1).replace(/\.0$/,''),X(tick),Y(-limit)+24);
      g.textAlign='right';g.fillText(f(tick,1).replace(/\.0$/,''),X(-limit)-8,Y(tick)+7);
    }
    g.textAlign='left';
    g.fillText('X / mm',X(limit)-38,350);g.fillText('Y / mm',X(-limit)-70,26);
    const track=(path,color,dashes)=>{
      g.save();g.translate(cx,cy);g.scale(scale,-scale);
      g.strokeStyle=color;g.setLineDash(dashes.map(x=>x/scale));g.lineWidth=2.5/scale;
      g.stroke(path.curve);g.restore();
    };
    if(previous)track(previous,'#8051ad',[6,4]);
    track(live,'#0878e7',[]);
    for(let i=0;i<3;i++){
      const a=rt.C[i],b=rt.C[i+3],len=limit*.64,l=Math.hypot(a,b);
      if(l<1e-3)continue;
      g.setLineDash([4,4]);
      line(X(t[0]-len*a),Y(t[1]-len*b),X(t[0]+len*a),Y(t[1]+len*b),principalColors[i]);
      g.setLineDash([]);
      g.fillStyle=principalColors[i];g.fillText('C'+(i+1), X(t[0]+len*a)+3,Y(t[1]+len*b));
    }
    if(shownF&&Math.hypot(...shownF.slice(0,2))>1e-6){
      const angle=Math.atan2(-shownF[1],shownF[0]),u=X(t[0]),v=Y(t[1]),x=u+Math.cos(angle)*51,y=v+Math.sin(angle)*51;
      g.lineWidth=2.5;g.setLineDash(actualF.some(Boolean)?[]:[5,4]);
      line(u,v,x,y,'#273b58');g.setLineDash([]);
      for(const a of [angle-.45,angle+.45])line(x,y,x-11*Math.cos(a),y-11*Math.sin(a),'#273b58');
    }
    g.fillStyle='#d67b1c';g.fillRect(X(t[0])-4,Y(t[1])-4,8,8);
    g.fillStyle='#0878e7';g.beginPath();g.arc(X(p[0]),Y(p[1]),4,0,2*Math.PI);g.fill();
    const legend=`<span><i></i>实测${current?' · '+current.label:''}</span>`+
      (other?`<span><i></i>实测对照 · ${other.trial.label}</span>`:'')+
      '<span>■ 目标</span><span>C1–C3 主轴投影</span>'+
      (shownF?(actualF.some(Boolean)?'<span>→ 当前外力</span>':'<span>⇢ 预设施力方向</span>'):'');
    if(legend!==lastLegend){q('p2-xy-legend').innerHTML=legend;lastLegend=legend;}
    const d=mm(rt.pose.p,rt.target);
    q('p2-xy-readout').textContent=`相对目标 · 世界 XYZ ${triple(d)} mm；主轴 C1/C2/C3 ${triple(principalComponents(rt.C,d))} mm；外力 XYZ ${triple(actualF,1)} N。`;
  };
  return {
    draw,refresh(){
      const active=document.activeElement,locked=!!rt.script||!!rt.fault;
      const field=(id,v)=>{const el=q(id);if(el!==active||el.disabled)el.value=v;};
      field('p2-frame',rt.frame);field('p2-angle',rt.angle);
      q('p2-frame').disabled=!!rt.fault;
      q('p2-angle-label').hidden=rt.frame!=='rotated';
      q('p2-freeze').hidden=rt.frame!=='flange';
      q('p2-frame-extra').hidden=rt.frame==='world';
      q('p2-ellipsoid').checked=rt.showEllipsoid;
      dom.querySelectorAll('[data-trial],.p2-direction-gains input').forEach(el=>{el.disabled=locked;});
      for(const key of ['K','D'])for(let i=0;i<3;i++)field('p2-dir-'+key+'-'+i,rt[key][i]);
      q('p2-energy').textContent=rt.showEllipsoid?`等弹性势能 · 0.04 J · 半轴 ${triple(ellipsoidRadii(rt.K).map(x=>1000*x),1)} mm。长轴更柔顺。`:'等能椭球已隐藏。';
      const trials=Object.values(rt.directionResults).sort((a,b)=>b.run_id-a.run_id);
      const signature=trials.map(r=>r.run_id).join(',');
      if(signature!==lastResults){
        lastResults=signature;
        const target=q('p2-direction-result');
        target.replaceChildren(...trials.map(r=>{
          const el=node('div'),m=r.result;
          el.className='p2-result-row';
          const angled=r.trial.group==='angled';
          const [x,y,z]=m.world_mean_mm;
          const measured=angled&&Math.abs(y)<.001?
            `实测末段均值 · 世界 X ${f(x,3)} mm，|Y| < 0.001 mm，Z ${f(z,3)} mm`:
            `实测末段均值 · 世界 XYZ ${triple(m.world_mean_mm,3)} mm`;
          const fy=m.controller_mean_N[1];
          const lines=[r.trial.label,measured,
            ...(angled?[`受力末段控制力 Y ${fy>=0?'+':''}${f(fy,4)} N（控制器输出）`,
              '静摩擦抵消了横向驱动，实测轨迹几乎重合。']:[]),
            `实测末段均值 · 主轴 ${triple(m.principal_mean_mm,3)} mm`,
            `理想静态弹簧 · 世界 XYZ ${triple(m.ideal_mm,2)} mm（忽略摩擦与动态）`,
            `力向峰值 ${f(m.peak_mm,3)} mm · 末段峰峰 ${f(m.loaded_pp_mm,3)} mm · 限幅 ${m.saturated_steps} 步`];
          for(const [i,s] of lines.entries()){const child=node(i===0?'b':'span');child.textContent=s;el.append(child);}
          return el;
        }));
      }
      draw();
    },
  };
}
