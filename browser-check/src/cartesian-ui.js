import {defaults} from './cartesian-runtime.js';
import {installDirectionUI} from './cartesian-direction-ui.js';
import {installAttitudeUI} from './cartesian-attitude-ui.js';

const axes=['X','Y','Z'], show=(x,n=2)=>(Math.abs(x)<.5*10**-n?0:x).toFixed(n);
const position=(p)=>p.map(x=>show(1000*x,1)).join(' / ');
const q=(id)=>document.getElementById(id);
const dash='—';
export function installCartesianUI(rt,actions){
  const {start,say,refresh,isRunning,pause}=actions;
  q('controls').innerHTML=`
    <div class="p2-mode" role="group" aria-label="笛卡尔阻抗实验">
      <button id="p2-position-mode" aria-pressed="true">推动末端</button>
      <button id="p2-direction-mode" aria-pressed="false">方向柔顺</button>
      <button id="p2-attitude-mode" aria-pressed="false">姿态柔顺</button>
    </div>
    <div id="p2-position-controls">
    <div class="p2-presets">
      <button id="p2-push">+X 10 N 推一下</button>
      <button id="p2-compare">同力 A/B · 200 / 800</button>
      <button id="p2-step">+20 mm 目标阶跃</button>
    </div>
    <p class="p2-note">世界坐标 · 法兰中心 · 姿态锁定在 home。预设从 home 开始，运行中锁定编辑。</p>
    <details id="p2-settings"><summary>目标与六维增益</summary>
      <div class="p2-grid"><span>世界轴</span><span>目标偏移 mm</span><span>K N/m</span><span>D N·s/m</span>
      ${axes.map((a,i)=>`<b>+${a}</b><input id="p2-target-${i}" type="number" aria-label="${a} 目标偏移 mm" min="-50" max="50" step="1">
      <input id="p2-K-${i}" type="number" aria-label="${a} 刚度 N/m" min="100" max="1000" step="10">
      <input id="p2-D-${i}" type="number" aria-label="${a} 阻尼 N·s/m" min="10" max="100" step="1">`).join('')}</div>
      <div class="p2-rot"><label>转动刚度 N·m/rad<input id="p2-kr" type="number" min="5" max="30" step="1"></label>
      <label>转动阻尼 N·m·s/rad<input id="p2-dr" type="number" min="1" max="6" step=".5"></label></div>
      <div id="p2-nudge">${axes.flatMap((a,j)=>[-1,1].map(s=>`<button data-axis="${j}" data-sign="${s}" aria-label="${s>0?'正':'负'}${a} 移动 5 mm">${s>0?'+':'−'}${a}</button>`)).join('')}</div>
      <div><button id="p2-current">取当前位置</button> <button id="p2-home">撤销目标偏移</button> <button id="p2-default">默认增益</button></div>
    </details></div>
    <div id="p2-direction-controls" hidden></div>
    <div id="p2-attitude-controls" hidden></div>
    <div class="p2-live" id="p2-live"></div><p id="p2-notice" class="p2-note" role="status"></p>
    <button id="p4-from-impedance" type="button">阻抗与导纳对照</button>`;
  q('p2-data').innerHTML=`
    <div id="p2-position-data">
    <label>世界轴 <select id="p2-axis">${axes.map((v,i)=>`<option value="${i}">+${v}</option>`).join('')}</select></label>
    <div class="id-legend"><span><i></i>实际位移 / A</span><span><i></i>目标</span><span><i></i>外力</span><span><i></i>B</span></div>
    <canvas id="p2-plot" width="660" height="286" tabindex="0" aria-label="上图实际和目标位移；下图外力，左右箭头查看采样"></canvas>
    <output id="p2-readout" class="p2-note"></output>
    <div id="p2-result"></div></div>
    <div id="p2-direction-data" hidden></div>
    <div id="p2-attitude-data" hidden></div>`;
  let cursor=null,lastPaint='';
  const direction=installDirectionUI(rt,actions);
  const attitude=installAttitudeUI(rt,actions);
  const modes=['position','direction','attitude'];
  for(const name of modes)q('p2-'+name+'-mode').onclick=()=>{
    if(rt.view===name||rt.fault)return;
    pause();rt.setView(name);cursor=null;lastPaint='';
    actions.changeTool(name==='attitude'?'target':'force');
    say('已暂停并清除外力与力偶');
    refresh();
  };
  const posRecord=()=>rt.viewStart>0?rt.positionRecord:null;
  const positionRows=()=>{
    if(rt.viewStart===0)return rt.rows;
    return rt.rows.length>rt.viewStart?rt.rows.slice(rt.viewStart):posRecord()?.rows??[];
  };
  const setTarget=(p)=>{
    if(!rt.setTarget(p,{running:isRunning()}))say('目标超出锚点 50 mm 范围，或预设正在锁定目标。');
    refresh();
  };
  for(const [id,kind] of [['p2-push','push'],['p2-compare','compare'],['p2-step','step']])
    q(id).onclick=()=>{cursor=null;start(kind);};
  for(let i=0;i<3;i++){
    const el=q('p2-target-'+i);
    el.onchange=()=>{
      const value=el.valueAsNumber,p=[...(rt.pending??rt.target)];
      if(Number.isFinite(value)) {p[i]=rt.anchor[i]+value*.001;setTarget(p);}
      else refresh();
    };
  }
  for(const [key,n] of [['K',3],['D',3],['kr',1],['dr',1]])for(let i=0;i<n;i++){
    const el=q('p2-'+key+(n===1?'':'-'+i));
    el.onchange=()=>{
      const v=el.valueAsNumber;
      if(Number.isFinite(v)&&v>=+el.min&&v<=+el.max){
        if(n===1)rt[key]=v;else rt[key][i]=v;
      }else say('增益超出输入范围。');
      refresh();
    };
  }
  q('p2-nudge').onclick=e=>{
    const b=e.target.closest('button');
    if(b){const p=[...(rt.pending??rt.target)];p[+b.dataset.axis]+=.005*+b.dataset.sign;setTarget(p);}
  };
  q('p2-current').onclick=()=>{rt.holdCurrent();refresh();};
  q('p2-default').onclick=()=>{rt.configure(defaults);refresh();};
  q('p2-home').onclick=()=>setTarget(rt.anchor);
  const plot=q('p2-plot'),axisSelect=q('p2-axis');
  const draw=()=>{
    if(rt.view==='attitude'){attitude.draw();return;}
    if(rt.view==='direction'){direction.draw();return;}
    if(q('curves').hidden)return;
    if(plot.clientWidth===0)return;
    const live=positionRows();
    const a=rt.pair?.A?.rows??live,b=rt.pair?.A?(rt.pair.B?.rows??live):null,
      axis=+axisSelect.value,n=Math.max(a.length,b?.length??0),sel=cursor==null?n-1:Math.min(n-1,cursor);
    const time=rt.script?.total*rt.dt||rt.pair?.A?.rows.length*rt.dt||a.at(-1)?.time||1;
    const key=[rt.run,rt.rows.length,rt.ended,axis,sel,rt.target[axis],time].join(':');
    if(key===lastPaint)return;
    lastPaint=key;
    const g=plot.getContext('2d'),w=plot.width,h=plot.height,x0=75,x1=w-16;
    g.clearRect(0,0,w,h);g.font='19px system-ui';
    const series=[
      [a,r=>1000*(r.p[axis]-r.anchor[axis]),'#0878e7',[]],
      [a,r=>1000*(r.target[axis]-r.anchor[axis]),'#9b6419',[9,5]],
      ...(b&&b!==a ? [[b,r=>1000*(r.p[axis]-r.anchor[axis]),'#8051ad',[]]]:[]),
    ];
    const force=[[a,r=>r.F[axis],'#087e70',[]]];
    if(b&&b!==a)force.push([b,r=>r.F[axis],'#8051ad',[6,5]]);
    const line=(y,tall,unit,sets,min,max)=>{
      for(const [rows,value] of sets)for(const r of rows){const v=value(r);min=Math.min(min,v);max=Math.max(max,v);}
      const scale=v=>y+tall-tall*(v-min)/(max-min);
      g.fillStyle='#53647c';g.fillText(unit,7,y+tall/2+5);
      for(const v of [min,max]){
        g.fillText(show(v,1),6,scale(v)+5);
        g.strokeStyle='#dbe7f5';g.beginPath();g.moveTo(x0,scale(v));g.lineTo(x1,scale(v));g.stroke();
      }
      for(const [rows,value,color,dashes] of sets){
        g.lineWidth=2.5;g.strokeStyle=color;g.setLineDash(dashes);g.beginPath();g.moveTo(x0,scale(0));
        // Bound the number of canvas commands while retaining per-pixel extrema.
        let px=-1,minY=0,maxY=0,lastY=0;
        const flush=()=>{if(px>=0){g.lineTo(x0+px,minY);g.lineTo(x0+px,maxY);g.lineTo(x0+px,lastY);}};
        for(const r of rows){
          const x=Math.round((x1-x0)*r.time/time),y=scale(value(r));
          if(x!==px){flush();px=x;minY=maxY=y;}
          else{minY=Math.min(minY,y);maxY=Math.max(maxY,y);}
          lastY=y;
        }
        flush();
        if(!rows.length){g.fillStyle=color;g.fillRect(x0-2,scale(0)-2,5,5);}
        g.stroke();g.setLineDash([]);
      }
      if(sel>=0){
        const r=(b&&b.length>sel?b:a)[sel],x=x0+(x1-x0)*r.time/time;
        g.lineWidth=1;g.strokeStyle='#526477';g.beginPath();g.moveTo(x,y);g.lineTo(x,y+tall);g.stroke();
      }
    };
    line(20,94,'mm',series,-5,5);line(155,91,'N',force,-1,1);
    g.fillText('0 s',x0,277);g.fillText(show(time,3)+' s',w-100,277);
    const lineRead=(r)=>r?`${show(1000*(r.p[axis]-r.anchor[axis]))} mm / ${show(r.F[axis])} N`:dash;
    q('p2-readout').textContent=sel<0?`0.000 s · 实际 0.00 mm · 目标 ${show(1000*(rt.target[axis]-rt.anchor[axis]))} mm · 外力 0.00 N`
      :`${show((a[sel]??b[sel]).time,3)} s · ${b?'A ':''}${lineRead(a[sel])}${b?' · B '+lineRead(b[sel]):''} · 目标 ${show(1000*((a[sel]??b[sel]).target[axis]-(a[sel]??b[sel]).anchor[axis]))} mm`;
  };
  axisSelect.onchange=draw;
  plot.onpointermove=e=>{
    const r=plot.getBoundingClientRect(),n=Math.max(rt.pair?.A?.rows.length??0,positionRows().length);
    cursor=Math.max(0,Math.min(n-1,Math.round(((e.clientX-r.left)/r.width*660-75)/569*(n-1))));
    draw();
  };
  plot.onpointerleave=()=>{cursor=null;draw();};
  plot.onkeydown=e=>{
    if(['ArrowLeft','ArrowRight'].includes(e.key)){
      const length=Math.max(positionRows().length,rt.pair?.A?.rows.length??0);
      e.preventDefault();cursor=Math.max(0,Math.min(length-1,
        (cursor??length-1)+(e.key==='ArrowLeft'?-1:1)));draw();
    }
  };
  const signed=x=>(x>=0?'+':'')+show(x,3);
  const result=(name,m,step=false)=>{
    if(!m)return '';
    const recovery=m.always_in_band?'始终在 5 mm 内':m.recovery_s===null?
      '观察期内未回到 5 mm 内':('回到 5 mm 内 '+show(m.recovery_s,3)+' s');
    const position=step
      ? `目标 X ${signed(m.target_x_mm)} mm · 实际 X ${signed(m.tail_x_mm)} mm（末段均值）`
      : `X 峰值 ${show(m.peak_mm)} mm · 受力末段 ${show(m.loaded_mean_mm)} mm（峰峰 ${show(m.loaded_pp_mm)}）`;
    const note=step?'<span>静摩擦可使末端停在目标外。</span>':'';
    return `<div class="p2-result-row"><b>${name}</b><span>${position}</span>
      <span>三维末段误差 ${show(m.residual_mm,3)} mm · ${recovery}</span>${note}
      <span>峰值 / 末段转角 ${show(m.attitude_peak_deg)}° / ${show(m.attitude_tail_deg)}° · 限幅 ${m.saturated_steps} 步</span></div>`;
  };
  let lastResult='';
  return {
    draw,
    refresh(message=''){
      const directional=rt.view==='direction';
      for(const name of modes){
        const current=name===rt.view;
        q('p2-'+name+'-mode').setAttribute('aria-pressed',String(current));
        q('p2-'+name+'-controls').hidden=!current;
        q('p2-'+name+'-data').hidden=!current;
      }
      q('panel-title').textContent=rt.view==='attitude'?'P2.3 · 姿态柔顺':directional?'P2.2 · 方向柔顺':'P2.1 · 推动末端';
      q('curve-title').textContent=rt.view==='attitude'?'法兰姿态与力偶':directional?'XY 实测轨迹':'法兰位移与外力';
      q('p2-live').textContent=`目标 ${position(rt.target)} mm · 实际 ${position(rt.pose.p)} mm（世界 X / Y / Z）`;
      q('p2-notice').textContent=message;
      if(rt.view==='attitude'){attitude.refresh();return;}
      if(directional){direction.refresh();return;}
      const active=document.activeElement, locked=!!rt.script||!!rt.fault;
      const field=(id,v)=>{const el=q(id);if(el!==active||el.disabled!==locked)el.value=v;};
      for(let i=0;i<3;i++){
        field('p2-target-'+i,show(1000*((rt.pending??rt.target)[i]-rt.anchor[i]),2));
        field('p2-K-'+i,rt.K[i]);field('p2-D-'+i,rt.D[i]);
      }
      field('p2-kr',rt.kr);field('p2-dr',rt.dr);
      q('p2-position-controls').querySelectorAll('input,button').forEach(el=>{el.disabled=locked;});
      const m=rt.runView==='position'?rt.result:rt.positionRecord?.result;
      const html=rt.pair?
        `<p class="p2-note">${rt.pair.complete?'对照完成 · 同初态同力':rt.script?.phase?'对照进行中 · '+rt.script.phase:'对照未完成或受限'}</p>`+
          result('A · 200 N/m',rt.pair.A?.result)+result('B · 800 N/m',rt.pair.B?.result):
        result(m?.target_x_mm?'目标阶跃':'定量推',m,!!m?.target_x_mm);
      if(html!==lastResult){q('p2-result').innerHTML=html;lastResult=html;}
      draw();
    },
  };
}
