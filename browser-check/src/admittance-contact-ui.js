import {elasticPlane} from './admittance-contact-runtime.js';

const el=id=>document.getElementById(id);
const fmt=(v,n=3)=>(Math.abs(v)<.5*10**-n?0:v).toFixed(n);
const events=[['touch','首次接触'],['release','撤去推力'],['separate','首次分离']];
const colors={actual:'#0878e7',reference:'#a66016',plane:'#6b7280',push:'#176951',reaction:'#a63e85'};

export function installAdmittanceContactUI(rt,{start,configure}){
  el('controls').innerHTML=`
    <div class="p3-mode"><button type="button" id="p3-contact-free">自由空间</button><button type="button" id="p3-contact-elastic">弹性面</button></div>
    <button id="p3-contact-run" type="button">沿 X 推 1 秒 · 10 N</button>
    <output id="p3-contact-phase"></output>
    <p class="p3-note" id="p3-contact-environment">虚拟弹性面 · 仅法兰点 · 世界 X +15 mm</p>
    <p class="p3-note" id="p3-contact-guide"></p>
    <details><summary>力的来源</summary><p class="p3-note">虚拟面反力由法兰步前的位置和速度计算。只在压入时有弹力，阻尼只在继续压入时生效。MuJoCo 用推力与反力的合力推进机械臂，导纳外环读取同一合力。</p></details>`;
  el('p3-data').innerHTML=`
    <div id="p3-contact-legend" aria-label="接触曲线图例"><span>实测 X</span><span>参考 X</span><span data-plane>平面 +15 mm</span><span>推力</span><span>虚拟面反力</span></div>
    <canvas id="p3-contact-plot" width="620" height="275" tabindex="0" aria-label="位移 mm 和有符号力 N，方向键移动游标"></canvas>
    <div class="p3-ab-toolbar" aria-label="事件游标">${events.map(([id,label])=>`<button type="button" id="p3-contact-${id}">${label}</button>`).join('')}</div>
    <output id="p3-contact-readout"></output><div id="p3-contact-result"></div>`;
  let cursor=null,drawKey='',resultKey='';
  const plot=el('p3-contact-plot'),g=plot.getContext('2d');
  const duration=3.5,left=64,right=606,x=t=>left+(right-left)*t/duration;
  const time=k=>k*rt.dt;
  for(const [id,surface] of [['free',false],['elastic',true]])el('p3-contact-'+id).onclick=()=>{if(rt.surface!==surface){cursor=null;configure(surface);}};
  el('p3-contact-run').onclick=()=>{cursor=null;start();};
  const seek=k=>{cursor=Math.max(0,Math.min(rt.rows.length-1,k));draw();};
  for(const [id] of events)el('p3-contact-'+id).onclick=()=>seek(rt.episode[id]);
  plot.onkeydown=e=>{
    if(!rt.rows.length||!['ArrowLeft','ArrowRight'].includes(e.key))return;
    e.preventDefault();seek((cursor??rt.rows.length-1)+(e.key==='ArrowRight'?1:-1));
  };
  plot.onpointerdown=e=>{
    if(!rt.rows.length)return;
    const b=plot.getBoundingClientRect();
    seek(Math.round(((e.clientX-b.left)/b.width*620-left)/(right-left)*duration/rt.dt));
  };
  function draw(){
    if(el('curves').hidden||!plot.clientWidth)return;
    const rows=rt.rows,n=rows.length,k=cursor===null?n-1:Math.min(cursor,n-1),row=rows[k];
    const key=`${rt.run}:${n}:${k}:${rt.ended}`;
    if(key===drawKey)return;
    drawKey=key;
    g.clearRect(0,0,620,275);g.font='17px system-ui';
    function line(color,x1,y1,x2,y2,dash=[]){
      g.strokeStyle=color;g.setLineDash(dash);g.beginPath();g.moveTo(x1,y1);g.lineTo(x2,y2);g.stroke();g.setLineDash([]);
    }
    function track({top,h,unit,min,max,ticks,traces,wall}){
      const y=v=>top+(max-v)/(max-min)*h;
      g.fillStyle='#526477';g.fillText(unit,5,top+17);
      g.lineWidth=1;
      g.textAlign='right';
      for(const v of ticks){
        g.fillText(String(v),left-8,y(v)+5);line(v===0?'#a4b8ce':'#dbe7f5',left,y(v),right,y(v));
      }
      g.textAlign='left';
      g.save();g.beginPath();g.rect(left,top,right-left,h);g.clip();
      g.fillStyle='#17695113';
      const loadEnd=Math.min(n*rt.dt,1.5);
      if(loadEnd>.5)g.fillRect(x(.5),top,x(loadEnd)-x(.5),h);
      if(wall)line(colors.plane,left,y(elasticPlane.d*1000),right,y(elasticPlane.d*1000),[3,4]);
      for(const [color,dash,sample,step] of traces){
        g.strokeStyle=color;g.lineWidth=2.8;g.setLineDash(dash);g.beginPath();g.moveTo(left,y(0));
        let previous=0;
        for(const r of rows){
          const v=sample(r);
          if(step&&v!==previous){g.lineTo(x(time(r.k)),y(previous));g.lineTo(x(time(r.k)),y(v));}
          if(!step)g.lineTo(x(r.time),y(v));
          previous=v;
        }
        if(step&&n)g.lineTo(x(n*rt.dt),y(previous));
        g.stroke();g.setLineDash([]);
      }
      g.lineWidth=1;
      for(const [id] of events)if(rt.episode[id]!==null){
        const eventX=x(time(rt.episode[id]));
        line('#90a5b9',eventX,top,eventX,top+h,[3,4]);
      }
      if(row){const cur=x(time(row.k));line('#263f57',cur,top,cur,top+h);}
      g.restore();
    }
    track({top:14,h:105,unit:'mm',min:-10,max:35,ticks:[30,15,0,-10],wall:rt.surface,
      traces:[[colors.actual,[],r=>1000*r.reference.actual,false],[colors.reference,[7,5],r=>1000*r.reference.x,false]]});
    track({top:145,h:96,unit:'N',min:-11,max:11,ticks:[10,0,-10],
      traces:[[colors.push,[],r=>r.contact.push,true],[colors.reaction,[7,4],r=>r.contact.reaction,true]]});
    g.fillStyle='#526477';g.fillText('0 s',left,266);g.textAlign='right';g.fillText('3.500 s',right,266);g.textAlign='left';
    const c=row?.contact,r=row?.reference;
    el('p3-contact-readout').textContent=row
      ?`${cursor===null?'最新采样':'游标'} · ${fmt(time(row.k))} s 力 · 推 ${fmt(c.push,2)} / 反 ${fmt(c.reaction,2)} / 合 ${fmt(c.total,2)} N${rt.surface?` · 步前压入 ${fmt(1000*c.penetration)} mm`:''} · ${fmt(row.time)} s 位移 · 参考 ${fmt(1000*r.x)} / 实测 ${fmt(1000*r.actual)} mm`
      :'尚无采样。力按步前、位移按步后计时。';
  }
  return {draw,refresh(){
    const lock=!!rt.script||!!rt.fault;
    for(const [id,pressed] of [['free',!rt.surface],['elastic',rt.surface]]){
      const button=el('p3-contact-'+id);button.disabled=lock;button.setAttribute('aria-pressed',String(pressed));
    }
    el('p3-contact-run').disabled=lock;
    el('p3-contact-environment').textContent=rt.surface?'虚拟弹性面 · 仅法兰点 · 世界 X +15 mm':'自由空间 · 仅施加预设推力';
    el('p3-contact-guide').textContent=rt.surface?'0.500–1.500 s 推动。观察撤推后反力何时归零。':'0.500–1.500 s 推动。观察撤推后参考与实际位移如何回落。';
    el('p3-contact-legend').querySelector('[data-plane]').hidden=!rt.surface;
    const depth=rt.surface?Math.max(0,rt.pose.p[0]-rt.anchor[0]-elasticPlane.d):0;
    const phase=depth>0?(rt.pose.v[0]<-1e-5?'回退中':'压入'):rt.episode.touch!==null?'已分离':'未接触';
    el('p3-contact-phase').textContent=`当前 ${fmt(time(rt.tick))} s · ${phase}${rt.surface?` · 压入 ${fmt(1000*depth)} mm`:''} · 合力 ${fmt(rt.appliedContact?.total??0,2)} N`;
    for(const [id,label] of events){
      const k=rt.episode[id],b=el('p3-contact-'+id);
      b.disabled=k===null;
      b.textContent=`${label} ${k!==null?fmt(time(k))+' s':(rt.script||!rt.tick&&!rt.fault?'待采样':'未发生')}`;
    }
    const m=rt.result,key=`${rt.run}:${rt.ended}`;
    if(key!==resultKey){
      resultKey=key;cursor=null;
      const out=el('p3-contact-result');
      out.textContent=m?`最大压入 ${fmt(m.peak_penetration_mm)} mm · 反力峰值 ${fmt(m.peak_reaction_N)} N · 累计接触 ${fmt(m.contact_s)} s · 分离 ${m.separations} 次${m.still_in_contact?' · 结束时仍压入':''}。末 200 ms 实测 X 均值 ${fmt(m.tail_actual_mm)} mm · 限幅 ${m.saturated_steps} 步${m.saturated_steps?'，本轮结果受限':''}。`
        :rt.fault?`故障：${rt.fault.reason}。保留最后有效步；本轮未完成。`
        :rt.ended==='aborted'?'本轮已中止，保留已采样数据。':'';
    }
    draw();
  }};
}
