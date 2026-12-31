const el=id=>document.getElementById(id);
const f=(v,n=3)=>(Math.abs(v)<.5*10**-n?0:v).toFixed(n);
const palette={A:'#0878e7',B:'#a66016',push:'#087e70',plane:'#65778a'};
const phaseLabels={A:'A · 固定目标',B:'B · 随力移动的目标'};

export function installCompliancePairUI(rt,{start,configure}){
  el('controls').innerHTML=`
    <div class="p3-mode"><button id="p4-free" type="button">自由空间</button><button id="p4-elastic" type="button">弹性面</button></div>
    <button id="p4-run" type="button">运行 A/B</button>
    <output id="p4-phase"></output>
    <p class="p3-note" id="p4-environment"></p>
    <p class="p3-note">A 固定目标；B 用导纳外环移动目标。世界 +X 10 N · 0.500–1.500 s。</p>
    <details><summary>共用内环</summary><p class="p3-note">世界系平移 800 N/m、40 N·s/m，旋转 20 N·m/rad、3 N·m·s/rad，姿态固定为 home。B 外环为 2 kg、60 N·s/m、400 N/m。</p></details>`;
  el('p3-data').innerHTML=`
    <div class="p3-ab-toolbar"><label>上轨 <select id="p4-signal"><option value="actual">实测 X</option><option value="x">目标 X</option></select></label></div>
    <div class="p4-legend" aria-label="位移图例">
      <span class="p4-a">A 阻抗</span><span class="p4-b">B 导纳</span><span id="p4-plane-legend" class="p4-wall">平面 +15 mm</span>
    </div>
    <div class="p4-legend" aria-label="力图例">
      <span id="p4-push-legend" class="p4-push">推力待逐步核对</span><span class="p4-a">A 反力</span><span class="p4-b">B 反力</span>
    </div>
    <canvas id="p4-plot" width="620" height="258" tabindex="0" aria-label="位移 mm、推力及各组反力 N，使用左右方向键移动游标"></canvas>
    <div class="p3-ab-toolbar" aria-label="快捷读数">
      <button id="p4-early">受力 100 ms</button><button id="p4-release">撤推</button>
      <select id="p4-event" aria-label="分组接触事件"></select>
    </div>
    <output id="p4-readout"></output><div id="p4-result"></div>`;
  const plot=el('p4-plot'),g=plot.getContext('2d');
  let cursor=null,complete=null,drawKey='',resultKey='',eventKey='';
  const time=k=>k*rt.dt;
  const c=()=>rt.comparison;
  const rows=group=>c()?.[group]?.rows??(c()?.phase===group?rt.rows:[]);
  const event=(group,id)=>c()?.[group]?.contact_events[id]??(c()?.phase===group?rt.episode[id]:null);
  for(const [id,surface] of [['free',false],['elastic',true]])el('p4-'+id).onclick=()=>configure(surface);
  el('p4-run').onclick=()=>{cursor=null;start();};
  el('p4-signal').onchange=()=>draw();
  const seek=k=>{cursor=Math.max(0,Math.min(3499,k));draw();};
  el('p4-early').onclick=()=>seek(599);
  el('p4-release').onclick=()=>seek(1500);
  el('p4-event').onchange=e=>{if(e.target.value!=='')seek(+e.target.value);e.target.selectedIndex=0;};
  plot.onkeydown=e=>{
    if(!['ArrowLeft','ArrowRight'].includes(e.key))return;
    e.preventDefault();seek((cursor??Math.max(rows('A').length,rows('B').length)-1)+(e.key==='ArrowLeft'?-1:1));
  };
  const L=71,R=604,x=t=>L+(R-L)*t/3.5;
  plot.onpointerdown=e=>{
    const b=plot.getBoundingClientRect();
    seek(Math.round(((e.clientX-b.left)/b.width*620-L)/(R-L)*3500));
  };
  function draw(){
    if(el('curves').hidden||!plot.clientWidth)return;
    const cmp=c(),a=rows('A'),b=rows('B');
    const k=cursor??((cmp?.phase==='B'?b:a).length-1);
    const signal=el('p4-signal').value;
    const key=`${rt.run}:${a.length}:${b.length}:${k}:${signal}:${cmp?.status}`;
    if(drawKey===key)return;
    drawKey=key;
    g.clearRect(0,0,620,258);g.font='17px system-ui';
    function line(color,x1,y1,x2,y2){
      g.strokeStyle=color;g.beginPath();g.moveTo(x1,y1);g.lineTo(x2,y2);g.stroke();
    }
    function track(top,height,unit,min,max,ticks,series,wall=false){
      const y=v=>top+(max-v)/(max-min)*height;
      g.lineWidth=1;g.fillStyle='#526477';g.fillText(unit,5,top+15);
      g.textAlign='right';
      for(const v of ticks){g.fillText(String(v),L-8,y(v)+5);line(v===0?'#a4b8ce':'#dbe7f5',L,y(v),R,y(v));}
      g.textAlign='left';
      g.save();g.beginPath();g.rect(L,top,R-L,height);g.clip();
      if(wall){g.setLineDash([3,4]);line(palette.plane,L,y(15),R,y(15));g.setLineDash([]);}
      for(const [data,pick,color,dash,step] of series){
        if(!data.length)continue;
        g.strokeStyle=color;g.lineWidth=2.6;g.setLineDash(dash);g.beginPath();g.moveTo(L,y(0));
        let previous=0;
        for(const row of data){
          const value=pick(row);
          if(step){
            if(value!==previous){g.lineTo(x(time(row.k)),y(previous));g.lineTo(x(time(row.k)),y(value));}
          }else g.lineTo(x(row.time),y(value));
          previous=value;
        }
        if(step)g.lineTo(x(data.at(-1).time),y(previous));
        g.stroke();g.setLineDash([]);
      }
      if(k>=0){g.lineWidth=1;line('#526477',x(time(k)),top,x(time(k)),top+height);}
      g.restore();
    }
    const pos=r=>1000*r.reference[signal];
    track(13,104,'mm',-10,35,[30,15,0,-10],[[a,pos,palette.A,[]],[b,pos,palette.B,[8,5]]],rt.surface);
    const forces=[];
    if(cmp?.sharedPush)forces.push([a,r=>r.contact.push,palette.push,[],true]);
    else for(const [data,group] of [[a,'A'],[b,'B']])forces.push([data,r=>r.contact.push,palette.push,group==='A'?[]:[8,5],true]);
    // Draw B's dashed response last, so a shared zero remains distinguishable.
    forces.push([a,r=>r.contact.reaction,palette.A,[],true],[b,r=>r.contact.reaction,palette.B,[8,5],true]);
    track(137,91,'N',-11,11,[10,0,-10],forces);
    g.fillStyle='#526477';g.fillText('0 s',L,250);g.textAlign='right';g.fillText('3.500 s',R,250);g.textAlign='left';
    const groupRead=(data,group)=>{
      const r=data[k];if(!r)return `${group} 未采到`;
      const {push,reaction,total}=r.contact;
      return `${group} ${f(pos(r))} mm · ${cmp?.sharedPush?'':`推 ${f(push,2)} N · `}反 ${f(reaction,2)} / 合 ${f(total,2)} N`;
    };
    const label=signal==='actual'?'实测':'目标';
    el('p4-readout').textContent=k<0?'尚无采样。':`${cursor===null?'最新采样':'游标'} · 力 ${f(time(k))} s / ${label} ${f(time(k+1))} s${cmp?.sharedPush?` · 共用推力 ${f(a[k]?.contact.push??0,2)} N`:''}\n${groupRead(a,'A')}\n${groupRead(b,'B')}`;
  }
  return {draw,refresh(){
    const cmp=c(),lock=!!rt.script||!!rt.fault;
    if(cmp?.status==='complete'&&complete!==cmp){complete=cmp;cursor=1500;}
    for(const [id,value] of [['free',!rt.surface],['elastic',rt.surface]]){
      const button=el('p4-'+id);button.disabled=lock;button.setAttribute('aria-pressed',String(value));
    }
    el('p4-run').disabled=lock;
    const status={running:'本组运行进度',complete:'A/B 完成',limited:'有力矩限幅',mismatch:'推力核对未通过',aborted:'已中止',fault:'故障'};
    el('p4-phase').textContent=cmp?`当前 · ${phaseLabels[cmp.phase]} · ${f(time(rt.tick))} s · ${status[cmp.status]}`:'就绪 · 先运行 A';
    el('p4-environment').textContent=rt.surface?'同一虚拟弹性面 · 法兰 +15 mm · 反力分别计算':'自由空间 · 无环境反力';
    el('p4-plane-legend').hidden=!rt.surface;
    el('p4-push-legend').textContent=cmp?.sharedPush?'共用推力':'A/B 推力（待核对）';
    el('p4-event').hidden=!rt.surface;
    el('p4-early').disabled=Math.max(rows('A').length,rows('B').length)<=599;
    el('p4-release').disabled=Math.max(rows('A').length,rows('B').length)<=1500;
    const events=['A','B'].flatMap(group=>[['touch','首次接触'],['separate','首次分离']].map(([id,name])=>[group,id,name,event(group,id)]));
    const ek=JSON.stringify([events,cmp?.status,rt.surface]);
    if(eventKey!==ek){
      eventKey=ek;
      el('p4-event').innerHTML='<option value="">分组接触事件</option>'+events.map(([group,id,name,k])=>
        `<option ${k===null?'disabled':''} value="${k??''}">${group} ${k===null?(cmp?.status==='running'||!cmp?name+' 待采样':id==='touch'&&cmp?.status==='complete'?'未接触':name+' 未发生'):name+' '+f(time(k))+' s'}</option>`).join('');
    }
    const rk=`${rt.run}:${cmp?.status}`;
    if(resultKey!==rk){
      resultKey=rk;
      if(!cmp)cursor=null;
      const result=el('p4-result');
      if(cmp?.status==='complete'){
        const {A,B}=cmp, a=A.result,b=B.result;
        const contact=m=>!rt.surface?'无平面 / 0 N':m.touches?`接触 ${m.touches} 次 · 反力峰值 ${f(m.peak_reaction_N)} N`:'未接触 / 反力 0 N';
        const row=(label,p,q)=>`<tr><th scope="row">${label}</th><td>${p}</td><td>${q}</td></tr>`;
        result.innerHTML=`<table><caption>同一内环，两种目标生成方式</caption><thead><tr><th>实测</th><th>A</th><th>B</th></tr></thead><tbody>
          ${row('X 峰值 mm',f(a.actual_peak_mm),f(b.actual_peak_mm))}
          ${row('接触',contact(a),contact(b))}
          ${row('最大压入 mm',f(a.peak_penetration_mm),f(b.peak_penetration_mm))}
          ${row('末 200 ms 均值 mm',f(a.tail_actual_mm),f(b.tail_actual_mm))}</tbody></table>
          <p>只比较本次目标如何随力变化。两组等效柔顺性不同。</p>
          <details><summary>目标峰值、横向漂移与限幅</summary><p>目标峰值 ${f(a.reference_peak_mm)} / ${f(b.reference_peak_mm)} mm；横向漂移峰值 ${f(a.peak_lateral_mm)} / ${f(b.peak_lateral_mm)} mm；电机限幅 ${a.saturated_steps} / ${b.saturated_steps} 步。</p></details>`;
      }else result.textContent=cmp&&cmp.status!=='running'?`${cmp.phase} 组${status[cmp.status]}${cmp.interruption?` · 第 ${cmp.interruption.k} 步 · ${cmp.interruption.reason}`:''}。保留已采数据，本轮无双组结论。`:'';
    }
    draw();
  }};
}
