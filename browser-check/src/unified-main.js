import {createCapture, limit as captureLimit, stride as captureStride} from './identification/capture.mjs';
import {fr3FourierReferenceAt} from '../../experiments/fr3-fourier-excitation.mjs';
import {catalog,experiments} from "./experiment-catalog.js";
import {loadModel,PositionSession} from "./platform-models.js";
import {IdentificationSession} from "./identification/session.js";
import {createIdentificationUI} from "./identification/ui.js";
import {updateFriction} from "../../simulator/friction.js";

import { saveLastRun, loadLastRun } from "./compliance-storage.js";
import loadMujoco from "@mujoco/mujoco";
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import {
  loadTorquePlant,
  TorqueRuntime,
  defaultStiffness,
  defaultDamping,
} from "./stribeck-runtime.js";
import "./torque.css";
import "./prototype-shell.css";
import "./unified.css";
import {CartesianRuntime} from "./cartesian-runtime.js";
import {installCartesianUI} from "./cartesian-ui.js";
import {createCartesianHandles} from "./cartesian-handles.js";
import {createAttitudeHandles} from "./cartesian-attitude-handles.js";
import {AdmittanceRuntime,admittanceLimits} from "./admittance-runtime.js";
import {installAdmittanceUI} from "./admittance-ui.js";
import {AdmittanceCompareRuntime} from "./admittance-compare-runtime.js";
import {installAdmittanceComparisonUI} from "./admittance-compare-ui.js";
import {AdmittanceContactRuntime} from "./admittance-contact-runtime.js";
import {installAdmittanceContactUI} from "./admittance-contact-ui.js";
import {createContactScene} from "./admittance-contact-scene.js";
import {CompliancePairRuntime} from "./compliance-pair-runtime.js";
import {installCompliancePairUI} from "./compliance-pair-ui.js";
import "./cartesian.css";
const jointMetadata=new WeakMap(),bodyMetadata=new WeakMap();
function jointInfo(name){let map=jointMetadata.get(model);if(!map){map=new Map();jointMetadata.set(model,map);}if(!map.has(name)){const v=model.jnt(name);try{map.set(name,{id:v.id,range:Array.from(v.range)});}finally{v.delete();}}return map.get(name);}
function bodyInfo(name){let map=bodyMetadata.get(model);if(!map){map=new Map();bodyMetadata.set(model,map);}if(!map.has(name)){const v=model.body(name);try{map.set(name,{id:v.id,name:v.name,jntnum:v.jntnum,ipos:Array.from(v.ipos)});}finally{v.delete();}}return map.get(name);}
const $ = (s) => document.querySelector(s),
  deg = 180 / Math.PI,
  rad = 1 / deg;
let mj,
  model,
  plant,
  rt,
  renderer,
  camera,
  controls,
  sceneDesc,
  camDesc,
  optDesc,
  perturbDesc,
  running = false,
  selected = 1,
  mode = "gravity",
  last = 0,
  acc = 0;
const isTaskSpace=()=>mode==='cartesian'||mode==='admittance';
const isAdmittanceCompare=()=>activeKey==='admittance-compare';
const isAdmittanceContact=()=>activeKey==='admittance-contact';
const isCompliancePair=()=>activeKey==='admittance-controllers';
const pairedAdmittance=()=>isAdmittanceCompare()||isCompliancePair();
const scriptedAdmittance=()=>pairedAdmittance()||isAdmittanceContact();
const parts = new Map(),
  scene = new THREE.Scene();
scene.background = new THREE.Color('#f7faff');
scene.fog = new THREE.Fog(0xf7faff,1.85,4.5);
scene.add(new THREE.HemisphereLight(0xe5f0fa,0x888c98,1.65));
const light=new THREE.DirectionalLight(0xffffff,2.05);light.position.set(3.5,-4,6);scene.add(light);
const fill=new THREE.DirectionalLight(0x9fc5e8,1.3);fill.position.set(-4,2,3);scene.add(fill);
const grid=new THREE.GridHelper(16,80,0xced9e9,0xdde6f0);grid.rotation.x=Math.PI/2;grid.position.z=-.001;scene.add(grid);
const shade=document.createElement('canvas');shade.width=shade.height=128;
const shadowContext=shade.getContext('2d'),gradient=shadowContext.createRadialGradient(64,64,0,64,64,64);
gradient.addColorStop(0,'rgba(33,53,81,.31)');gradient.addColorStop(.46,'rgba(33,53,81,.12)');gradient.addColorStop(1,'rgba(33,53,81,0)');shadowContext.fillStyle=gradient;shadowContext.fillRect(0,0,128,128);
const contact=new THREE.Mesh(new THREE.PlaneGeometry(.48,.35),new THREE.MeshBasicMaterial({fog:false,map:new THREE.CanvasTexture(shade),transparent:true,depthWrite:false}));contact.position.set(.026,.016,0);scene.add(contact);
let viewWidth = 0, viewHeight = 0, viewOffset = 0, viewPixelRatio = 0;
let cameraAdjusted = false;
let sceneDirty = true;
let frameDirty = true;
function resize() {
  if (!renderer) return;
  const {clientWidth: width, clientHeight: height} = $('#viewport');
  if (!width || !height) return;

  const hasWindow = !$('.params').hidden || !$('.data-panel').hidden;
  const offset = width <= 960 && hasWindow && !document.body.classList.contains('focus')
    ? 0.18 * height
    : 0;
  // Match the display's device pixels, within a 4K-sized WebGL buffer budget.
  const maxPixels = 3840 * 2160;
  const maxSide = renderer.capabilities.maxTextureSize;
  const pixelRatio = Math.min(devicePixelRatio, Math.sqrt(maxPixels / (width * height)), maxSide / width, maxSide / height);
  const dimensionsChanged = width !== viewWidth || height !== viewHeight;
  if (dimensionsChanged || offset !== viewOffset) {
    camera.setViewOffset(width, height, 0, offset, width, height);
    viewWidth = width;
    viewHeight = height;
    viewOffset = offset;
    frameDirty = true;
  }
  if (dimensionsChanged || pixelRatio !== viewPixelRatio) {
    renderer.setPixelRatio(pixelRatio);
    renderer.setSize(width, height, false);
    viewPixelRatio = pixelRatio;
    frameDirty = true;
  }
  if (dimensionsChanged && !cameraAdjusted) applyReferenceView();
}
function applyReferenceView() {
  const distance = Math.max(2.12, 1.82 / camera.aspect, viewWidth <= 960 ? 0 : 3.85 / camera.aspect);
  scene.fog.near = distance - 0.1;
  scene.fog.far = distance + 2.5;
  controls.reset();
  controls.target.set(0.13, 0, 0.42);
  camera.position.copy(controls.target).addScaledVector(
    new THREE.Vector3(0.49, -0.82, 0.32).normalize(), distance,
  );
  controls.update();
}
function fitView() {
  resize();
  // Settle any pending orbit damping before moving to the reference pose.
  controls.enableDamping = false;
  applyReferenceView();
  controls.enableDamping = true;
  cameraAdjusted = false;
  frameDirty = true;
}
function cartesianAxisView(axis) {
  controls.enableDamping=false;
  controls.reset();
  controls.target.fromArray(rt.target);
  const offset=new THREE.Vector3().setComponent(axis,.58);
  if(axis===2)offset.y=-.0001;
  camera.position.copy(controls.target).add(offset);
  controls.update();
  controls.enableDamping=true;
  cameraAdjusted=true;
  frameDirty=true;
}
function rendererInit(){
 renderer=new THREE.WebGLRenderer({antialias:true,preserveDrawingBuffer:true,powerPreference:'high-performance'});
 renderer.outputColorSpace=THREE.SRGBColorSpace;renderer.toneMapping=THREE.ACESFilmicToneMapping;renderer.toneMappingExposure=1;renderer.shadowMap.enabled=false;
 $('#viewport').append(renderer.domElement);
 camera=new THREE.PerspectiveCamera(38,innerWidth/innerHeight,.01,30);camera.up.set(0,0,1);
 controls=new OrbitControls(camera,renderer.domElement);controls.minDistance=.48;controls.maxDistance=5;controls.enablePan=false;controls.enableDamping=true;controls.dampingFactor=.075;
 controls.addEventListener('start', () => { cameraAdjusted = true; });
 controls.addEventListener('change', () => { frameDirty = true; });
 renderer.domElement.setAttribute('aria-label', 'FR3 三维仿真画布');
 resize();
}
function geom(meshId) {
  let vs = model.mesh_vertadr[meshId],
    vn = model.mesh_vertnum[meshId],
    fs = model.mesh_faceadr[meshId],
    fn = model.mesh_facenum[meshId],
    g = new THREE.BufferGeometry();
  g.setAttribute(
    "position",
    new THREE.BufferAttribute(
      new Float32Array(model.mesh_vert.slice(vs * 3, (vs + vn) * 3)),
      3,
    ),
  );
  g.setIndex(
    new THREE.BufferAttribute(
      new Uint32Array(model.mesh_face.slice(fs * 3, (fs + fn) * 3)),
      1,
    ),
  );
  g.computeVertexNormals();
  return g;
}
function sync() {
  mj.mjv_updateScene(
    model,
    plant.data,
    optDesc,
    perturbDesc,
    camDesc,
    mj.mjtCatBit.mjCAT_ALL.value,
    sceneDesc,
  );
  const visible = new Set(), geoms=sceneDesc.geoms;
  for (let i = 0; i < sceneDesc.ngeom; i++) {
    const g = geoms.get(i);
    if (!g) continue;
    try {
      if (g.type !== mj.mjtGeom.mjGEOM_MESH.value || g.dataid < 0) continue;
      const id = Math.floor(g.dataid / 2),
        key = `${g.objid}:${id}`;
      visible.add(key);
      let p = parts.get(key);
      if (!p) {
        p = new THREE.Mesh(
          geom(id),
          new THREE.MeshPhongMaterial({fog:false,color:new THREE.Color(g.rgba[0],g.rgba[1],g.rgba[2]).convertSRGBToLinear(),shininess:28,specular:0x161e2a,side:THREE.FrontSide}),
        );
        p.matrixAutoUpdate = false;
        p.castShadow = true;
        p.receiveShadow = true;
        scene.add(p);
        parts.set(key, p);
      }
      const m = g.mat,
        pos = g.pos;
      p.matrix.set(
        m[0],
        m[1],
        m[2],
        pos[0],
        m[3],
        m[4],
        m[5],
        pos[1],
        m[6],
        m[7],
        m[8],
        pos[2],
        0,
        0,
        0,
        1,
      );
      p.visible = true;
      p.matrixWorldNeedsUpdate = true;
    } finally {
      g.delete();
    }
  }
  geoms.delete();
  for (const [k, p] of parts) if (!visible.has(k)) p.visible = false;
}
let message = "",
  tool = "force",
  drag = null,
  pairPhase = null,
  savedConfig = null,
  mouseData = null,
  cursorIndex = -1,
  userClosedData = false,
  frameTimes = [],
  lastUI = 0,
  wallStart = 0,
  simStart = 0;
const say = (t) => {
  message = t;
  $("#hint").textContent = t;
};
function updateFootnote() {
  const note = $('#foot-status');
  if (!plant) return;
  if (isIdentification()) {
    const dt = activeKey === 'id-friction' ? '扫速逆动力学' : '1 ms / 步';
    const state = identification.fault ? '故障' : running ? '运行中' : identification.review ? '记录回看' :
      identification.finished ? '已完成' : identification.time ? '已暂停' : '就绪';
    note.textContent = state + ' · ' + dt;
  } else note.textContent = $('#status').textContent + ' · ' + (mode === 'position' ? '2 ms / 步' : '1 ms / 步');
}
function panel(name, on) {
  if (innerWidth <= 960 && on)
    document.querySelectorAll(".panel").forEach((p) => (p.hidden = true));
  $(name).hidden = !on;
  $('#param').setAttribute('aria-expanded', String(!$('.params').hidden));
  $('#data').setAttribute('aria-expanded', String(!$('.data-panel').hidden));
  resize();
}
function openData() {
  if (!userClosedData) panel(".data-panel", true);
}
function selectJoint(i) {
  selected = i;
  if(isIdentification()||isTaskSpace()) return;
  rt.selected = i;
  const j = jointInfo(`fr3_joint${i + 1}`);
  if ($("#joint")) $("#joint").value = i;
  if ($("#target")) {
    $("#target").value = (rt.target[i] * deg).toFixed(4);
    $("#target").min = j.range[0] * deg;
    $("#target").max = j.range[1] * deg;
    $("#target-slider").min = j.range[0] * deg;
    $("#target-slider").max = j.range[1] * deg;
    $("#target-slider").value = rt.target[i] * deg;
    if($("#stiffness"))$("#stiffness").value = rt.K[i];
    if($("#damping"))$("#damping").value = rt.D[i];
  }
  frameDirty = true;
  updateTargetRing();
  ui();
}
function ui() {
  if (isIdentification()) { identificationUI?.draw(); identificationTransport(); updateFootnote(); return; }
  if (!rt) return;
  const s = rt.state();
  $("#time").textContent = s.time.toFixed(3) + " s";
  $("#midpoint-label").hidden = true;
  const horizon = scriptedAdmittance()?3.5:rt.script ? rt.script.total * rt.dt : rt.ended === "complete" ? s.time : 60;
  const bar = $("#platform-progress");
  bar.max = horizon * 1000;
  bar.value = s.time * 1000;
  bar.setAttribute("aria-label", rt.script || rt.ended === "complete" ? "预设进度" : "记录时长（最多 60 秒）");
  $("#duration-label").textContent = `${+horizon.toFixed(3)} s`;
  $("#status").textContent = pairPhase
    ? `${pairPhase} ${running ? "运行中" : "暂停"}`
    : rt.ended === "fault"
      ? "故障"
      : rt.ended === "complete"
        ? "实验完成"
        : running
          ? "运行中"
          : "已暂停";
  updateFootnote();
  updatePlayButton();
  $("#step").disabled = running || rt.ended === "fault";
  if(mode==='admittance'){
    const compare=pairedAdmittance();
    const scripted=scriptedAdmittance();
    $('#projection').hidden=$('#force').hidden=scripted;
    $('#projection').value=String(rt.axis);
    $('#projection').disabled=!!rt.script||!!rt.fault;
    $('#force').disabled=!!rt.script||!!rt.fault;
    $('#observe').disabled=!!rt.fault;
    $('#run').disabled=scripted&&(!rt.script||!!rt.fault);
    if(scripted&&!rt.script)$('#step').disabled=true;
    $('#status').textContent=rt.fault?'故障':compare&&rt.script?`${rt.script.phase} 组 · ${running?'运行中':'已暂停'}`:running?'运行中':rt.ended==='aborted'?'已停止':
      rt.ended==='complete'?'实验完成':rt.tick?'已暂停':'就绪';
    bar.setAttribute('aria-label',rt.script?'预设进度':'仿真时间');
    updateFootnote();
    admittanceUI?.refresh();
    return;
  }
  if(mode==="cartesian"){
    const attitude=rt.view==='attitude';
    $("#force").hidden=attitude;
    $("#couple-tool").hidden=!attitude;
    $("#projection").hidden=attitude;
    $("#target-tool").textContent=attitude?"旋转目标":"移动目标";
    $("#release").textContent=attitude?"撤力偶 / 停止":"撤力 / 停止";
    $("#status").textContent=rt.script?.phase ? rt.script.phase+(running?" 运行中":" 已暂停") :
      rt.fault?"故障":rt.ended==="aborted"?"已停止":rt.ended==="complete"?"实验完成":running?"运行中":rt.tick?"已暂停":"就绪";
    bar.setAttribute("aria-label",rt.script?"预设进度":"仿真时间");
    for(const id of ["force","couple-tool","target-tool","projection"])$("#"+id).disabled=!!rt.script||!!rt.fault;
    $("#observe").disabled=!!rt.fault;
    updateFootnote();
    cartesianUI?.refresh(message);
    return;
  }
  const r = rt.result;
  $("#metric").textContent =
    `J${selected + 1} · ${(s.q[selected] * deg).toFixed(3)}° · ${rt.rows.length} 步${rt.truncated ? " · 已截断，最近 60 s" : ""}${rt.rows.at(-1)?.saturated.some(Boolean) ? " · 电机限幅" : ""}` +
    (r
      ? `\nJ${r.joint_index + 1} 指标 · 峰值 ${(r.peak_rad * deg).toFixed(3)}° · 恢复 ${r.recovery_s === null ? "观察期内未稳定" : r.recovery_s.toFixed(3) + " s"} · 末段 ${(r.residual_rad * deg).toFixed(4)}°${r.overshoot_percent === null ? "" : " · 超调 " + r.overshoot_percent.toFixed(2) + "%"}${r.saturated ? " · 受限" : ""}`
      : "");
  if (rt.pair?.complete) {
    const a = rt.pair.A.result,
      b = rt.pair.B.result;
    $("#metric").textContent +=
      `\nA ${(a.peak_rad * deg).toFixed(3)}° / B ${(b.peak_rad * deg).toFixed(3)}°${a.saturated || b.saturated ? " · 受限，不作优劣结论" : " · 同工况峰值"}`;
  }
  document
    .querySelectorAll("#controls input,#controls select,#controls button")
    .forEach((e) => (e.disabled = !!rt.script || !!pairPhase));
  draw();
}
function draw() {
  if(isIdentification()){identificationUI?.draw();return;}
  if(mode==='admittance'){admittanceUI?.draw();return;}
  if(mode==="cartesian"){cartesianUI?.draw();return;}
  const c = $("#plot");
  if ($(".data-panel").hidden) return;
  const ctx = c.getContext("2d"),
    w = c.width,
    h = c.height;
  ctx.clearRect(0, 0, w, h);
  ctx.font = "16px sans-serif";
  const sets = rt.pair
    ? [
        { rows: rt.pair.A.rows, color: "#2451d4", dash: [] },
        ...(rt.pair.B || pairPhase?.startsWith("B")
          ? [
              {
                rows: rt.pair.B?.rows ?? rt.rows,
                color: "#8652bb",
                dash: [9, 4, 2, 4],
              },
            ]
          : []),
      ]
    : [{ rows: rt.rows, color: "#2451d4", dash: [] }];
  const preview = rt.state();
  $('#control-current').textContent = (preview.q[selected]*deg).toFixed(3);
  $('#control-legend').innerHTML = rt.pair
    ? '<span>A · K=60</span><span class="b-legend">B · K=240</span>'
    : '<span>实际角度</span>' + (mode === 'impedance' ? '<span class="reference">目标角度</span>' : '');
  if (!sets[0].rows.length) {
    ctx.font = "25px sans-serif";
    ctx.fillStyle = "#54657f";
    ctx.fillText("运行后显示曲线", 58, 120);
    return;
  }
  const signal = $("#signal").value;
  const end = Math.max(...sets.map((s) => s.rows.at(-1)?.state_time_s ?? 0)),
    start = Math.min(...sets.map((s) => s.rows[0]?.command_time_s ?? 0));
  const X = (t) => 58 + ((t - start) / (end - start || 1)) * (w - 75);
  for (let track = 0; track < 2; track++) {
    const Y0 = track * 160 + 25,
      H = 108;
    const value = (r) =>
      track === 0
        ? r.q[selected] * deg
        : signal === "F"
          ? Math.hypot(...r.F)
          : r[signal][selected] * (signal === "v" ? deg : 1);
    const all = sets.flatMap((s) => s.rows.map(value));
    if (track === 0 && mode === "impedance")
      for (const r of sets[0].rows) all.push(r.target[selected] * deg);
    const lo = all.reduce((v, x) => Math.min(v, x), Infinity) - 0.1,
      hi = all.reduce((v, x) => Math.max(v, x), -Infinity) + 0.1,
      Y = (v) => Y0 + H - ((v - lo) / (hi - lo || 1)) * H;
    ctx.fillStyle = "#536278";
    ctx.fillText(
      track === 0 ? "角度 °" : $("#signal").selectedOptions[0].textContent,
      6,
      Y0 - 7,
    );
    ctx.fillText(hi.toFixed(2), 3, Y0 + 15);
    ctx.fillText(lo.toFixed(2), 3, Y0 + H);
    ctx.strokeStyle = "#dce5ef";
    ctx.setLineDash([]);
    ctx.strokeRect(58, Y0, w - 75, H);
    for (const s of sets) {
      ctx.fillStyle = "#d9e9ff77";
      for (let i = 0; i < s.rows.length; i++) {
        const r = s.rows[i];
        if (r.source !== "none")
          ctx.fillRect(
            X(r.command_time_s),
            Y0,
            Math.max(1, ((w - 75) * 0.001) / (end - start || 1)),
            H,
          );
      }
      ctx.strokeStyle = s.color;
      ctx.setLineDash(s.dash);
      ctx.beginPath();
      const stride = Math.max(1, Math.floor(s.rows.length / 1000));
      s.rows.forEach((r, i) => {
        if (i % stride && i !== s.rows.length - 1) return;
        const x = X(r.state_time_s),
          y = Y(value(r));
        i ? ctx.lineTo(x, y) : ctx.moveTo(x, y);
      });
      ctx.stroke();
    }
    if (track === 0 && mode === "impedance") {
      ctx.setLineDash([8, 5]);
      ctx.strokeStyle = "#e58a24";
      ctx.beginPath();
      sets[0].rows.forEach((r, i) => {
        const x = X(r.command_time_s),
          y = Y(r.target[selected] * deg);
        i ? ctx.lineTo(x, y) : ctx.moveTo(x, y);
      });
      ctx.stroke();
    }
    ctx.setLineDash([]);
    ctx.fillStyle = "#536278";
    ctx.fillText(`${start.toFixed(2)} s`, 58, Y0 + H + 20);
    ctx.fillText(`${end.toFixed(3)} s`, w - 100, Y0 + H + 20);
  }
  const rows = sets.at(-1).rows;
  if (cursorIndex >= 0 && rows.length) {
    const r = rows[Math.min(cursorIndex, rows.length - 1)];
    ctx.strokeStyle = "#324158";
    ctx.beginPath();
    ctx.moveTo(X(r.state_time_s), 12);
    ctx.lineTo(X(r.state_time_s), 300);
    ctx.stroke();
    $("#cursor").textContent =
      `t=${r.state_time_s.toFixed(3)} s · q=${(r.q[selected] * deg).toFixed(5)}° · q̇=${(r.v[selected] * deg).toFixed(5)}°/s · τext=${r.external[selected].toFixed(5)} N·m`;
  }
}
function validInput(id, get, set, min, max, step) {
  const e = $(id);
  const restore = () => (e.value = get());
  e.onkeydown = (ev) => {
    if (ev.key === "Escape") {
      restore();
      e.blur();
      ev.stopPropagation();
    }
    if (ev.key === "Enter") e.blur();
  };
  e.onchange = () => {
    const v = Number(e.value);
    if (
      !e.value.trim() ||
      !Number.isFinite(v) ||
      v < min ||
      v > max ||
      (step && Math.abs((v - min) / step - Math.round((v - min) / step)) > 1e-6)
    ) {
      say(`输入无效，允许 ${min}…${max}${step ? "，步进 " + step : ""}`);
      restore();
      return;
    }
    set(v);
    rt.events.push({ tick: rt.tick, kind: id, value: v });
    ui();
  };
}
let cartesianUI,admittanceUI;
const measurementParams=new URLSearchParams(location.search);
const measureEnabled=()=>measurementParams.has(mode==='admittance'?'p3-measure':'p2-measure');
let p2Measurement;
function startP2Measurement(trial,idle=false){
  if(!measureEnabled())return;
  if(p2Measurement)completeP2Measurement('replaced');
  $('#p2-measurement')?.remove();
  const measurement={start:performance.now(),startTick:rt.tick,priorSteps:0,draws:[],raf:[],frameWork:[],timer:[],context:[],trial,idle};
  p2Measurement=measurement;
  observeP2Context('start');
  measurement.timerId=setInterval(()=>{
    measurement.timer.push(performance.now());
    observeP2Context('timer-sample');
  },250);
  if(idle)measurement.endId=setTimeout(()=>completeP2Measurement('idle-window-complete'),6000);
}
function observeP2Context(event){
  if(!p2Measurement)return;
  const context=p2Measurement.context,current={
    hidden:document.hidden,visibility:document.visibilityState,focused:document.hasFocus(),top_level:window===window.top,
  },prev=context.at(-1);
  if(!['frame','timer-sample'].includes(event)||!prev||Object.keys(current).some(k=>prev[k]!==current[k]))
    context.push({...current,event,t_ms:performance.now()-p2Measurement.start});
}
function completeP2Measurement(reason){
  if(!p2Measurement)return;
  observeP2Context(reason);
  const {start,startTick,priorSteps,draws,raf,frameWork,timer,context,trial,idle,timerId,endId}=p2Measurement;
  clearInterval(timerId);
  clearTimeout(endId);
  const gl=renderer.getContext(),gpu=gl.getExtension('WEBGL_debug_renderer_info');
  const elapsed=(performance.now()-start)/1000;
  const intervalStats=ts=>{
    const i=ts.slice(1).map((t,k)=>t-ts[k]),sorted=i.slice().sort((a,b)=>a-b);
    return {count:ts.length,ms:i,median_ms:sorted[Math.floor(sorted.length*.5)]??null,
      p95_ms:sorted[Math.floor(sorted.length*.95)]??null};
  };
  const callback=intervalStats(raf),render=intervalStats(draws),timers=intervalStats(timer);
  const sortedWork=frameWork.slice().sort((a,b)=>a-b);
  let output=$('#p2-measurement');
  if(!output){output=document.createElement('output');output.id='p2-measurement';output.hidden=true;document.body.append(output);}
  const simulated=(priorSteps+rt.tick-startTick)*rt.dt;
  output.textContent=JSON.stringify({trial,reason,ended:rt.ended,elapsed_s:elapsed,ticks:rt.tick,start_tick:startTick,
    sim_s:simulated,sim_wall:simulated/elapsed,total_ticks:priorSteps+rt.tick-startTick,
    draws:draws.length,draw_fps:draws.length>1?1000*(draws.length-1)/(draws.at(-1)-draws[0]):null,
    median_draw_ms:render.median_ms,p95_draw_ms:render.p95_ms,callback,render,context,idle,
    frame_work:{ms:frameWork,median_ms:sortedWork[Math.floor(sortedWork.length*.5)]??null,
      p95_ms:sortedWork[Math.floor(sortedWork.length*.95)]??null,max_ms:sortedWork.at(-1)??null},
    timer:{requested_ms:250,...timers},
    dpr:devicePixelRatio,css:[viewWidth,viewHeight],buffer:[gl.drawingBufferWidth,gl.drawingBufferHeight],
    renderer:gpu?gl.getParameter(gpu.UNMASKED_RENDERER_WEBGL):gl.getParameter(gl.RENDERER),result:rt.result});
  p2Measurement=null;
}
function bindControlsUI() {
  if(isCompliancePair()){
    admittanceUI=installCompliancePairUI(rt,{
      configure:surface=>{
        if(rt.script||rt.fault||rt.surface===surface)return;
        setRunning(false);rt.reset({surface});sceneDirty=true;ui();
        say('环境已切换 · 从相同 home 重做');
      },
      start:()=>{
        setRunning(false);setTool('observe');rt.start();sceneDirty=true;
        if(innerWidth>960)openData();
        say('A 固定目标 · 世界 +X 10 N');
        startP2Measurement(rt.surface?'compliance-pair-elastic':'compliance-pair-free');
        setRunning(true);
      },
    });
    $('#projection').onchange=null;
    return;
  }
  if(isAdmittanceContact()){
    admittanceUI=installAdmittanceContactUI(rt,{
      configure:surface=>{
        if(rt.script||rt.fault||rt.surface===surface)return;
        setRunning(false);rt.reset({surface});sceneDirty=true;ui();
        say(surface?'虚拟弹性面 · 仅法兰点':'自由空间 · 已回到 home');
      },
      start:()=>{
        setRunning(false);setTool('observe');rt.start();sceneDirty=true;
        if(innerWidth>960)openData();
        say('世界 +X · 0.500–1.500 s · 法兰推力 10 N');
        startP2Measurement(rt.surface?'admittance-contact-elastic':'admittance-contact-free');
        setRunning(true);
      },
    });
    $('#projection').onchange=null;
    return;
  }
  if(isAdmittanceCompare()){
    admittanceUI=installAdmittanceComparisonUI(rt,{
      configure:kind=>{
        if(rt.script||rt.fault||rt.comparisonKind===kind)return;
        setRunning(false);rt.reset({axis:0,preset:'default'});rt.comparisonKind=kind;
        sceneDirty=true;ui();
      },
      start:()=>{
        setRunning(false);setTool('observe');rt.startComparison();sceneDirty=true;
        if(innerWidth>960)openData();
        say('A 组 · 世界 +X 10 N，保持原机位');
        startP2Measurement('admittance-compare-'+rt.comparisonKind);
        setRunning(true);
      },
    });
    $('#p3-input-mode').onclick=()=>navigate('admittance');
    $('#projection').onchange=null;
    return;
  }
  if(mode==='admittance'){
    const configure=option=>{
      if(rt.script||rt.fault)return;
      setRunning(false);rt.reset(option);sceneDirty=true;
      say('已从 home 开始 · 外力与参考状态已清零');
      ui();
    };
    admittanceUI=installAdmittanceUI(rt,{
      configure,
      start:()=>{
        setRunning(false);setTool('force');rt.start();sceneDirty=true;
        $('#hint').classList.remove('error');
        if(innerWidth>960)openData();
        say('世界 +X · 0.500–1.500 s · 法兰 10 N');
        startP2Measurement('admittance-'+rt.preset);
        setRunning(true);
      },
    });
    $('#p3-compare-mode').onclick=()=>navigate('admittance-compare');
    $('#projection').onchange=e=>configure({axis:+e.target.value});
    return;
  }
  $('#projection').onchange=null;
  if(mode==="cartesian"){
    cartesianUI=installCartesianUI(rt,{
      start:(kind,option)=>{
        clearGesture();
        if(kind==='attitude')setTool(option==='pure-couple'?'couple':'target');
        rt.start(kind,option);
        if(['direction','attitude'].includes(kind))startP2Measurement(option);
        $("#hint").classList.remove("error");
        say(kind==="step"?"0.500 s 起目标 +X 20 mm · 无外力":
          kind==="compare"?"同力 A/B · 仅 Kx 不同，两个独立初态":
          kind==="attitude"?(option==="rotation-step"?"0.500 s 起目标绕世界 +Z 转 5° · 无外力或力偶":
           "0.500–1.500 s · 法兰中心绕世界 +Z 施加纯力偶 2 N·m"):
          `0.500–1.500 s · 世界 +${rt.trial?.F?.[1]?'Y':'X'} 10 N · 法兰中心`);
        sceneDirty=true;
        if(innerWidth>960)openData();
        setRunning(true);
      },say,refresh:()=>{frameDirty=true;ui();},isRunning:()=>running,
      pause:()=>setRunning(false),topView:()=>cartesianAxisView(2),axisView:cartesianAxisView,changeTool:setTool,
    });
    $('#p4-from-impedance').onclick=()=>navigate('admittance-controllers');
    return;
  }
  if(mode==="position"){bindPosition();return;}
  const common = `<div class="control"><label>选中关节 <select id="joint">${Array.from({ length: 7 }, (_, i) => `<option value="${i}" ${i === selected ? "selected" : ""}>J${i + 1}</option>`).join("")}</select></label></div>`;
  $("#controls").innerHTML =
    common +
    (mode === "gravity"
      ? `<div class="control"><label>补偿模式 <select id="alpha"><option value="1">重力平衡 · 100%</option><option value="0.9">补偿不足 · 90%</option><option value="0">关闭补偿 · 0%</option></select></label><label>B (N·m·s/rad)<input id="damping" type="number" min="0" max="12" step=".5" value="0"></label><small>τcmd = αg(q) − Bq̇；90% 仅缩放重力估计。</small></div>`
      : `<div class="control"><label>目标角 ° <input id="target" type="number" step=".1"></label><label>拖动目标<input id="target-slider" type="range" step=".1" aria-label="拖动所选关节目标"></label><button id="home-target">以当前姿态为目标</button><label>K (N·m/rad)<input id="stiffness" type="number" min="20" max="240" step="5" value="120"></label><label>D (N·m·s/rad)<input id="damping" type="number" min="2" max="30" step=".5" value="12"></label><button id="apply-all">将 K、D 应用到七轴</button><div>${[60, 120, 240].map((v, i) => `<button data-gain="${v}">${["柔软", "适中", "刚硬"][i]}</button>`).join("")}</div></div><div class="control"><small>从 home 重做，J2；运行中锁定编辑。</small><button id="step-script">阶跃 · +10° · 3 s</button><button id="disturb">抗扰 · +8 N·m · 3.5 s</button><button id="compare">比较刚度 · 七轴 A/B</button></div>`) +
    `<div class="control"><label>定量作用点<select id="point"><option value="flange">法兰</option><option value="com">所选连杆质心</option></select></label><label>世界方向<select id="axis">${["+X", "−X", "+Y", "−Y", "+Z", "−Z"].map((s, i) => `<option value="${i}">${s}</option>`).join("")}</select></label><label>力 N<input id="magnitude" type="number" min="0" max="20" value="10"></label><label>持续 s<input id="duration" type="number" min=".05" max="2" step=".001" value=".5"></label><button id="push">定量推一下 · 默认 500 步</button></div><small>仿真模型 · 含摩擦与 3 步电机延迟 · 1 ms<br>预设仅用于裸臂仿真，不代表全姿态稳定域。低刚度受静摩擦影响可有残差；高阻尼收敛较慢。</small>`;
  $("#joint").onchange = (e) => selectJoint(+e.target.value);
  if (mode === "gravity") {
    $("#alpha").onchange = (e) => {
      setRunning(false);
      rt.alpha = +e.target.value;
      rt.reset();
      sceneDirty = true;
      say("已归档上一段并从 home 重做");
      ui();
    };
    validInput(
      "#damping",
      () => rt.B,
      (v) => (rt.B = v),
      0,
      12,
      0.5,
    );
  } else {
    const j = jointInfo(`fr3_joint${selected + 1}`);
    validInput(
      "#target",
      () => +(rt.target[selected] * deg).toFixed(4),
      (v) => {
        if (!rt.setTarget(selected, v * rad)) say("目标超出模型关节范围");
      },
      -360,
      360,
    );
    $("#target").onchange = () => {
      const e = $("#target"),
        v = Number(e.value);
      if (!e.value.trim() || !rt.setTarget(selected, v * rad)) {
        say("目标无效或超出所选关节限位");
        e.value = (rt.target[selected] * deg).toFixed(4);
      }
      ui();
    };
    validInput(
      "#stiffness",
      () => rt.K[selected],
      (v) => (rt.K[selected] = v),
      20,
      240,
      5,
    );
    validInput(
      "#damping",
      () => rt.D[selected],
      (v) => (rt.D[selected] = v),
      2,
      30,
      0.5,
    );
    $("#target-slider").oninput = (e) => {
      rt.setTarget(selected, +e.target.value * rad);
      $("#target").value = (rt.target[selected] * deg).toFixed(3);
    };
    $("#home-target").onclick = () => {
      rt.target = Array.from(plant.data.qpos);
      rt.events.push({
        tick: rt.tick,
        kind: "copy-current",
        target: [...rt.target],
      });
      selectJoint(selected);
    };
    $("#apply-all").onclick = () => {
      rt.K.fill(rt.K[selected]);
      rt.D.fill(rt.D[selected]);
      say("仅 K、D 已应用到七轴");
    };
    document.querySelectorAll("[data-gain]").forEach(
      (e) =>
        (e.onclick = () => {
          rt.K[selected] = +e.dataset.gain;
          rt.D[selected] = 12;
          selectJoint(selected);
        }),
    );
    $("#step-script").onclick = () => startScript("step");
    $("#disturb").onclick = () => startScript("disturbance");
    $("#compare").onclick = startCompare;
  }
  $("#push").onclick = () => {
    const f = +$("#magnitude").value,
      t = +$("#duration").value,
      a = +$("#axis").value;
    if (
      !$("#magnitude").value ||
      !$("#duration").value ||
      !Number.isFinite(f) ||
      !Number.isFinite(t) ||
      f < 0 ||
      f > 20 ||
      t < 0.05 ||
      t > 2
    )
      return say("外力需 0…20 N，持续 0.05…2.00 s");
    const point =
      $("#point").value === "com"
        ? {
            body: bodyInfo(`fr3_link${selected + 1}`).id,
            local: Array.from(bodyInfo(`fr3_link${selected + 1}`).ipos),
          }
        : null;
    rt.start("push", {
      joint: selected,
      force: f * (a % 2 ? -1 : 1),
      duration: Math.round(t * 1000) / 1000,
      axis: Math.floor(a / 2),
      point,
    });
    sceneDirty = true;
    openData();
    setRunning(true);
    say(`定量外力 · ${rt.script.total} 步`);
  };
  selectJoint(selected);
}
function startScript(kind) {
  exitCompare();
  rt.selected = 1;
  selected = 1;
  rt.start(kind, { joint: 1 });
  sceneDirty = true;
  selectJoint(1);
  openData();
  setRunning(true);
  say(
    kind === "step"
      ? "J2 +10°，0.500 s 生效，共 3000 步"
      : "J2 +8 N·m，[0.500,1.500) s，共 3500 步",
  );
}
function startCompare() {
  exitCompare();
  savedConfig = { K: [...rt.K], D: [...rt.D], target: [...rt.target] };
  rt.K.fill(60);
  rt.D.fill(12);
  rt.start("disturbance", { joint: 1, torque: 8 });
  sceneDirty = true;
  rt.pair = null;
  pairPhase = "A 柔软 1/2";
  selectJoint(1);
  openData();
  setRunning(true);
  say("七轴统一 K=60 / 240，D=12；两轮同初态同扰动");
}
function exitCompare() {
  if (savedConfig) {
    rt.stop();
    setRunning(false);
    rt.K = [...savedConfig.K];
    rt.D = [...savedConfig.D];
    rt.target = [...savedConfig.target];
    savedConfig = null;
    pairPhase = null;
    selectJoint(selected);
  }
}
function finishScript() {
  if (pairPhase?.startsWith("A")) {
    const A = { ...rt.exportData(), result: rt.result };
    rt.K.fill(240);
    rt.start("disturbance", { joint: 1, torque: 8 });
    sceneDirty = true;
    rt.pair = { A, complete: false };
    pairPhase = "B 刚硬 2/2";
  } else {
    if (pairPhase) {
      rt.pair.B = { ...rt.exportData(), result: rt.result };
      rt.pair.complete = true;
      pairPhase = null;
    }
    setRunning(false);
    say("实验完成；结果保留，可导出或复位。");
  }
  selectJoint(selected);
  ui();
}
function clearGesture() {
  const previous=drag;
  drag = null;
  frameDirty = true;
  if(previous?.kind==='cartesian-rotation'&&previous.active)rt.recordRotation();
  if (rt?.clearMotion) rt.clearMotion();
  else if (rt) rt.clearForce();
  if(previous?.kind?.startsWith("cartesian") && renderer.domElement.hasPointerCapture(previous.id))
    renderer.domElement.releasePointerCapture(previous.id);
  if (controls) controls.enabled = true;
  arrow.visible = false;
  $("#force-label").textContent = mode==='cartesian'&&rt.view==='attitude'?"力偶 0 N·m":
    mode==='admittance'?"仿真外力 0 N":"外力 0 N";
}
function updateToolButtons() {
  for (const [id, value] of [['observe','observe'],['force','force'],['target-tool','target'],['couple-tool','couple']]) {
    document.getElementById(id)?.setAttribute('aria-pressed', String(tool === value));
  }
}
function setTool(value) {
  if(!(mode==='admittance'&&rt.script))clearGesture();
  frameDirty = true;
  tool = value;
  updateToolButtons();
}
function setRunning(v,reason='pause'){
  if (loading || !plant) return;
  if(v&&scriptedAdmittance()&&!rt.script)return;
  if (isIdentification()) {
    running = !!v && !identification.fault && !identification.finished && !identification.review;
    acc = 0;
    last = 0;
    if (running) {
      wallStart = performance.now();
      simStart = identification.time;
    }
    if (message.startsWith('运行降速')) say('');
    identificationTransport();
    return;
  }
  if (v && rt.ended === "fault") return say("请先复位解除故障");
  running = v;
  acc = 0;
  last = 0;
  if (message.startsWith("运行降速")) say("");
  if (!v) {
    if(isTaskSpace())completeP2Measurement(rt.ended==='complete'?'complete':rt.fault?'fault':reason);
    clearGesture();
  }
  else {
    clearGesture();
    wallStart = performance.now();
    simStart = plant.data.time;
  }
  ui();
}
function stop() {
  if (loading || !plant) return;
  if(isIdentification()){setRunning(false);return;}
  rt.stop();
  setRunning(false);
  if (pairPhase) {
    exitCompare();
    say("对照未完成，已恢复个人配置；仅保留已有段，不生成结论");
  } else say("已撤力并停止脚本");
}
const tracePositions = new THREE.Float32BufferAttribute(new Float32Array(4001 * 3), 3);
tracePositions.setUsage(THREE.DynamicDrawUsage);
const endEffectorTrace = new THREE.Line(
  new THREE.BufferGeometry().setAttribute('position', tracePositions),
  new THREE.LineBasicMaterial({ color: 0x0876e8, transparent: true, opacity: 0.65, fog: false }),
);
endEffectorTrace.frustumCulled = false;
endEffectorTrace.visible = false;
scene.add(endEffectorTrace);
let traceCount = 0;
let attachmentOffset;
function appendTrace() {
  const position = identification.data.site_xpos;
  tracePositions.setXYZ(traceCount++, position[attachmentOffset], position[attachmentOffset + 1], position[attachmentOffset + 2]);
  tracePositions.needsUpdate = true;
  endEffectorTrace.geometry.setDrawRange(0, traceCount);
}
function updateTraceVisibility() {
  frameDirty = true;
  endEffectorTrace.visible = activeKey === 'id-fourier' && traceCount > 1 &&
    $('#trail').getAttribute('aria-pressed') === 'true';
}
function stepIdentification() {
  try {
    const previousSize = identification.capture.size;
    identification.advance();
    plant.data = identification.viewData;
    if (activeKey === 'id-fourier' && identification.capture.size > previousSize && previousSize % 5 === 0) {
      appendTrace();
      updateTraceVisibility();
    }
    if (identification.finished) {
      setRunning(false);
      identificationUI.render();
      say(activeKey === 'id-fourier' ? '本轮采集完成，可继续下一步或导出' : '本轴扫速完成，可查看结果');
    }
  } catch (error) {
    setRunning(false);
    $('#hint').classList.add('error');
    say('故障：' + error.message);
  }
}
function step() {
  if (loading || !plant) return;
  sceneDirty = true;
  if (isIdentification()) return stepIdentification();
  try {
    const had = !!rt.script, phase = isTaskSpace()?rt.script?.phase:null;
    rt.step();
    if(phase==="A"&&rt.script?.phase==="B"){
      if(p2Measurement&&pairedAdmittance())p2Measurement.priorSteps+=rt.comparison.A.rows.length;
      simStart=0;wallStart=performance.now();
      say("A 已完成 · B 从同一 home 开始");
    }
    if (
      window.__compliance?.stopAtTick &&
      rt.tick >= window.__compliance.stopAtTick
    )
      setRunning(false);
    if (had && !rt.script) {
      if(isTaskSpace()){
        setRunning(false);
        say(pairedAdmittance()&&rt.comparison.status!=='complete'?"对照未通过 · 查看已采曲线":
          isAdmittanceContact()&&rt.result?.saturated_steps?"实验结束 · 有力矩限幅，查看已采数据":
          !rt.trial&&rt.pair&&!rt.pair.complete?"对照受限，未生成完整比较":"实验完成 · 可查看曲线与指标");
      }else finishScript();
    }
  } catch (e) {
    setRunning(false);
    say("故障：" + e.message + (isTaskSpace()?"；最后有效 tick "+rt.tick:"；保留最后有效状态") + "，请复位。");
    ui();
    $("#hint").classList.add("error");
  }
}
const targetRing = new THREE.Mesh(
  new THREE.TorusGeometry(0.085, 0.004, 8, 72),
  new THREE.MeshBasicMaterial({ color: 0xe58a24, depthTest: false }),
);
targetRing.renderOrder = 10;
targetRing.visible = false;
scene.add(targetRing);
const actualLabel = document.createElement("output");
actualLabel.id = "joint-label";
document.body.append(actualLabel);
const cartesianHandles=createCartesianHandles(scene);
const attitudeHandles=createAttitudeHandles(scene);
const contactScene=createContactScene(scene);
function updateTargetRing() {
  const attitude=mode==='cartesian'&&rt.view==='attitude';
  cartesianHandles.visible(isTaskSpace()&&!attitude);
  attitudeHandles.update(rt,tool,attitude);
  if(isTaskSpace()){
    targetRing.visible=false;
    if(attitude){
      actualLabel.textContent=tool==='target'?'橙环 · 旋转目标':tool==='couple'?'青环 · 拖动施加纯力偶':'观察 · 拖动旋转视角';
      return;
    }
    cartesianHandles.update(rt,tool,camera);
    if(mode==='admittance'){
      actualLabel.textContent=tool==='force'&&!isAdmittanceCompare()?'蓝色法兰 · 沿世界 '+['X','Y','Z'][rt.axis]+' 推拉':'观察 · 拖动旋转视角';
      return;
    }
    actualLabel.textContent=tool==="target"?"橙色目标 · 拖动改变目标位置":tool==="force"?"蓝色法兰 · 拖动施力":"观察 · 拖动旋转视角";
    return;
  }
  if(isIdentification()){targetRing.visible=false;actualLabel.textContent="";return;}
  if (!rt) return;
  const j = jointInfo(`fr3_joint${selected + 1}`).id,
    axis = new THREE.Vector3(...plant.data.xaxis.slice(j * 3, j * 3 + 3)),
    origin = new THREE.Vector3(...plant.data.xanchor.slice(j * 3, j * 3 + 3));
  targetRing.position.copy(origin);
  targetRing.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), axis);
  targetRing.visible =
    (mode === "impedance" || mode==="position") && tool === "target" && !rt.script && !pairPhase;
  actualLabel.textContent =
    (mode === "impedance" || mode === "position")
      ? `J${selected + 1} 实际 ${(plant.data.qpos[selected] * deg).toFixed(2)}° / 目标 ${(rt.target[selected] * deg).toFixed(2)}°`
      : "";
}
const arrow = new THREE.ArrowHelper(
  new THREE.Vector3(1, 0, 0),
  new THREE.Vector3(),
  0.1,
  0x3975d7,
);
arrow.visible = false;
scene.add(arrow);
const ray = new THREE.Raycaster(),
  ndc = new THREE.Vector2();
function rayAt(e) {
  const b = renderer.domElement.getBoundingClientRect();
  ndc.set(
    ((e.clientX - b.left) / b.width) * 2 - 1,
    (-(e.clientY - b.top) / b.height) * 2 + 1,
  );
  ray.setFromCamera(ndc, camera);
}
function bodyFor(mesh) {
  const geomId = Number(
    [...parts].find(([, v]) => v === mesh)?.[0].split(":")[0],
  );
  return Number(model.geom_bodyid[geomId]);
}
function installGestures() {
  const c = renderer.domElement;
  c.style.touchAction = "none";
  c.addEventListener(
    "pointerdown",
    (e) => {
      if (loading) return;
      if (e.isPrimary === false) {
        clearGesture();
        return;
      }
      if(isIdentification())return;
      if (rt.ended === "fault" || rt.script || pairPhase || tool === "observe") return;
      rayAt(e);
      if(isTaskSpace()){
        drag=rt.view==='attitude'?attitudeHandles.begin(e,c,camera,ray.ray,tool,rt,say):
          cartesianHandles.begin(e,c,camera,ray.ray,tool,$("#projection").value,say,
            mode==='admittance'?admittanceLimits.force:undefined);
        if(drag){
          controls.enabled=false;
          c.setPointerCapture(e.pointerId);
          e.preventDefault();e.stopImmediatePropagation();
        }
        return;
      }
      if (tool === "target") {
        if (!ray.intersectObject(targetRing).length) return;
        const j = jointInfo(`fr3_joint${selected + 1}`).id,
          normal = new THREE.Vector3(
            ...plant.data.xaxis.slice(j * 3, j * 3 + 3),
          ),
          origin = targetRing.position.clone(),
          plane = new THREE.Plane().setFromNormalAndCoplanarPoint(
            normal,
            origin,
          ),
          hit = new THREE.Vector3();
        if (!ray.ray.intersectPlane(plane, hit))
          return say("目标轴接近视线，请旋转视角或使用目标滑块");
        drag = {
          kind: "target",
          id: e.pointerId,
          plane,
          origin,
          normal,
          start: hit.sub(origin).normalize(),
          value: rt.target[selected],
        };
        controls.enabled = false;
        c.setPointerCapture(e.pointerId);
        e.stopImmediatePropagation();
        return;
      }
      const hit = ray.intersectObjects(
        [...parts.values()].filter((p) => p.visible),
      )[0];
      if (!hit) return;
      const body = bodyFor(hit.object);
      if (!body || bodyInfo(body).jntnum === 0) return;
      if(mode==="position"){const match=bodyInfo(body).name?.match(/link(\d)/);if(match)selectJoint(Math.min(6,+match[1]-1));e.stopImmediatePropagation();return;}
      const d = plant.data,
        R = d.xmat.slice(body * 9, body * 9 + 9),
        o = d.xpos.slice(body * 3, body * 3 + 3),
        v = hit.point.toArray().map((x, i) => x - o[i]),
        local = [0, 1, 2].map(
          (i) => R[i] * v[0] + R[i + 3] * v[1] + R[i + 6] * v[2],
        );
      const normal = camera.getWorldDirection(new THREE.Vector3());
      drag = {
        id: e.pointerId,
        body,
        local,
        x: e.clientX,
        y: e.clientY,
        active: false,
        plane: new THREE.Plane().setFromNormalAndCoplanarPoint(
          normal,
          hit.point,
        ),
        anchor: hit.point.clone(),
        normal,
      };
      controls.enabled = false;
      c.setPointerCapture(e.pointerId);
      e.stopImmediatePropagation();
      const match = bodyInfo(body).name?.match(/link(\d)/);
      if (match) selectJoint(Math.min(6, +match[1] - 1));
    },
    { capture: true },
  );
  c.addEventListener("pointermove", (e) => {
    if (!drag || drag.id !== e.pointerId) return;
    rayAt(e);
    if(drag.kind?.startsWith("cartesian")){
      frameDirty=true;
      if(rt.view==='attitude')return attitudeHandles.move(drag,e,ray.ray,rt,running,say);
      return cartesianHandles.move(drag,e,ray.ray,rt,running);
    }
    if (drag.kind === "target") {
      const hit = new THREE.Vector3();
      if (!ray.ray.intersectPlane(drag.plane, hit)) return;
      const end = hit.sub(drag.origin).normalize(),
        angle = Math.atan2(
          drag.normal.dot(drag.start.clone().cross(end)),
          drag.start.dot(end),
        );
      if (!rt.setTarget(selected, drag.value + angle)) say("目标超出关节范围");
      selectJoint(selected);
      return;
    }
    const a = new THREE.Vector3();
    if (!ray.ray.intersectPlane(drag.plane, a)) return;
    if (Math.hypot(e.clientX - drag.x, e.clientY - drag.y) < 4 && !drag.active)
      return;
    drag.active = true;
    frameDirty = true;
    drag.anchor.copy(a);
    const current = drag;
    const compute = (point) => {
      const delta = current.anchor.clone().sub(new THREE.Vector3(...point)),
        axis = $("#projection").value;
      if (axis === "plane")
        delta.addScaledVector(current.normal, -delta.dot(current.normal));
      else {
        const k = +axis;
        const dir = new THREE.Vector3().setComponent(k, 1);
        if (Math.abs(dir.dot(current.normal)) > 0.98) {
          say("方向接近视线，请旋转视角或使用定量施力");
          return [0, 0, 0];
        }
        const v = delta.getComponent(k);
        delta.set(0, 0, 0).setComponent(k, v);
      }
      delta.multiplyScalar(150);
      if (delta.length() > 20) delta.setLength(20);
      return delta.toArray();
    };
    drag.compute = compute;
    if (running)
      rt.force = {
        body: drag.body,
        local: drag.local,
        compute,
        source: "drag",
      };
    else say("暂停中仅预览，运行后重新拖动");
  });
  ["pointerup", "pointercancel", "lostpointercapture"].forEach((n) =>
    c.addEventListener(n, e=>{
      if(mode==='admittance'&&(!drag||drag.id!==e.pointerId))return;
      clearGesture();
    }),
  );
  window.addEventListener("focus", () => observeP2Context('focus'));
  window.addEventListener("blur", () => setRunning(false,'blur'));
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) setRunning(false,'hidden');
    else observeP2Context('visible');
  });
  window.addEventListener("keydown", (e) => {
    if (e.key === "Escape") {
      if (!$('#picker').hidden) return closePicker();
      if (isTaskSpace()) {setRunning(false);return;}
      if (e.target.matches("input,select")) return;
      stop();
      $("#picker").hidden = true;
    }
    if (e.code === "Space" && !e.target.matches("input,select,button")) {
      e.preventDefault();
      setRunning(!running);
    }
  });
}
function updateArrow() {
  const contactActive=isAdmittanceContact()||isCompliancePair();
  contactScene.update(rt,contactActive);
  if(contactActive){
    arrow.visible=false;
    $('#force-label').textContent=`合力 ${(rt.appliedContact?.total??0).toFixed(2)} N`;
    return;
  }
  if(isIdentification()||mode==="position"){arrow.visible=false;return;}
  if(mode==="cartesian"&&rt.view==='attitude'){
    arrow.visible=false;
    const M=attitudeHandles.preview(drag)??rt.M,v=M[rt.attitudeAxis];
    $("#force-label").textContent=Math.abs(v)<1e-8?"力偶 0 N·m":
      `力偶 ${"XYZ"[rt.attitudeAxis]} ${v>0?'+':''}${v.toFixed(2)} N·m${running?'':' · 预览'}`;
    return;
  }
  let p, F;
  if(mode==='admittance'){
    p=rt.pose.p;
    const preview=!running&&drag?.kind==='cartesian-force'&&drag.active&&drag.compute;
    F=preview?rt.projectForce(preview(p).F):rt.F;
  }else if(mode==="cartesian"){
    p=rt.pose.p;
    F=drag?.kind==="cartesian-force"&&drag.active?drag.compute?.(p).F:rt.F;
  } else if (drag?.active && drag.kind !== "target") {
    p = rt.worldPoint(drag.body, drag.local);
    F = drag.compute?.(p);
  } else if (running && rt.rows.at(-1)?.source === "quantized") {
    p = rt.rows.at(-1).point;
    F = rt.rows.at(-1).F;
  }
  if (F && Math.hypot(...F) > 1e-8) {
    arrow.position.set(...p);
    arrow.setDirection(new THREE.Vector3(...F).normalize());
    arrow.setLength(0.02 + Math.hypot(...F) * 0.012);
    arrow.setColor(mode==='admittance'?0x087e70:0x3975d7);
    arrow.visible = true;
    $("#force-label").textContent =
      (mode==='admittance'?`仿真外力 ${['X','Y','Z'][rt.axis]} ${F[rt.axis]>0?'+':''}${F[rt.axis].toFixed(1)} N`:
        `外力 ${Math.hypot(...F).toFixed(1)} N`) + (running||!drag?"":" · 预览");
  } else {
    arrow.visible = false;
    $("#force-label").textContent = mode==='admittance'?"仿真外力 0 N":"外力 0 N";
  }
}
function animate(t) {
  requestAnimationFrame(animate);
  if(loading||!plant){last=t;return;}
  const measured=p2Measurement&&(running||p2Measurement.idle)?p2Measurement:null;
  const frameStarted=measured?performance.now():0;
  if(measured){
    measured.raf.push(t);
    observeP2Context('frame');
  }
  if (last) {
    frameTimes.push(t - last);
    if (frameTimes.length > 5000) frameTimes.shift();
    if (running) {
      acc += (t - last) / 1000 * +$("#platform-rate").value;
      const stopAt = performance.now() + 11;
      while (running && acc >= (isIdentification()?.001:rt.dt) && performance.now() < stopAt) {
        step();
        acc -= isIdentification()?.001:rt.dt;
      }
      if (acc > 0.25) {
        say(
          `运行降速 · 实际 ${(((isIdentification()?identification.time:plant.data.time) - simStart) / ((performance.now() - wallStart) / 1000)).toFixed(2)}× · 积压 ${acc.toFixed(2)} s`,
        );
      }
    }
  }
  last = t;
  resize();
  if (sceneDirty) {
    sync();
    sceneDirty = false;
    frameDirty = true;
  }
  controls.update();
  if (frameDirty) {
    updateTargetRing();
    updateArrow();
    renderer.render(scene, camera);
    if(measured)measured.draws.push(performance.now());
    frameDirty = false;
  }
  if (t - lastUI > 100) {
    ui();
    lastUI = t;
  }
  if(measured)measured.frameWork.push(performance.now()-frameStarted);
}
function download(name, text, type) {
  const url = URL.createObjectURL(new Blob([text], { type }));
  const a = document.createElement("a");
  a.href = url;
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 3000);
}
function exportRun(d, label = "current") {
  if (!d) return say("暂无该段记录");
  download(`RoboArm-${mode}-${label}.csv`, d.csv, "text/csv");
  download(
    `RoboArm-${mode}-${label}.json`,
    JSON.stringify({ config: d.config, rows: d.rows }, null, 2),
    "application/json",
  );
}
function movablePanels() {
  document.querySelectorAll(".panel .head").forEach((h) => {
    const p = h.parentElement;
    h.onpointerdown = (e) => {
      if (e.target.closest('button,select,input') || innerWidth <= 960) return;
      const r = p.getBoundingClientRect(),
        x = e.clientX,
        y = e.clientY;
      h.setPointerCapture(e.pointerId);
      h.onpointermove = (v) => {
        p.style.left =
          Math.max(
            0,
            Math.min(innerWidth - p.offsetWidth, r.left + v.clientX - x),
          ) + "px";
        p.style.top =
          Math.max(
            70,
            Math.min(innerHeight - p.offsetHeight - 110, r.top + v.clientY - y),
          ) + "px";
        p.style.right = "auto";
        p.style.bottom = "auto";
      };
      h.onpointerup = () => (h.onpointermove = null);
    };
    h.onkeydown = (e) => {
      if (
        !["ArrowLeft", "ArrowRight", "ArrowUp", "ArrowDown", "Home"].includes(
          e.key,
        )
      )
        return;
      e.preventDefault();
      if (e.key === "Home") {
        p.removeAttribute("style");
        return;
      }
      const r = p.getBoundingClientRect();
      p.style.left =
        Math.max(
          0,
          r.left +
            (e.key === "ArrowLeft" ? -10 : e.key === "ArrowRight" ? 10 : 0),
        ) + "px";
      p.style.top =
        Math.max(
          70,
          r.top + (e.key === "ArrowUp" ? -10 : e.key === "ArrowDown" ? 10 : 0),
        ) + "px";
      p.style.right = "auto";
      p.style.bottom = "auto";
    };
  });
}
const sessions=new Map(), pendingSessions=new Map();
let activeKey='', identification,identificationUI,loading=false,activationRevision=0;
const isIdentification=()=>activeKey.startsWith('id-');
function updatePlayButton() {
  const button = $('#run');
  const label = running ? '暂停仿真' : '开始仿真';
  if (button.getAttribute('aria-label') === label) return;
  button.setAttribute('aria-label', label);
  button.title = label;
  button.innerHTML = icon(running ? 'M8 5v14m8-14v14' : 'M7 4l12 8-12 8Z');
}
const icon = (path) => `<svg aria-hidden="true" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"><path d="${path}"/></svg>`;
function setUpShellIcons() {
  $('#choose').insertAdjacentHTML('afterbegin', icon('M3 3h7v7H3zM14 3h7v7h-7zM3 14h7v7H3zM14 14h7v7h-7z'));
  $('#choose').insertAdjacentHTML('beforeend', icon('M6 9l6 6 6-6'));
  $('#param').insertAdjacentHTML('afterbegin', icon('M3 7h4m4 0h10M3 17h10m4 0h4M7 5h4v4H7zM13 15h4v4h-4z'));
  $('#data').insertAdjacentHTML('afterbegin', icon('M3 3v18h18M6 15l5-6 4 3 6-8'));
  $('#focus').innerHTML = icon('M8 3H3v5m13-5h5v5M3 16v5h5m13-5v5h-5');
  $('#reset').innerHTML = icon('M3 4v6h6M3 10a9 9 0 1 1 1 7');
  $('#step').innerHTML = icon('M5 4l10 8-10 8Zm13 0v16');
}
function identificationTransport(){
  if(!identification)return;
  $('#time').textContent=identification.time.toFixed(2)+' s';
  $('#record-status').textContent=identification.fault?'采集失败':identification.review?'记录回看':identification.finished?'已采集':running?'采集中':identification.capture.size?'已暂停':'已就绪';
  updatePlayButton();
  const replay=!['id-fourier','id-friction'].includes(activeKey)||identification.review;
  $('#run').hidden=replay;$('#step').hidden=replay;
  $('#midpoint-label').hidden=activeKey!=='id-fourier';
  $('#run').disabled=!!identification.fault||identification.finished;
  $('#step').disabled=running||!!identification.fault||identification.finished;
  $('#reset').hidden=!['id-fourier','id-friction'].includes(activeKey);$('#reset').disabled=false;
  $('#status').textContent=identification.fault?'故障':replay?'记录回看':running?'运行中':identification.finished?'采集完成':'已暂停';
  updateFootnote();
}
async function makeSession(key){
  if(key==='identification'){
    const {model:m}=await loadModel(mj,'./fr3-torque.xml');
    identification=new IdentificationSession(mj,m);
    const attachment = m.site('attachment_site');
    try { attachmentOffset = attachment.id * 3; }
    finally { attachment.delete(); }
    identificationUI=createIdentificationUI(identification,{navigate,pause:()=>setRunning(false),refresh:()=>{plant.data=identification.viewData;sceneDirty=true;ui();},download});
    identification.health().then(()=>{if(isIdentification())identificationUI.render();});
    return {plant:{model:m,data:identification.data},mode:'identification',rt:null};
  }
  if(key==='joint-control'){
    const {model:m}=await loadModel(mj,'./fr3-browser.xml');const runtime=new PositionSession(mj,m);
    return {plant:{model:m,data:runtime.data,mujoco:mj},rt:runtime,mode:'position'};
  }
  const response=await fetch('./fr3-torque.xml');if(!response.ok)throw Error('模型资源 '+response.status);
  const xml=await response.text(),profile=await(await fetch('./fr3-torque-verification.json')).json();
  const p=await loadTorquePlant(mj,xml,async n=>{const r=await fetch('./assets/'+n);if(!r.ok)throw Error('网格 '+r.status);return new Uint8Array(await r.arrayBuffer());},profile);
  const m=key==='gravity'?'gravity':key==='cartesian-impedance'?'cartesian':key.startsWith('admittance')?'admittance':'impedance';
  const runtime=m==='cartesian'?new CartesianRuntime(p):key==='admittance-compare'?new AdmittanceCompareRuntime(p):
    key==='admittance-contact'?new AdmittanceContactRuntime(p):
    key==='admittance-controllers'?new CompliancePairRuntime(p):
    m==='admittance'?new AdmittanceRuntime(p):new TorqueRuntime(p,m);
  runtime.modelHash=Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',new TextEncoder().encode(xml)))).map(v=>v.toString(16).padStart(2,'0')).join('');
  return {plant:p,rt:runtime,mode:m};
}
async function activate(key,initial=false){
  if(!experiments.has(key))key='joint-control';
  if(key===activeKey&&!initial){closePicker();return;}
  const token=++activationRevision;
  if(activeKey){setRunning(false);clearGesture();const current=sessions.get(isIdentification()?'identification':activeKey);if(current)Object.assign(current,{pairPhase,savedConfig,cursorIndex,userClosedData,message,tool,projection:$('#projection').value});}
  if ($('#picker').contains(document.activeElement)) $('#choose').focus({preventScroll:true});
  loading=true;$('#picker').hidden=true;$('#choose').setAttribute('aria-expanded','false');say('正在切换实验…');
  try{
    const sessionKey=key.startsWith('id-')?'identification':key;
    if(!sessions.has(sessionKey)){
      if(!pendingSessions.has(sessionKey))pendingSessions.set(sessionKey,makeSession(sessionKey));
      try {
        const next = await pendingSessions.get(sessionKey);
        sessions.set(sessionKey,next);
      } finally {
        pendingSessions.delete(sessionKey);
      }
    }
    if(token!==activationRevision)return;
    const next=sessions.get(sessionKey);
    activeKey=key;mode=next.mode;plant=next.plant;model=plant.model;rt=next.rt;
    ({pairPhase=null,savedConfig=null,cursorIndex=-1,userClosedData=false,message='',tool='force'}=next);
    if(scriptedAdmittance())tool='observe';
    if(message.startsWith('运行降速'))message='切换已暂停并保留进度；显式运行后继续';
    if(sceneDesc)sceneDesc.delete();sceneDesc=new mj.MjvScene(model,1000);
    sceneDirty = true;
    document.body.dataset.experiment=key;
    $('#controls').hidden=isIdentification();$('#id-controls').hidden=!isIdentification();$('#compliance-data').hidden=isIdentification()||isTaskSpace();$('#id-data').hidden=!isIdentification();$('#p2-data').hidden=mode!=='cartesian';$('#p3-data').hidden=mode!=='admittance';
    const info=experiments.get(key),title=info.topic+' · '+info.name;
    $('#experiment-name').textContent=title;
    $('#panel-title').textContent=key==='id-fourier'?'傅里叶采集':mode==='cartesian'?'P2.1 · 推动末端':isAdmittanceCompare()?'P3.2 · 虚拟质量与阻尼':isAdmittanceContact()?'P3.3 · 接触与跟踪':isCompliancePair()?'P4 · 阻抗与导纳对照':mode==='admittance'?'P3.1 · 外力输入':info.name;
    $('#curve-title').textContent=({'id-friction':'摩擦特性','id-fit':'采集信号','id-validation':'留出误差','id-measured':'历史实测','admittance-contact':'接触与跟踪 · 位移与力','admittance-controllers':'A/B · 位移、推力与反力'})[key]??(isAdmittanceCompare()?'同力 A/B · 位移与外力':mode==='admittance'?'参考、实际与仿真外力':mode==='cartesian'?'法兰位移与外力':'关节信号');
    if (!isIdentification()) $('#id-joint')?.remove();
    $('#record-status').hidden=key!=='id-fourier';
    $('#trail').hidden=key!=='id-fourier';
    updateTraceVisibility();
    $('#platform-rate').hidden=['id-fit','id-validation','id-measured'].includes(key);
    $('#model-description').textContent=mode==='position'?'独立教学模型 · 2 ms 位置伺服': 'FR3 裸臂 · 1 ms 力矩 · Stribeck v1 · vₛ=0.15 rad/s · 黏性阻尼仅计一次';
    if(isIdentification()){identification.view=key;identification.pose();plant.data=identification.viewData;identificationUI.render();}
    else{
      bindControlsUI();$('#signal').value=mode==='impedance'?'external':'v';
      $('#run').hidden=false;$('#step').hidden=false;$('#reset').hidden=false;$('#run').disabled=false;$('#reset').disabled=false;
      if(mode!=='position')updateFriction(model,plant.data.qvel);
      selectJoint(selected);
    }
    let targetButton=$('#target-tool');
    if(!targetButton){targetButton=document.createElement('button');targetButton.id='target-tool';targetButton.textContent='调目标';targetButton.onclick=()=>setTool('target');$('#gesture-tools').insertBefore(targetButton,$('#projection'));}
    targetButton.hidden=!['position','impedance','cartesian'].includes(mode);
    $('#force').hidden=false;$('#couple-tool').hidden=true;$('#release').textContent='撤力 / 停止';
    targetButton.textContent=mode==='cartesian'?'移动目标':'调目标';
    $('#projection').value=mode==='admittance'?String(rt.axis):next.projection??(mode==='cartesian'?'0':'plane');
    $('#projection').options[0].hidden=mode==='admittance';
    for(const id of ['#export-pair','#exit-compare'])$(id).hidden=mode!=='impedance';
    $('#force').textContent=mode==='position'?'选轴':'施力';
    $('#projection').hidden=mode==='position';$('#release').hidden=mode==='position';
    if(!isTaskSpace())for(const id of ['projection','observe','force','target-tool'])$('#'+id).disabled=false;
    $('#force-label').hidden=mode==='position';
    updateToolButtons();
    $('#hint').classList.toggle('error',!!(rt?.fault||identification?.fault&&isIdentification()));
    say(message||(rt?.fault?'故障：'+JSON.stringify(rt.fault)+'；请复位':mode==='position'?'2 ms 位置伺服 · 点选连杆，拖目标环调角度':'切换已暂停并保留进度；显式运行后继续'));
    running=false;acc=0;last=0;ui();
  }catch(e){say('加载失败：'+e.message+'；请重新选择实验重试');$('#hint').classList.add('error');throw e;}
  finally{if(token===activationRevision)loading=false;}
}
function closePicker() {
  $('#picker').hidden = true;
  $('#choose').setAttribute('aria-expanded','false');
  $('#choose').focus({preventScroll:true});
}
function navigate(key) {
  if (key === activeKey) return closePicker();
  location.hash = key;
}
function picker() {
  const topics = $('#topics');
  function showTopic(index) {
    const [, items] = catalog[index];
    Array.from(topics.children).forEach((button, i) => {
      button.setAttribute('aria-pressed', String(i === index));
    });
    $('#experiments').replaceChildren(...items.map(([name,key,condition]) => {
      const entry = document.createElement(key ? 'button' : 'div');
      entry.textContent = name + ' · ' + (key ? condition : '规划中');
      if (key) {
        entry.setAttribute('aria-current', String(key === activeKey));
        entry.onclick = () => navigate(key);
      }
      return entry;
    }));
  }
  topics.replaceChildren(...catalog.map(([name], index) => {
    const button = document.createElement('button');
    button.textContent = name;
    button.onclick = () => showTopic(index);
    return button;
  }));
  $('#choose').onclick = () => {
    if (!$('#picker').hidden) return closePicker();
    const topicIndex = catalog.findIndex(([, items]) => items.some(item => item[1] === activeKey));
    showTopic(Math.max(0, topicIndex));
    $('#picker').hidden = false;
    $('#choose').setAttribute('aria-expanded','true');
  };
  $('#close-picker').onclick = closePicker;
}
function bindPosition(){
  $('#controls').innerHTML=`<label>选中关节<select id="joint">${Array.from({length:7},(_,i)=>`<option value="${i}" ${i===selected?'selected':''}>J${i+1}</option>`).join('')}</select></label><label>目标角 °<input id="target" type="number" step=".1"></label><label>拖动目标<input id="target-slider" type="range" step=".1" aria-label="拖动所选关节目标"></label><p>2 ms 位置伺服；控制量为目标角，不是力矩。原始教学模型未改动。</p>`;
  $('#joint').onchange=e=>selectJoint(+e.target.value);
  $('#target').onchange=()=>{if(!$('#target').value.trim()||!rt.setTarget(selected,+$('#target').value*rad))say('目标无效或超出关节限位');selectJoint(selected);};
  $('#target').onkeydown=e=>{if(e.key==='Enter')e.target.blur();if(e.key==='Escape'){selectJoint(selected);e.target.blur();}};
  $('#target-slider').oninput=e=>{rt.setTarget(selected,+e.target.value*rad);$('#target').value=(rt.target[selected]*deg).toFixed(4);};
}
window.addEventListener('hashchange',()=>activate(location.hash.slice(1)).catch(()=>{}));
async function init() {
  try {
    setUpShellIcons();
    rendererInit();
    mj = await loadMujoco();
    await activate(location.hash.slice(1)||"joint-control",true);
    model = plant.model;
    if(!sceneDesc)sceneDesc = new mj.MjvScene(model, 1000);
    camDesc = new mj.MjvCamera();
    optDesc = new mj.MjvOption();
    perturbDesc = new mj.MjvPerturb();
    mj.mjv_defaultCamera(camDesc);
    mj.mjv_defaultOption(optDesc);
    mj.mjv_defaultPerturb(perturbDesc);
    picker();
    movablePanels();
    installGestures();
    ui();
    $("#run").onclick = () => setRunning(!running);
    if(measurementParams.get('p2-measure')==='detail'){
      const sample=document.createElement('button');
      sample.id='p2-measure-idle';sample.textContent='测量暂停帧';
      sample.onclick=()=>{if(mode==='cartesian'&&!running)startP2Measurement('idle',true);};
      $("#gesture-tools").append(sample);
    }
    $("#step").onclick = () => {
      if (!running) {
        step();
        if(mode==='admittance'){
          // Paused single step samples its input once; no load stays armed afterward.
          rt.clearForce();
          frameDirty=true;
        }
      }
      ui();
    };
    $("#reset").onclick = () => {
      if (loading) return;
      sceneDirty = true;
      if (isIdentification()) {
        setRunning(false);
        identification.reset();
        $('#hint').classList.remove('error');
        if (activeKey === 'id-fourier') {
          traceCount = 0;
          endEffectorTrace.geometry.setDrawRange(0, 0);
          updateTraceVisibility();
        }
        identification.pose();
        plant.data = identification.viewData;
        identificationUI.render();
        identificationTransport();
        return;
      }
      exitCompare();
      setRunning(false);
      if(isAdmittanceContact()||isCompliancePair())rt.stop();
      rt.reset();
      $("#hint").classList.remove("error");
      selectJoint(selected);
      say(mode==='admittance'?"已复位到 home · 参考位移和速度清零":"已复位到 home，保留增益");
      ui();
    };
    $("#param").onclick = () => panel(".params", $(".params").hidden);
    $("#data").onclick = () => {
      userClosedData = !$(".data-panel").hidden;
      panel(".data-panel", $(".data-panel").hidden);
    };
    $("#close-param").onclick = () => {
      panel(".params", false);
      $("#param").focus();
    };
    $("#close-data").onclick = () => {
      userClosedData = true;
      panel(".data-panel", false);
      $("#data").focus();
    };
    $("#export").onclick = () => exportRun(rt.exportData());
    $("#export-previous").onclick = () => exportRun(rt.archived, "previous");
    $("#export-pair").onclick = () => {
      if (rt.pair) {
        exportRun(rt.pair.A, "A");
        if (rt.pair.B) exportRun(rt.pair.B, "B");
      }
    };
    $("#exit-compare").onclick = exitCompare;
    $("#release").onclick = stop;
    $('#observe').onclick = () => setTool('observe');
    $('#force').onclick = () => setTool('force');
    $('#couple-tool').onclick = () => setTool('couple');
    $("#reset-view").onclick = () => {
      fitView();
    };
    $('#trail').onclick = () => {
      const visible = $('#trail').getAttribute('aria-pressed') === 'true';
      $('#trail').setAttribute('aria-pressed', String(!visible));
      updateTraceVisibility();
    };
    $("#focus").onclick = () => {
      document.body.classList.toggle("focus");
      resize();
      $("#focus").setAttribute(
        "aria-pressed",
        String(document.body.classList.contains("focus")),
      );
    };
    $("#signal").onchange = draw;
    $("#plot").onpointermove = (e) => {
      const b = e.target.getBoundingClientRect();
      cursorIndex = Math.round(
        Math.max(0, Math.min(1, (e.clientX - b.left) / b.width)) *
          (rt.rows.length - 1),
      );
      draw();
    };
    $("#plot").onkeydown = (e) => {
      if (e.key.startsWith("Arrow")) {
        e.preventDefault();
        cursorIndex = Math.max(
          0,
          Math.min(
            rt.rows.length - 1,
            cursorIndex + (e.key === "ArrowLeft" ? -1 : 1),
          ),
        );
        draw();
      }
    };
    const narrowScreen = matchMedia('(max-width: 960px)');
    function updatePanelLayout() {
      if (narrowScreen.matches && !$('.params').hidden && !$('.data-panel').hidden) {
        panel('.data-panel', false);
      }
      resize();
    }
    narrowScreen.addEventListener('change', updatePanelLayout);
    updatePanelLayout();
    $('#param').setAttribute('aria-expanded', String(!$('.params').hidden));
    $('#data').setAttribute('aria-expanded', String(!$('.data-panel').hidden));
    say(isIdentification()?"本轮辨识 · 先运行采集或扫速，再计算参数与留出验证":mode==="position"?"2 ms 位置伺服 · 点选连杆，拖目标环调角度":isAdmittanceCompare()?"选择改质量或改阻尼，再运行同力 A/B":isAdmittanceContact()?"观察实际法兰何时接触，撤去推力后何时分离":isCompliancePair()?"先试自由空间，再用同一虚拟面观察两组法兰轨迹":mode==="admittance"?"运行后拖蓝点施力，松手撤力；暂停时仅预览":mode==="cartesian"?"暂停拖力仅预览；按住蓝色法兰施力，拖空白旋转视角。":"1 ms Stribeck 力矩模型 · 暂停时拖动仅预览");
    ui();
    $("#close-report").onclick=()=>$("#report").close();
    requestAnimationFrame(animate);
    if(location.search.includes('test'))window.__platform={
      navigate:async key=>{history.pushState(null,'','#'+key);await activate(key);},
      flangeHandle:(which="actual")=>cartesianHandles.pixel(which,renderer.domElement,camera),
      cartesianOverlay:cartesianHandles.overlay,
      attitudeRing:index=>attitudeHandles.sample(renderer.domElement,camera,index),
      get identification(){return identification;},get runtime(){return rt;},get plant(){return plant;},
      state:()=>({active:activeKey,running,loading,mode,canvasCount:document.querySelectorAll('#viewport canvas').length,
        navigationEntries:performance.getEntriesByType('navigation').length,
        camera:{position:camera.position.toArray(),target:controls.target.toArray()},
        capture:identification?{size:identification.capture.size,count:identification.capture.count}:null,
        sessions:Object.fromEntries([...sessions].map(([k,s])=>[k,s.rt?{tick:s.rt.tick,time:s.plant.data.time,ended:s.rt.ended}: {capture:identification.capture.size}]))}),
      advance:n=>{for(let i=0;i<n;i++)step();ui();},
      compareUninterruptedCapture: () => {
        const {model, plant, capture} = identification;
        const data = new mj.MjData(model);
        const baseline = createCapture(mj, plant, data, fr3FourierReferenceAt);
        const bounds = model.dof_frictionloss.slice();
        try {
          baseline.reset();
          for (let i = 0; i < captureLimit; i++) baseline.advance();
          const maxErrors = Array(5).fill(0);
          for (let i = 0; i < baseline.values.length; i++) {
            const signal = Math.floor((i % captureStride) / 7);
            maxErrors[signal] = Math.max(maxErrors[signal], Math.abs(baseline.values[i] - capture.values[i]));
          }
          return maxErrors;
        } finally {
          model.dof_frictionloss.set(bounds);
          baseline.dispose();
          data.delete();
        }
      },
      setRunning,startCompare,clearGesture,
    };
    if (location.search.includes("test"))
      window.__compliance = {
        get rt(){return rt;},
        step: (n) => {
          for (let i = 0; i < n; i++) step();
          ui();
          return rt.state();
        },
        state: () => rt.state(),
        render: () => ({
          meshes: parts.size,
          triangles: [...parts.values()].reduce(
            (n, p) => n + p.geometry.index.count / 3,
            0,
          ),
        }),
        frameTimes: () => frameTimes,
        targetHandlePoints: () =>
          Array.from({ length: 12 }, (_, i) => {
            const v = new THREE.Vector3(
              0.085 * Math.cos((i * Math.PI) / 6),
              0.085 * Math.sin((i * Math.PI) / 6),
              0,
            )
              .applyQuaternion(targetRing.quaternion)
              .add(targetRing.position)
              .project(camera);
            return {
              x: ((v.x + 1) * innerWidth) / 2,
              y: ((1 - v.y) * innerHeight) / 2,
            };
          }),
        pointerTargets: () =>
          [...parts.values()]
            .filter((p) => p.visible)
            .map((p) => {
              p.geometry.computeBoundingSphere();
              const v = p.geometry.boundingSphere.center
                .clone()
                .applyMatrix4(p.matrix)
                .project(camera);
              return {
                body: bodyFor(p),
                x: ((v.x + 1) * innerWidth) / 2,
                y: ((1 - v.y) * innerHeight) / 2,
              };
            }),
        gesture: () => (drag ? { active: drag.active, body: drag.body } : null),
        setRunning,
        startCompare,
        clearGesture,
      };
  } catch (e) {
    say("加载失败：" + e.message + "；请刷新重试");
    $("#hint").classList.add("error");
  }
}
init();
