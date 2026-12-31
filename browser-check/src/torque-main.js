import { saveLastRun, loadLastRun } from "./compliance-storage.js";
import loadMujoco from "@mujoco/mujoco";
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import {
  loadTorquePlant,
  TorqueRuntime,
  defaultStiffness,
  defaultDamping,
} from "./torque-runtime.js";
import "./torque.css";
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
  mode = location.hash.includes("joint-impedance") ? "impedance" : "gravity",
  last = 0,
  acc = 0;
const parts = new Map(),
  scene = new THREE.Scene();
scene.background = new THREE.Color("#fff");
scene.add(new THREE.HemisphereLight(0xffffff, 0x77808b, 1.7));
const light = new THREE.DirectionalLight(0xffffff, 2.2);
light.position.set(-2, -3, 5);
scene.add(light);
const fill = new THREE.DirectionalLight(0xffffff, 0.7);
fill.position.set(3, 2, 3);
scene.add(fill);
const floor = new THREE.Mesh(
  new THREE.PlaneGeometry(200, 200),
  new THREE.MeshBasicMaterial({ color: "#f7f9fc" }),
);
scene.add(floor);
const shadow = new THREE.Mesh(
  new THREE.PlaneGeometry(200, 200),
  new THREE.ShadowMaterial({ opacity: 0.16 }),
);
shadow.position.z = 0.001;
shadow.receiveShadow = true;
scene.add(shadow);
const grid = new THREE.GridHelper(4, 40, 0xcbd4df, 0xe0e6ee);
grid.rotation.x = Math.PI / 2;
grid.position.z = 0.002;
scene.add(grid);
function resize() {
  if (!renderer) return;
  camera.aspect = innerWidth / innerHeight;
  camera.zoom = Math.min(1, innerWidth / 850);
  if (innerWidth <= 960)
    camera.setViewOffset(
      innerWidth,
      innerHeight,
      0,
      innerHeight * 0.18,
      innerWidth,
      innerHeight,
    );
  else camera.clearViewOffset();
  camera.updateProjectionMatrix();
  renderer.setSize(innerWidth, innerHeight);
}
function rendererInit() {
  renderer = new THREE.WebGLRenderer({
    antialias: true,
    preserveDrawingBuffer: true,
  });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  $("#viewport").append(renderer.domElement);
  camera = new THREE.PerspectiveCamera(38, innerWidth / innerHeight, 0.01, 200);
  camera.up.set(0, 0, 1);
  controls = new OrbitControls(camera, renderer.domElement);
  controls.target.set(0.265, 0, 0.44);
  camera.position.set(-0.635, -1.75, 1.09);
  controls.update();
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
  const visible = new Set();
  for (let i = 0; i < sceneDesc.ngeom; i++) {
    const g = sceneDesc.geoms.get(i);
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
          new THREE.MeshStandardMaterial({
            color: new THREE.Color().setRGB(g.rgba[0], g.rgba[1], g.rgba[2]),
            roughness: 0.68,
          }),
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
  sceneDesc.geoms.delete();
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
function panel(name, on) {
  if (innerWidth <= 960 && on)
    document.querySelectorAll(".panel").forEach((p) => (p.hidden = true));
  $(name).hidden = !on;
}
function openData() {
  if (!userClosedData) panel(".data-panel", true);
}
function selectJoint(i) {
  selected = i;
  rt.selected = i;
  const j = model.jnt(`fr3_joint${i + 1}`);
  if ($("#joint")) $("#joint").value = i;
  if ($("#target")) {
    $("#target").value = (rt.target[i] * deg).toFixed(4);
    $("#target").min = j.range[0] * deg;
    $("#target").max = j.range[1] * deg;
    $("#target-slider").min = j.range[0] * deg;
    $("#target-slider").max = j.range[1] * deg;
    $("#target-slider").value = rt.target[i] * deg;
    $("#stiffness").value = rt.K[i];
    $("#damping").value = rt.D[i];
  }
  ui();
}
function ui() {
  if (!rt) return;
  const s = rt.state();
  $("#time").textContent = s.time.toFixed(3) + " s";
  $("#status").textContent = pairPhase
    ? `${pairPhase} ${running ? "运行中" : "暂停"}`
    : rt.ended === "fault"
      ? "故障"
      : rt.ended === "complete"
        ? "实验完成"
        : running
          ? "运行中"
          : "已暂停";
  $("#run").textContent = running ? "Ⅱ 暂停" : "▶ 运行";
  $("#step").disabled = running || rt.ended === "fault";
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
  if (!sets[0].rows.length) {
    ctx.fillText("运行后显示曲线", 65, 90);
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
function bindControlsUI() {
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
    const j = model.jnt(`fr3_joint${selected + 1}`);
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
            body: model.body(`fr3_link${selected + 1}`).id,
            local: Array.from(model.body(`fr3_link${selected + 1}`).ipos),
          }
        : null;
    rt.start("push", {
      joint: selected,
      force: f * (a % 2 ? -1 : 1),
      duration: Math.round(t * 1000) / 1000,
      axis: Math.floor(a / 2),
      point,
    });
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
  drag = null;
  if (rt) rt.clearForce();
  if (controls) controls.enabled = true;
  arrow.visible = false;
  $("#force-label").textContent = "外力 0 N";
}
function setRunning(v) {
  if (v && rt.ended === "fault") return say("请先复位解除故障");
  running = v;
  acc = 0;
  last = 0;
  if (!v) clearGesture();
  else {
    clearGesture();
    wallStart = performance.now();
    simStart = plant.data.time;
  }
  ui();
}
function stop() {
  rt.stop();
  setRunning(false);
  if (pairPhase) {
    exitCompare();
    say("对照未完成，已恢复个人配置；仅保留已有段，不生成结论");
  } else say("已撤力并停止脚本");
}
function step() {
  try {
    const had = !!rt.script;
    rt.step();
    if (
      window.__compliance?.stopAtTick &&
      rt.tick >= window.__compliance.stopAtTick
    )
      setRunning(false);
    if (had && !rt.script) finishScript();
  } catch (e) {
    setRunning(false);
    say("故障：" + e.message + "；保留最后有效状态，请复位。");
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
function updateTargetRing() {
  if (!rt) return;
  const j = model.jnt(`fr3_joint${selected + 1}`).id,
    axis = new THREE.Vector3(...plant.data.xaxis.slice(j * 3, j * 3 + 3)),
    origin = new THREE.Vector3(...plant.data.xanchor.slice(j * 3, j * 3 + 3));
  targetRing.position.copy(origin);
  targetRing.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), axis);
  targetRing.visible =
    mode === "impedance" && tool === "target" && !rt.script && !pairPhase;
  actualLabel.textContent =
    mode === "impedance"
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
      if (e.isPrimary === false) {
        clearGesture();
        return;
      }
      if (rt.ended === "fault" || rt.script || pairPhase || tool === "observe") return;
      rayAt(e);
      if (tool === "target") {
        if (!ray.intersectObject(targetRing).length) return;
        const j = model.jnt(`fr3_joint${selected + 1}`).id,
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
      if (!body || model.body(body).jntnum === 0) return;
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
      const match = model.body(body).name?.match(/link(\d)/);
      if (match) selectJoint(Math.min(6, +match[1] - 1));
    },
    { capture: true },
  );
  c.addEventListener("pointermove", (e) => {
    if (!drag || drag.id !== e.pointerId) return;
    rayAt(e);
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
    c.addEventListener(n, clearGesture),
  );
  window.addEventListener("blur", () => setRunning(false));
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) setRunning(false);
  });
  window.addEventListener("keydown", (e) => {
    if (e.key === "Escape") {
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
  let p, F;
  if (drag?.active && drag.kind !== "target") {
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
    arrow.visible = true;
    $("#force-label").textContent =
      `外力 ${Math.hypot(...F).toFixed(1)} N${running ? "" : " · 预览"}`;
  } else {
    arrow.visible = false;
    $("#force-label").textContent = "外力 0 N";
  }
}
function animate(t) {
  requestAnimationFrame(animate);
  if (last) {
    frameTimes.push(t - last);
    if (frameTimes.length > 5000) frameTimes.shift();
    if (running) {
      acc += (t - last) / 1000;
      const stopAt = performance.now() + 11;
      while (running && acc >= rt.dt && performance.now() < stopAt) {
        step();
        acc -= rt.dt;
      }
      if (acc > 0.25) {
        say(
          `运行降速 · 实际 ${((plant.data.time - simStart) / ((performance.now() - wallStart) / 1000)).toFixed(2)}× · 积压 ${acc.toFixed(2)} s`,
        );
      }
    }
  }
  last = t;
  sync();
  controls.update();
  updateTargetRing();
  updateArrow();
  renderer.render(scene, camera);
  if (t - lastUI > 100) {
    ui();
    lastUI = t;
  }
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
      if (e.target.closest("button") || innerWidth <= 960) return;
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
const catalog = [
  ["运动学", ["关节操控", "正运动学", "Jacobian 与奇异性", "IK 对比"]],
  ["零空间", ["固定末端调肘", "关节居中"]],
  ["动力学", ["正动力学", "RNEA 逆动力学", "重力补偿", "摩擦与外力"]],
  ["参数辨识", ["激励设计", "数据采集", "参数估计", "留出验证"]],
  ["阻抗控制", ["关节阻抗", "笛卡尔阻抗", "接触扰动"]],
  ["导纳控制", ["外力输入", "虚拟质量与阻尼"]],
];
function picker() {
  catalog.forEach(([name, list], i) => {
    const b = document.createElement("button");
    b.textContent = name;
    b.onclick = () => {
      $("#experiments").replaceChildren(
        ...list.map((n) => {
          const key =
            n === "关节操控"
              ? "joint-control"
              : n === "重力补偿"
                ? "gravity"
                : n === "关节阻抗"
                  ? "joint-impedance"
                  : null;
          const e = document.createElement(key ? "button" : "div");
          e.textContent = n + (key ? " · 可运行" : " · 规划中");
          if (key)
            e.onclick = async () => {
              setRunning(false);
              if (rt.rows.length) {
                try {
                  await saveLastRun(rt.exportData());
                } catch (e) {
                  say("归档失败：" + e.message + "；请先导出当前记录");
                  return;
                }
              }
              sessionStorage.setItem(
                "RoboArm-camera",
                JSON.stringify({
                  position: camera.position.toArray(),
                  target: controls.target.toArray(),
                }),
              );
              location.href = "./fr3-model.html" + location.search + "#" + key;
            };
          return e;
        }),
      );
    };
    $("#topics").append(b);
    if (i === (mode === "gravity" ? 2 : 4)) b.click();
  });
  $("#choose").onclick = () => {
    $("#picker").hidden = !$("#picker").hidden;
    $("#choose").setAttribute("aria-expanded", String(!$("#picker").hidden));
  };
  $("#close-picker").onclick = () => {
    $("#picker").hidden = true;
    $("#choose").focus();
  };
}
async function init() {
  try {
    rendererInit();
    mj = await loadMujoco();
    const response = await fetch("./fr3-torque.xml");
    if (!response.ok) throw Error("模型资源 " + response.status);
    const xml = await response.text();
    const profile = await (
      await fetch("./fr3-torque-verification.json")
    ).json();
    plant = await loadTorquePlant(
      mj,
      xml,
      async (n) => {
        const r = await fetch("./assets/" + n);
        if (!r.ok) throw Error("网格 " + r.status);
        return new Uint8Array(await r.arrayBuffer());
      },
      profile,
    );
    rt = new TorqueRuntime(plant, mode);
    try {
      rt.archived = await loadLastRun();
    } catch {}
    rt.modelHash = Array.from(
      new Uint8Array(
        await crypto.subtle.digest("SHA-256", new TextEncoder().encode(xml)),
      ),
    )
      .map((v) => v.toString(16).padStart(2, "0"))
      .join("");
    model = plant.model;
    sceneDesc = new mj.MjvScene(model, 1000);
    camDesc = new mj.MjvCamera();
    optDesc = new mj.MjvOption();
    perturbDesc = new mj.MjvPerturb();
    mj.mjv_defaultCamera(camDesc);
    mj.mjv_defaultOption(optDesc);
    mj.mjv_defaultPerturb(perturbDesc);
    const title =
      mode === "gravity" ? "动力学 · 重力补偿" : "阻抗控制 · 关节阻抗";
    $("#choose").textContent = title + "⌄";
    $("#panel-title").textContent = title;
    bindControlsUI();
    $("#signal").value = mode === "impedance" ? "external" : "v";
    if (mode === "impedance") {
      const b = document.createElement("button");
      b.id = "target-tool";
      b.textContent = "调目标";
      b.onclick = () => {
        clearGesture();
        tool = "target";
        $("#force").setAttribute("aria-pressed", "false");
        say("拖动橙色轴环或参数内滑块改变目标；实际姿态由物理步推进");
      };
      $("#gesture-tools").insertBefore(b, $("#projection"));
    }
    picker();
    movablePanels();
    installGestures();
    $("#run").disabled = false;
    $("#step").disabled = false;
    $("#reset").disabled = false;
    $("#run").onclick = () => setRunning(!running);
    $("#step").onclick = () => {
      if (!running) step();
      ui();
    };
    $("#reset").onclick = () => {
      exitCompare();
      setRunning(false);
      rt.reset();
      $("#hint").classList.remove("error");
      selectJoint(selected);
      say("已复位到 home，保留增益");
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
    $("#observe").onclick = () => {
      tool = "observe";
      clearGesture();
      $("#force").setAttribute("aria-pressed", "false");
    };
    $("#force").onclick = () => {
      tool = "force";
      $("#force").setAttribute("aria-pressed", "true");
    };
    $("#reset-view").onclick = () => {
      camera.position.set(-0.635, -1.75, 1.09);
      controls.target.set(0.265, 0, 0.44);
      controls.update();
      document
        .querySelectorAll(".panel")
        .forEach((p) => p.removeAttribute("style"));
    };
    $("#focus").onclick = () => {
      document.body.classList.toggle("focus");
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
    window.addEventListener("resize", resize);
    try {
      const saved = JSON.parse(sessionStorage.getItem("RoboArm-camera"));
      if (saved) {
        camera.position.fromArray(saved.position);
        controls.target.fromArray(saved.target);
        controls.update();
      }
    } catch {}
    say("仿真模型 · 含摩擦与电机延迟 · 暂停时拖动仅预览");
    ui();
    requestAnimationFrame(animate);
    if (location.search.includes("test"))
      window.__compliance = {
        rt,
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
if (location.pathname.endsWith("fr3-torque.html"))
  window.addEventListener("hashchange", () => location.reload());
