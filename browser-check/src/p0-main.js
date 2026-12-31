import { saveLastRun, loadLastRun } from "./compliance-storage.js";
import loadMujoco from "@mujoco/mujoco";
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { JointRuntime } from "./p0-runtime.js";
import "./p0.css";
const $ = (s) => document.querySelector(s),
  $$ = (s) => [...document.querySelectorAll(s)];
const deg = 180 / Math.PI,
  rad = 1 / deg;
let mujoco,
  model,
  data,
  runtime,
  renderer,
  camera,
  controls,
  sceneDescription,
  cameraDescription,
  optionDescription,
  perturbDescription;
const renderParts = new Map(),
  scene = new THREE.Scene();
scene.background = new THREE.Color("#ffffff");
scene.fog = new THREE.Fog("#ffffff", 3, 7);
scene.add(new THREE.HemisphereLight(0xffffff, 0x77808b, 1.5));
const light = new THREE.DirectionalLight(0xffffff, 2.2);
light.position.set(-2, -3, 5);
light.castShadow = true;
light.shadow.mapSize.set(2048, 2048);
light.shadow.camera.left = -1.5;
light.shadow.camera.right = 1.5;
light.shadow.camera.top = 1.5;
light.shadow.camera.bottom = -1.5;
light.shadow.bias = -0.0002;
light.target.position.set(0.3, 0, 0.3);
scene.add(light.target);
scene.add(light);
const fill = new THREE.DirectionalLight(0xffffff, 0.7);
fill.position.set(3, 2, 3);
scene.add(fill);
const floor = new THREE.Mesh(
  new THREE.PlaneGeometry(200, 200),
  new THREE.MeshBasicMaterial({ color: "#f7f9fc", toneMapped: false }),
);
floor.receiveShadow = true;
floor.position.z = -0.002;
scene.add(floor);
const shadowFloor = new THREE.Mesh(
  new THREE.PlaneGeometry(200, 200),
  new THREE.ShadowMaterial({ opacity: 0.16 }),
);
shadowFloor.position.z = -0.0015;
shadowFloor.receiveShadow = true;
scene.add(shadowFloor);
const grid = new THREE.GridHelper(4, 40, 0xcbd4df, 0xe0e6ee);
grid.rotation.x = Math.PI / 2;
grid.position.z = -0.001;
scene.add(grid);
const baseAxis = new THREE.AxesHelper(0.22),
  flangeAxis = new THREE.AxesHelper(0.13);
baseAxis.visible = flangeAxis.visible = false;
scene.add(baseAxis, flangeAxis);
const ring = new THREE.Mesh(
  new THREE.TorusGeometry(0.125, 0.003, 10, 120),
  new THREE.MeshBasicMaterial({
    color: 0x0066d6,
    depthTest: false,
    transparent: true,
    opacity: 0.85,
  }),
);
ring.renderOrder = 100;
ring.visible = false;
scene.add(ring);
const targetMark = new THREE.Mesh(
  new THREE.SphereGeometry(0.008, 12, 8),
  new THREE.MeshBasicMaterial({ color: 0xc96216, depthTest: false }),
);
targetMark.renderOrder = 101;
ring.add(targetMark);
const limitMarks = [0, 1].map(() => {
  const mark = new THREE.Mesh(
    new THREE.SphereGeometry(0.005, 10, 6),
    new THREE.MeshBasicMaterial({ color: 0x536278, depthTest: false }),
  );
  mark.renderOrder = 101;
  ring.add(mark);
  return mark;
});
let selected = -1,
  chartJoint = 1,
  pinned = false,
  running = false,
  fault = false,
  ready = false,
  accumulator = 0,
  lastFrame = 0,
  gesture = null,
  down = null,
  topZ = 10,
  cursor = -1,
  zen = false;
const narrow = () => matchMedia("(max-width:960px)").matches;
function hint(message) {
  $("#hint").textContent = message;
}
function setRunning(on) {
  running = on && ready && !fault;
  accumulator = 0;
  lastFrame = 0;
  $("#play-button").textContent = running ? "Ⅱ 暂停" : "▶ 运行";
  $("#runtime-status").textContent = fault
    ? "故障"
    : ready
      ? running
        ? "运行中"
        : "已暂停"
      : "加载中";
  $("#step-button").disabled = !ready || running || fault;
  $("#play-button").disabled = !ready || fault;
}
function error(e, stage = "仿真") {
  fault = true;
  setRunning(false);
  cancelGesture();
  $("#error-panel").hidden = false;
  $("#error-text").textContent = `${stage}失败：${e.message || e}`;
  $("#recover").hidden = !ready || stage !== "数值步进";
  $("#reset-button").disabled = !ready || stage !== "数值步进";
  hint(
    stage === "数值步进"
      ? "已停止。最后有效状态保留；可复位或重新加载。"
      : "已停止。请检查错误阶段后重新加载。",
  );
}
function resetCamera() {
  const target = new THREE.Vector3(0.265, 0, 0.44);
  camera.position.copy(target).add(new THREE.Vector3(-0.9, -1.75, 0.65));
  controls.target.copy(target);
  camera.zoom = innerWidth < 600 ? 0.6 : 1;
  if (innerWidth < 600 && innerHeight > innerWidth)
    camera.setViewOffset(
      innerWidth,
      innerHeight,
      0,
      innerHeight * 0.22,
      innerWidth,
      innerHeight,
    );
  else camera.clearViewOffset();
  camera.updateProjectionMatrix();
  controls.update();
}
function createRenderer() {
  renderer = new THREE.WebGLRenderer({
    antialias: true,
    preserveDrawingBuffer: true,
  });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.15;
  $("#viewport").append(renderer.domElement);
  renderer.domElement.setAttribute(
    "aria-label",
    "FR3 WebGL 三维视图，拖动空白旋转；使用参数按钮键盘选轴",
  );
  camera = new THREE.PerspectiveCamera(38, innerWidth / innerHeight, 0.01, 200);
  camera.up.set(0, 0, 1);
  controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = !matchMedia("(prefers-reduced-motion: reduce)")
    .matches;
  controls.minDistance = 0.5;
  controls.maxDistance = 5;
  resetCamera();
  try {
    const saved = JSON.parse(sessionStorage.getItem("RoboArm-camera"));
    if (saved) {
      camera.position.fromArray(saved.position);
      controls.target.fromArray(saved.target);
    }
  } catch {}
  resize();
  renderer.domElement.addEventListener("webglcontextlost", (e) => {
    e.preventDefault();
    error(Error("WebGL 上下文丢失，请重新加载"), "渲染");
  });
}
function resize() {
  if (!renderer) return;
  camera.aspect = innerWidth / innerHeight;
  if (innerWidth < 600 && innerHeight > innerWidth)
    camera.setViewOffset(
      innerWidth,
      innerHeight,
      0,
      innerHeight * 0.22,
      innerWidth,
      innerHeight,
    );
  else camera.clearViewOffset();
  camera.updateProjectionMatrix();
  renderer.setSize(innerWidth, innerHeight);
  clampPanels();
  if (narrow() && !$("#parameters").hidden && !$("#data-panel").hidden)
    showPanel("parameters", false);
}
function buildMeshGeometry(meshId) {
  const vertexStart = model.mesh_vertadr[meshId];
  const vertexCount = model.mesh_vertnum[meshId];
  const faceStart = model.mesh_faceadr[meshId];
  const faceCount = model.mesh_facenum[meshId];
  const positions = model.mesh_vert.slice(
    vertexStart * 3,
    (vertexStart + vertexCount) * 3,
  );
  const indices = model.mesh_face.slice(
    faceStart * 3,
    (faceStart + faceCount) * 3,
  );
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute(
    "position",
    new THREE.BufferAttribute(new Float32Array(positions), 3),
  );
  geometry.setIndex(new THREE.BufferAttribute(new Uint32Array(indices), 1));
  geometry.computeVertexNormals();
  return geometry;
}

function syncRenderParts() {
  mujoco.mjv_updateScene(
    model,
    data,
    optionDescription,
    perturbDescription,
    cameraDescription,
    mujoco.mjtCatBit.mjCAT_ALL.value,
    sceneDescription,
  );

  const visibleKeys = new Set();
  const geoms = sceneDescription.geoms;
  for (
    let sceneGeomId = 0;
    sceneGeomId < sceneDescription.ngeom;
    sceneGeomId += 1
  ) {
    const geom = geoms.get(sceneGeomId);
    if (!geom) continue;
    try {
      if (geom.type !== mujoco.mjtGeom.mjGEOM_MESH.value || geom.dataid < 0)
        continue;
      // MuJoCo encodes mesh data IDs as 2 * meshId, reserving the odd ID
      // for the collision hull. Visual scene geoms use the even IDs.
      const meshId = Math.floor(geom.dataid / 2);
      const key = `${geom.objid}:${meshId}`;
      visibleKeys.add(key);
      let part = renderParts.get(key);
      if (!part) {
        const geometry = buildMeshGeometry(meshId);
        const material = new THREE.MeshStandardMaterial({
          color: new THREE.Color().setRGB(
            geom.rgba[0],
            geom.rgba[1],
            geom.rgba[2],
            THREE.SRGBColorSpace,
          ),
          roughness: 0.68,
          metalness: 0.02,
          side: THREE.DoubleSide,
        });
        part = new THREE.Mesh(geometry, material);
        part.userData.body = Number(model.geom_bodyid[geom.objid]);
        part.castShadow = true;
        part.receiveShadow = true;
        part.matrixAutoUpdate = false;
        scene.add(part);
        renderParts.set(key, part);
      }
      const m = geom.mat;
      const p = geom.pos;
      part.matrix.set(
        m[0],
        m[1],
        m[2],
        p[0],
        m[3],
        m[4],
        m[5],
        p[1],
        m[6],
        m[7],
        m[8],
        p[2],
        0,
        0,
        0,
        1,
      );
      part.matrixWorldNeedsUpdate = true;
      part.material.emissive.setHex(
        selected >= 0 && part.userData.body === runtime.joints[selected].body
          ? 0x123355
          : 0,
      );
    } finally {
      geom.delete();
    }
  }
  geoms.delete();

  for (const [key, part] of renderParts) {
    if (!visibleKeys.has(key)) part.visible = false;
    else part.visible = true;
  }
}

function selectJoint(i) {
  selected = i;
  if (!pinned && i >= 0) chartJoint = i;
  $$(".joint-row").forEach((el, j) => {
    el.classList.toggle("active", j === i);
    el.querySelector("button").setAttribute("aria-pressed", String(i === j));
  });
  if (ready) {
    syncRenderParts();
    syncRing();
    updateReadouts();
  }
  hint(
    i < 0
      ? "点选连杆调关节，拖空白旋转视角"
      : `已选 J${i + 1} · 实际 ${(runtime.state().q[i] * deg).toFixed(2)}° / 目标 ${(runtime.target[i] * deg).toFixed(1)}° · 蓝环调目标，橙点为目标、灰点为限位`,
  );
}
function updateTarget(i, value, source) {
  if (!runtime.setTarget(i, value, source)) return false;
  const row = $(`#joint-row-${i}`);
  row.querySelector("[type=range]").value = value * deg;
  if (document.activeElement !== row.querySelector("[type=number]"))
    row.querySelector("[type=number]").value = (value * deg).toFixed(1);
  $("#target-feedback").textContent =
    `J${i + 1} 目标 ${(value * deg).toFixed(1)}° 已更新，${running ? "下一步生效" : "运行或单步后生效"}`;
  return true;
}
function createJointControls() {
  $("#joint-controls").replaceChildren(
    ...runtime.joints.map((j, i) => {
      const lo = Math.ceil(j.min * deg * 10) / 10,
        hi = Math.floor(j.max * deg * 10) / 10;
      const row = document.createElement("div");
      row.className = "joint-row";
      row.id = `joint-row-${i}`;
      row.innerHTML = `<button aria-label="选择 J${i + 1}" aria-pressed="false">J${i + 1}</button><input type="range" min="${lo}" max="${hi}" step="0.1" aria-label="J${i + 1} 目标滑块"><input type="number" min="${lo}" max="${hi}" step="0.1" aria-label="J${i + 1} 目标角度" title="合法范围 ${lo}° 至 ${hi}°"><output aria-live="off" aria-label="J${i + 1} 实际角度"></output>`;
      const slider = row.querySelector("[type=range]"),
        input = row.querySelector("[type=number]");
      slider.value = runtime.target[i] * deg;
      input.value = (runtime.target[i] * deg).toFixed(1);
      row.querySelector("button").onclick = () => selectJoint(i);
      slider.oninput = () => {
        selectJoint(i);
        updateTarget(i, Number(slider.value) * rad, "slider");
      };
      let cancelled = false,
        dirty = false;
      input.oninput = () => (dirty = true);
      const commit = () => {
        if (cancelled) {
          cancelled = false;
          dirty = false;
          return;
        }
        if (!dirty) return;
        dirty = false;
        if (
          input.value.trim() === "" ||
          !Number.isFinite(input.valueAsNumber) ||
          input.valueAsNumber < lo ||
          input.valueAsNumber > hi
        ) {
          input.setAttribute("aria-invalid", "true");
          $("#target-feedback").textContent =
            `J${i + 1} 输入无效，合法范围 ${lo}° 至 ${hi}°；已保留上个有效目标。`;
          input.value = (runtime.target[i] * deg).toFixed(1);
          return;
        }
        input.removeAttribute("aria-invalid");
        selectJoint(i);
        updateTarget(i, input.valueAsNumber * rad, "number");
      };
      input.onblur = commit;
      input.onkeydown = (e) => {
        if (e.key === "Enter") {
          input.blur();
        }
        if (e.key === "Escape") {
          cancelled = true;
          input.value = (runtime.target[i] * deg).toFixed(1);
          input.blur();
          e.stopPropagation();
        }
      };
      return row;
    }),
  );
}
function syncRing() {
  ring.visible = selected >= 0;
  if (selected < 0) return;
  const j = runtime.joints[selected];
  ring.position.fromArray(data.xanchor, j.id * 3);
  const a = new THREE.Vector3().fromArray(data.xaxis, j.id * 3).normalize();
  ring.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), a);
  const q = data.qpos[j.q];
  const t = runtime.target[selected] - q;
  targetMark.position.set(0.125 * Math.cos(t), 0.125 * Math.sin(t), 0);
  limitMarks.forEach((mark, k) => {
    const v = (k ? j.max : j.min) - q;
    mark.position.set(0.125 * Math.cos(v), 0.125 * Math.sin(v), 0);
  });
}
function updateReadouts() {
  if (!ready) return;
  const s = runtime.state();
  // Visual live values are intentionally not a live region; selection feedback stays current.
  if (
    selected >= 0 &&
    !gesture &&
    !fault &&
    /^(已选 J|J\d ·)/.test($("#hint").textContent)
  ) {
    hint(
      `J${selected + 1} · 实际 ${(s.q[selected] * deg).toFixed(2)}° / 目标 ${(s.target[selected] * deg).toFixed(1)}° · 蓝环调目标，灰点为限位`,
    );
  }
  $("#simulation-time").textContent = `${s.time.toFixed(3)} s`;
  $$(".joint-row output").forEach(
    (o, i) => (o.value = `${(s.q[i] * deg).toFixed(2)}°`),
  );
  $("#plot-title").textContent = `J${chartJoint + 1} · 角度响应`;
  $("#pin").textContent = pinned ? "取消固定" : `固定 J${chartJoint + 1}`;
  $("#pin").setAttribute("aria-pressed", String(pinned));
  $("#flange-value").textContent =
    s.xyz.map((x, i) => `${"XYZ"[i]} ${(x * 1000).toFixed(2)}`).join("　") +
    " mm";
  $("#record-info").textContent =
    `${runtime.rows.length} 步 · ${runtime.rows.length ? runtime.rows[0].command_time_s.toFixed(3) : "0.000"}–${s.time.toFixed(3)} s · ${runtime.truncated ? "已截断，仅保留最近 60 s" : "最多保留最近 60 s"}`;
  $("#export-previous").disabled = !runtime.archived;
  drawPlot();
}
function drawPlot() {
  const rows = runtime.rows,
    svg = $("#plot");
  if ($("#data-panel").hidden) return;
  const i = chartJoint,
    n = rows.length,
    t0 = n ? rows[0].command_time_s : 0,
    t1 = n ? rows.at(-1).time : 1,
    span = Math.max(0.002, t1 - t0);
  let low = Infinity,
    high = -Infinity;
  for (const r of rows) {
    low = Math.min(low, r.q[i] * deg, r.target[i] * deg);
    high = Math.max(high, r.q[i] * deg, r.target[i] * deg);
  }
  if (!n) {
    low = runtime.target[i] * deg - 1;
    high = low + 2;
  }
  const pad = Math.max(0.5, (high - low) * 0.15);
  low -= pad;
  high += pad;
  const x = (t) => 42 + ((t - t0) / span) * 247,
    y = (q) => 157 - ((q - low) / (high - low)) * 137;
  let html = "";
  for (let k = 0; k <= 4; k++) {
    let q = low + ((high - low) * k) / 4,
      t = t0 + (span * k) / 4;
    html += `<path d="M42 ${y(q)}H289" stroke="#e0e6ee"/><text x="37" y="${y(q) + 4}" text-anchor="end">${q.toFixed(1)}</text><text x="${x(t)}" y="177" text-anchor="middle">${t.toFixed(2)}</text>`;
  }
  html = `<g fill="#536278" font-size="10">${html}<text x="8" y="12">°</text><text x="293" y="193">s</text></g>`;
  const stride = Math.max(1, Math.floor(n / 600));
  let actual = "",
    target = "";
  for (let k = 0; k < n; k++) {
    const r = rows[k];
    if (k % stride === 0 || k === n - 1)
      actual += `${actual ? "L" : "M"}${x(r.time)},${y(r.q[i] * deg)}`;
    if (k === 0) target = `M${x(r.command_time_s)},${y(r.target[i] * deg)}`;
    else if (r.target[i] !== rows[k - 1].target[i])
      target += `H${x(r.command_time_s)}V${y(r.target[i] * deg)}`;
  }
  if (n) target += `H${x(rows.at(-1).time)}`;
  html += `<path d="${target}" fill="none" stroke="#bf5c13" stroke-width="2" stroke-dasharray="5 4"/><path d="${actual}" fill="none" stroke="#0066d6" stroke-width="2"/>`;
  if (n) {
    const r = rows[cursor < 0 ? n - 1 : Math.min(cursor, n - 1)];
    html += `<path d="M${x(r.time)} 20V157" stroke="#536278" stroke-dasharray="2 3"/><circle cx="${x(r.time)}" cy="${y(r.q[i] * deg)}" r="3" fill="#0066d6"/>`;
    $("#cursor-value").value =
      `J${i + 1} · 状态 ${r.time.toFixed(3)} s · 实际 ${(r.q[i] * deg).toFixed(3)}° · 目标 ${(r.target[i] * deg).toFixed(3)}°（指令 ${r.command_time_s.toFixed(3)} s）`;
  } else $("#cursor-value").value = "暂无步进记录";
  svg.innerHTML = html;
}
$("#plot").onpointermove = (e) => {
  if (!ready) return;
  const r = e.currentTarget.getBoundingClientRect();
  cursor = Math.round(
    Math.max(
      0,
      Math.min(1, (((e.clientX - r.left) / r.width) * 300 - 42) / 247),
    ) *
      (runtime.rows.length - 1),
  );
  drawPlot();
};
$("#plot").onpointerleave = () => {
  cursor = -1;
};
$("#plot").onkeydown = (e) => {
  if (["ArrowLeft", "ArrowRight", "Home", "End"].includes(e.key)) {
    e.preventDefault();
    const n = runtime.rows.length;
    cursor =
      e.key === "Home"
        ? 0
        : e.key === "End"
          ? n - 1
          : Math.max(
              0,
              Math.min(
                n - 1,
                (cursor < 0 ? n - 1 : cursor) +
                  (e.key === "ArrowLeft" ? -1 : 1),
              ),
            );
    drawPlot();
    hint($("#cursor-value").value);
  }
};
$("#pin").onclick = () => {
  pinned = !pinned;
  if (!pinned && selected >= 0) chartJoint = selected;
  $("#channel").value = pinned ? String(chartJoint) : "follow";
  updateReadouts();
};
for (let i = 0; i < 7; i++)
  $("#channel").add(new Option(`固定 J${i + 1}`, String(i)));
$("#channel").onchange = (e) => {
  pinned = e.target.value !== "follow";
  chartJoint = pinned ? Number(e.target.value) : selected >= 0 ? selected : 1;
  cursor = -1;
  updateReadouts();
};
$("#show-flange").onchange = (e) =>
  ($("#flange-value").hidden = !e.target.checked);
function step() {
  try {
    runtime.step();
  } catch (e) {
    error(e, "数值步进");
  }
}
function reset() {
  cancelGesture();
  setRunning(false);
  runtime.reset();
  fault = false;
  $("#error-panel").hidden = true;
  selected = -1;
  cursor = -1;
  createJointControls();
  selectJoint(-1);
  syncRenderParts();
  updateReadouts();
  setRunning(false);
}
$("#play-button").onclick = () => setRunning(!running);
$("#step-button").onclick = () => {
  if (ready && !running && !fault) {
    step();
    syncRenderParts();
    syncRing();
    updateReadouts();
  }
};
$("#reset-button").onclick = reset;
$("#retry").onclick = () => location.reload();
$("#recover").onclick = reset;
function download(name, content, type) {
  const url = URL.createObjectURL(new Blob([content], { type }));
  const a = document.createElement("a");
  a.href = url;
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}
function exportRun(r) {
  const name = `roboarm-run-${r.config.run_id}`;
  download(`${name}.csv`, r.csv, "text/csv");
  download(
    `${name}.json`,
    JSON.stringify(r.config, null, 2),
    "application/json",
  );
  hint(`已导出记录段 ${r.config.run_id} · ${r.config.retained_steps} 步`);
}
$("#export").disabled = true;
$("#export").onclick = () => {
  if (ready) exportRun(runtime.exportData());
};
$("#export-previous").onclick = () => exportRun(runtime.archived);
const catalog = [
  ["运动学", ["关节操控", "正运动学", "Jacobian 与奇异性", "IK 对比"]],
  ["零空间", ["固定末端调肘", "关节居中", "限位规避", "多任务优先级"]],
  ["动力学", ["正动力学", "RNEA 逆动力学", "重力补偿", "摩擦与外力"]],
  ["参数辨识", ["激励设计", "数据采集", "参数估计", "留出验证"]],
  ["阻抗控制", ["关节阻抗", "笛卡尔阻抗", "接触扰动"]],
  ["导纳控制", ["外力输入", "虚拟质量与阻尼", "接触与跟踪"]],
];
function topics(i) {
  $$("#topics button").forEach((b, j) =>
    b.setAttribute("aria-pressed", String(i === j)),
  );
  $("#experiments").replaceChildren(
    ...catalog[i][1].map((name, k) => {
      const extra =
        i === 2 && k === 2
          ? "gravity"
          : i === 4 && k === 0
            ? "joint-impedance"
            : null;
      const el = document.createElement(
        (i === 0 && k === 0) || extra ? "button" : "div",
      );
      el.innerHTML = `${name}<span>${i === 0 && k === 0 ? "✓ 当前" : "规划中"}</span>`;
      if (extra) {
        el.innerHTML = `${name}<span>可运行</span>`;
        el.onclick = async () => {
          setRunning(false);
          cancelGesture();
          if (runtime?.rows.length) {
            try {
              await saveLastRun(runtime.exportData());
            } catch (e) {
              hint("归档失败，请先导出当前段：" + e.message);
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
          location.href = "./fr3-model.html" + location.search + "#" + extra;
        };
      }
      if (i === 0 && k === 0) {
        el.setAttribute("aria-current", "true");
        el.onclick = () => menu(false);
      }
      return el;
    }),
  );
}
catalog.forEach(([name], i) => {
  const b = document.createElement("button");
  b.textContent = name;
  b.onclick = () => topics(i);
  $("#topics").append(b);
});
topics(0);
function menu(on) {
  $("#picker").hidden = !on;
  $("#choose").setAttribute("aria-expanded", String(on));
  if (on) {
    $("#view-menu").hidden = true;
    $("#view").setAttribute("aria-expanded", "false");
    $("#topics button").focus();
  } else $("#choose").focus();
}
$("#choose").onclick = () => menu($("#picker").hidden);
$("#close-picker").onclick = () => menu(false);
$("#view").onclick = () => {
  const on = $("#view-menu").hidden;
  $("#view-menu").hidden = !on;
  $("#view").setAttribute("aria-expanded", String(on));
  if (on) $("#camera-reset").focus();
};
// Closing an overlay consumes the whole pointer gesture, including scene picking.
let swallowedPointer = null;
document.addEventListener(
  "pointerdown",
  (e) => {
    if (!$("#picker").hidden && !e.target.closest("#picker,#choose")) {
      menu(false);
      swallowedPointer = e.pointerId;
      e.preventDefault();
      e.stopImmediatePropagation();
    } else if (
      !$("#view-menu").hidden &&
      !e.target.closest("#view-menu,#view")
    ) {
      $("#view-menu").hidden = true;
      $("#view").setAttribute("aria-expanded", "false");
      $("#view").focus();
      swallowedPointer = e.pointerId;
      e.preventDefault();
      e.stopImmediatePropagation();
    }
  },
  true,
);
document.addEventListener(
  "pointerup",
  (e) => {
    if (swallowedPointer === e.pointerId) {
      e.preventDefault();
      e.stopImmediatePropagation();
      swallowedPointer = null;
    }
  },
  true,
);
const panelTriggers = { parameters: "param", "data-panel": "signals" };
function showPanel(id, on) {
  if (on && narrow())
    for (const other of Object.keys(panelTriggers))
      if (other !== id) showPanel(other, false);
  const p = $("#" + id);
  p.hidden = !on;
  $("#" + panelTriggers[id]).setAttribute("aria-expanded", String(on));
  if (on) {
    p.style.zIndex = ++topZ;
    if (ready) updateReadouts();
  }
}
for (const [id, trigger] of Object.entries(panelTriggers)) {
  const p = $("#" + id),
    h = p.querySelector(".panel-head");
  $("#" + trigger).onclick = () => showPanel(id, p.hidden);
  p.querySelector(".close").onclick = () => {
    showPanel(id, false);
    $("#" + trigger).focus();
  };
  p.querySelector(".collapse").onclick = (e) => {
    const collapsed = p.classList.toggle("minimized");
    e.currentTarget.setAttribute("aria-expanded", String(!collapsed));
  };
  p.querySelector(".dock").onclick = () =>
    dock(p, id === "parameters" ? "right" : "left");
  p.onpointerdown = () => (p.style.zIndex = ++topZ);
  let drag = null;
  h.onpointerdown = (e) => {
    if (narrow() || e.target.closest("button")) return;
    const r = p.getBoundingClientRect();
    drag = { x: e.clientX, y: e.clientY, left: r.left, top: r.top };
    h.setPointerCapture(e.pointerId);
    e.preventDefault();
  };
  h.onpointermove = (e) => {
    if (!drag) return;
    movePanel(p, drag.left + e.clientX - drag.x, drag.top + e.clientY - drag.y);
  };
  h.onlostpointercapture = () => (drag = null);
  h.onpointerup = (e) => {
    if (h.hasPointerCapture(e.pointerId)) h.releasePointerCapture(e.pointerId);
    drag = null;
  };
  h.onkeydown = (e) => {
    if (e.target !== h) return;
    if (e.key === "Home") {
      dock(p, id === "parameters" ? "right" : "left");
      e.preventDefault();
    } else if (e.key.startsWith("Arrow")) {
      const r = p.getBoundingClientRect(),
        d = e.shiftKey ? 40 : 10;
      movePanel(
        p,
        r.left + (e.key === "ArrowRight" ? d : e.key === "ArrowLeft" ? -d : 0),
        r.top + (e.key === "ArrowDown" ? d : e.key === "ArrowUp" ? -d : 0),
      );
      e.preventDefault();
    }
  };
  new ResizeObserver(() => {
    if (!narrow()) {
      const r = p.getBoundingClientRect();
      if (r.width > innerWidth - 24) p.style.width = innerWidth - 24 + "px";
      if (r.bottom > innerHeight - 95) movePanel(p, r.left, r.top);
    }
  }).observe(p);
}
function movePanel(p, x, y) {
  if (narrow()) return;
  p.style.right = "auto";
  p.style.left =
    Math.max(8, Math.min(innerWidth - p.offsetWidth - 8, x)) + "px";
  p.style.top =
    Math.max(
      85,
      Math.min(
        innerHeight - Math.min(p.offsetHeight, innerHeight - 180) - 95,
        y,
      ),
    ) + "px";
}
function dock(p, side) {
  p.removeAttribute("style");
  p.style[side] = "30px";
  p.style.zIndex = ++topZ;
}
function clampPanels() {
  for (const p of $$(".panel")) {
    if (p.hidden) continue;
    if (narrow()) {
      p.style.left = "";
      p.style.top = "";
      p.style.right = "";
    } else {
      const r = p.getBoundingClientRect();
      movePanel(p, r.left, r.top);
    }
  }
}
$("#layout-reset").onclick = () => {
  $$(".panel").forEach((p) => p.removeAttribute("style"));
  hint("已恢复窗口位置和尺寸，物理状态与记录保留。");
};
$("#camera-reset").onclick = () => {
  resetCamera();
  hint("已重置视角，物理状态保留。");
};
$("#grid").onchange = (e) => (grid.visible = e.target.checked);
$("#base-axis").onchange = (e) => (baseAxis.visible = e.target.checked);
$("#flange-axis").onchange = (e) => (flangeAxis.visible = e.target.checked);
function focusMode(on) {
  zen = on;
  document.body.classList.toggle("focus-mode", on);
  $("#focus").setAttribute("aria-pressed", String(on));
  $("#focus").textContent = on ? "退出专注" : "专注";
  $("#picker").hidden = true;
  $("#choose").setAttribute("aria-expanded", "false");
  $("#view-menu").hidden = true;
  $("#view").setAttribute("aria-expanded", "false");
  $("#focus").focus();
}
$("#focus").onclick = () => focusMode(!zen);
document.addEventListener("keydown", (e) => {
  if (e.key !== "Escape") return;
  if (gesture) {
    cancelGesture();
    e.preventDefault();
    return;
  }
  if (e.target.matches("input,select,textarea")) return;
  if (zen) {
    focusMode(false);
    return;
  }
  if (!$("#picker").hidden) {
    menu(false);
    return;
  }
  if (!$("#view-menu").hidden) {
    $("#view-menu").hidden = true;
    $("#view").setAttribute("aria-expanded", "false");
    $("#view").focus();
    return;
  }
  const p = $$(".panel")
    .filter((p) => !p.hidden)
    .sort((a, b) => Number(b.style.zIndex) - Number(a.style.zIndex))[0];
  if (p) {
    showPanel(p.id, false);
    $("#" + panelTriggers[p.id]).focus();
  }
});
const raycaster = new THREE.Raycaster();
function ray(e) {
  const r = renderer.domElement.getBoundingClientRect();
  raycaster.setFromCamera(
    new THREE.Vector2(
      ((e.clientX - r.left) / r.width) * 2 - 1,
      (-(e.clientY - r.top) / r.height) * 2 + 1,
    ),
    camera,
  );
  return raycaster;
}
function ringVector(e, plane, center) {
  const rc = ray(e);
  if (Math.abs(rc.ray.direction.dot(plane.normal)) < 0.12) return null;
  const p = rc.ray.intersectPlane(plane, new THREE.Vector3());
  if (!p) return null;
  const v = p.sub(center);
  return v.length() < 0.025 ? null : v.normalize();
}
function cancelGesture() {
  if (!gesture) return;
  updateTarget(gesture.i, gesture.start, "ring-cancel");
  const id = gesture.pointer;
  gesture = null;
  if (renderer.domElement.hasPointerCapture(id))
    renderer.domElement.releasePointerCapture(id);
  controls.enabled = true;
  hint("已撤销轴环目标修改；已推进的物理状态保留。");
}
function sceneEvents() {
  const canvas = renderer.domElement;
  canvas.addEventListener(
    "pointerdown",
    (e) => {
      if (!ready || fault || e.button !== 0) return;
      scene.updateMatrixWorld(true);
      down = { x: e.clientX, y: e.clientY };
      const hits = ring.visible ? ray(e).intersectObject(ring) : [];
      if (hits.length) {
        const j = runtime.joints[selected],
          axis = new THREE.Vector3()
            .fromArray(data.xaxis, j.id * 3)
            .normalize(),
          center = ring.position.clone(),
          plane = new THREE.Plane().setFromNormalAndCoplanarPoint(axis, center),
          v = ringVector(e, plane, center);
        if (!v) {
          down = null;
          controls.enabled = false;
          hint("轴环接近侧视或中心，请换视角或使用参数滑块。");
          e.stopImmediatePropagation();
          canvas.setPointerCapture(e.pointerId);
          return;
        }
        gesture = {
          i: selected,
          start: runtime.target[selected],
          value: runtime.target[selected],
          axis,
          center,
          plane,
          last: v,
          pointer: e.pointerId,
        };
        controls.enabled = false;
        canvas.setPointerCapture(e.pointerId);
        e.preventDefault();
        e.stopImmediatePropagation();
      }
    },
    true,
  );
  canvas.addEventListener(
    "pointermove",
    (e) => {
      if (!gesture) return;
      const g = gesture,
        v = ringVector(e, g.plane, g.center);
      if (v) {
        const angle = Math.atan2(
          g.axis.dot(new THREE.Vector3().crossVectors(g.last, v)),
          g.last.dot(v),
        );
        const j = runtime.joints[g.i];
        g.value = Math.max(j.min, Math.min(j.max, g.value + angle));
        g.last = v;
        updateTarget(g.i, g.value, "ring");
        hint(
          `J${g.i + 1} 目标 ${(g.value * deg).toFixed(1)}° · 限位 ${(j.min * deg).toFixed(1)}° 至 ${(j.max * deg).toFixed(1)}°`,
        );
      } else hint("轴环投影退化，保持最后目标。请换视角或用滑块。");
      e.stopImmediatePropagation();
    },
    true,
  );
  canvas.addEventListener(
    "pointerup",
    (e) => {
      if (gesture) {
        gesture = null;
        hint(`已选 J${selected + 1}`);
        controls.enabled = true;
        if (canvas.hasPointerCapture(e.pointerId))
          canvas.releasePointerCapture(e.pointerId);
        down = null;
        e.stopImmediatePropagation();
        return;
      }
      controls.enabled = true;
      if (!ready || !down) return;
      const d = down;
      down = null;
      if (Math.hypot(e.clientX - d.x, e.clientY - d.y) > 4) return;
      scene.updateMatrixWorld(true);
      const hit = ray(e).intersectObjects(
        [...renderParts.values()].filter((p) => p.visible),
      )[0];
      selectJoint(
        hit
          ? runtime.joints.findIndex((j) => j.body === hit.object.userData.body)
          : -1,
      );
    },
    true,
  );
  canvas.addEventListener("pointercancel", () => {
    cancelGesture();
    down = null;
    controls.enabled = true;
  });
  canvas.addEventListener("lostpointercapture", () => {
    if (gesture) cancelGesture();
    controls.enabled = true;
  });
}
window.addEventListener("blur", () => {
  cancelGesture();
  down = null;
  if (controls) controls.enabled = true;
  setRunning(false);
});
document.addEventListener("visibilitychange", () => {
  if (document.hidden) {
    cancelGesture();
    down = null;
    setRunning(false);
    hint("页面切入后台，已自动暂停。返回后请手动运行。");
  }
});
window.addEventListener("resize", resize);
let lastUI = 0;
function animate(t) {
  requestAnimationFrame(animate);
  if (!ready) return;
  const dt = lastFrame ? Math.min((t - lastFrame) / 1000, 0.05) : 0;
  lastFrame = t;
  if (running) {
    accumulator += dt;
    while (accumulator >= runtime.dt && running) {
      step();
      accumulator -= runtime.dt;
    }
  }
  if (!fault) {
    syncRenderParts();
    syncRing();
    flangeAxis.position.fromArray(data.site_xpos, runtime.site * 3);
    const m = data.site_xmat.slice(runtime.site * 9, runtime.site * 9 + 9);
    flangeAxis.quaternion.setFromRotationMatrix(
      new THREE.Matrix4().set(
        m[0],
        m[1],
        m[2],
        0,
        m[3],
        m[4],
        m[5],
        0,
        m[6],
        m[7],
        m[8],
        0,
        0,
        0,
        0,
        1,
      ),
    );
  }
  controls.update();
  renderer.render(scene, camera);
  if (t - lastUI > 80) {
    updateReadouts();
    lastUI = t;
  }
}
async function initialize() {
  let stage = "WebGL 初始化";
  try {
    createRenderer();
    stage = "XML 模型加载";
    hint("正在加载 fr3-browser.xml…");
    const asset = (p) =>
      new URL(`${import.meta.env.BASE_URL}${p}`, document.baseURI);
    const res = await fetch(asset("fr3-browser.xml"));
    if (!res.ok) throw Error(`fr3-browser.xml HTTP ${res.status}`);
    const xml = await res.text();
    stage = "MuJoCo WASM 初始化";
    mujoco = await loadMujoco();
    stage = "网格资源加载";
    const vfs = new mujoco.MjVFS();
    try {
      await Promise.all(
        [...xml.matchAll(/<mesh\b[^>]*\bfile="([^"]+)"/g)].map(
          async ([, file]) => {
            const r = await fetch(asset("assets/" + file));
            if (!r.ok) throw Error(`${file} HTTP ${r.status}`);
            vfs.addBuffer(
              "assets/" + file,
              new Uint8Array(await r.arrayBuffer()),
            );
          },
        ),
      );
      model = mujoco.MjModel.from_xml_string(xml, vfs);
    } finally {
      vfs.delete();
    }
    stage = "物理模型初始化";
    if (model.njnt !== 7 || model.nu !== 7) throw Error("需要七轴七执行器模型");
    runtime = new JointRuntime(mujoco, model);
    try {
      runtime.archived = await loadLastRun();
    } catch {}
    data = runtime.data;
    sceneDescription = new mujoco.MjvScene(model, 1000);
    cameraDescription = new mujoco.MjvCamera();
    optionDescription = new mujoco.MjvOption();
    perturbDescription = new mujoco.MjvPerturb();
    mujoco.mjv_defaultCamera(cameraDescription);
    mujoco.mjv_defaultOption(optionDescription);
    mujoco.mjv_defaultPerturb(perturbDescription);
    createJointControls();
    ready = true;
    syncRenderParts();
    sceneEvents();
    setRunning(false);
    $("#play-button").disabled = false;
    $("#reset-button").disabled = false;
    $("#export").disabled = false;
    updateReadouts();
    hint("点选连杆调关节，拖空白旋转视角");
    requestAnimationFrame(animate);
    // Opt-in diagnostics exposes the same production runtime for strict tick acceptance.
    if (new URLSearchParams(location.search).has("test"))
      window.__P0 = {
        state: () => runtime.state(),
        step: (n) => {
          setRunning(false);
          for (let k = 0; k < n && !fault; k++) step();
          syncRenderParts();
          syncRing();
          updateReadouts();
          return runtime.state();
        },
        target: (i, d) => updateTarget(i, d * rad, "test"),
        select: selectJoint,
        reset,
        export: () => runtime.exportData(),
        runtime,
        render: () => ({
          meshes: renderParts.size,
          calls: renderer.info.render.calls,
          triangles: renderer.info.render.triangles,
          camera: camera.position.toArray(),
          look: controls.target.toArray(),
        }),
        project: () => {
          scene.updateMatrixWorld(true);
          camera.updateMatrixWorld(true);
          // Probe actual surface vertices too: a mesh origin can be inside an occluding link.
          return [...renderParts.values()].flatMap((p) => {
            const positions = p.geometry.getAttribute("position");
            const points = [
              new THREE.Vector3().setFromMatrixPosition(p.matrixWorld),
            ];
            for (
              let k = 0;
              k < positions.count;
              k += Math.max(1, Math.floor(positions.count / 12))
            )
              points.push(
                new THREE.Vector3()
                  .fromBufferAttribute(positions, k)
                  .applyMatrix4(p.matrixWorld),
              );
            return points.map((c) => {
              c.project(camera);
              return {
                body: p.userData.body,
                x: ((c.x + 1) * innerWidth) / 2,
                y: ((1 - c.y) * innerHeight) / 2,
              };
            });
          });
        },
        ring: () => {
          scene.updateMatrixWorld(true);
          return Array.from({ length: 24 }, (_, k) => {
            const p = new THREE.Vector3(
              0.125 * Math.cos((k * Math.PI) / 12),
              0.125 * Math.sin((k * Math.PI) / 12),
              0,
            )
              .applyMatrix4(ring.matrixWorld)
              .project(camera);
            return {
              x: ((p.x + 1) * innerWidth) / 2,
              y: ((1 - p.y) * innerHeight) / 2,
            };
          });
        },
      };
  } catch (e) {
    console.error(e);
    error(e, stage);
  }
}
initialize();
