import loadMujoco from '@mujoco/mujoco';
import katex from 'katex';
import 'katex/dist/katex.min.css';
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import baseParameterMap from '../../experiments/fr3-base-parameter-map.json' with { type: 'json' };
import {
  FR3_FOURIER_BASE_FREQUENCY_RAD_PER_SEC,
  fr3FourierReferenceAt,
} from '../../experiments/fr3-fourier-excitation.mjs';
import { computeFr3Regressor, extractFr3ParameterVector } from '../../experiments/fr3-rnea-regressor.mjs';

const duration = 20;
const timeStep = 0.002;
const sampleFrequencyHz = 500;
const jointNames = Array.from({ length: 7 }, (_, index) => `fr3_joint${index + 1}`);
const colors = ['#55765d', '#cb795c', '#647b98', '#a58a50', '#826c98', '#5f9290', '#a36d72'];
const home = [0, 0, 0, -1.57079, 0, 1.57079, -0.7853];

const viewport = document.querySelector('#excitation-viewport');
const status = document.querySelector('#excitation-status');
const errorPanel = document.querySelector('#excitation-error');
const playButton = document.querySelector('#excitation-play');
const resetButton = document.querySelector('#excitation-reset');
const speedButtons = [...document.querySelectorAll('.speed-button')];
const timeOutput = document.querySelector('#excitation-time');
const scrubber = document.querySelector('#excitation-scrubber');
const maxTorqueOutput = document.querySelector('#excitation-max-torque');
const jointSelect = document.querySelector('#excitation-joint');
const chart = document.querySelector('#excitation-chart');
const chartContext = chart.getContext('2d');
const identificationStatus = document.querySelector('#identification-status');
const identificationRank = document.querySelector('#identification-rank');
const identificationTrainingRms = document.querySelector('#identification-training-rms');
const identificationValidationRms = document.querySelector('#identification-validation-rms');
const identificationParameterCount = document.querySelector('#identification-parameter-count');
const identificationParameters = document.querySelector('#identification-parameters');

let mujoco;
let model;
let data;
let sceneDescription;
let cameraDescription;
let optionDescription;
let perturbDescription;
let renderer;
let camera;
let controls;
let renderParts = new Map();
let jointAddresses = [];
let dofAddresses = [];
let actuatorAddresses = [];
let endEffectorSiteId = -1;
let endEffectorTrace = null;
let endEffectorTracePositions = null;
let endEffectorTraceAttribute = null;
let endEffectorTracePointCount = 0;
let playing = false;
let speedMultiplier = 1;
let previousFrame = 0;
let accumulator = 0;
let records = [];
let identificationFinished = false;
let identificationLabelsSent = false;
const identificationWorker = new Worker(new URL('./fr3-identification-worker.js', import.meta.url), { type: 'module' });

function setIdentificationStatus(message, state = 'running') {
  identificationStatus.textContent = message;
  identificationStatus.dataset.state = state;
}

function renderIdentificationResult(result) {
  identificationRank.textContent = `${result.rank} / ${result.standardParameterCount}`;
  identificationTrainingRms.textContent = `${result.trainingRmsNm.toExponential(2)} N·m`;
  identificationValidationRms.textContent = result.validationRmsNm === null
    ? '等待后 6 秒'
    : `${result.validationRmsNm.toExponential(2)} N·m`;
  identificationParameterCount.textContent = `${result.parameters.length} 项`;
  identificationParameters.replaceChildren(...result.parameters.map((parameter, index) => {
    const row = document.createElement('tr');
    const indexCell = document.createElement('td');
    indexCell.textContent = `β${index + 1}`;
    const formulaCell = document.createElement('td');
    const formula = baseParameterMap.baseParameters[index].terms.map(({ standardColumn, coefficient }) => {
      const label = result.standardLabels[standardColumn];
      const linkIndex = Number(label.bodyName.match(/\d+$/)?.[0] ?? 0);
      const symbols = {
        m: `m_{${linkIndex}}`, hx: `h_{x${linkIndex}}`, hy: `h_{y${linkIndex}}`, hz: `h_{z${linkIndex}}`,
        Ixx: `I_{xx,${linkIndex}}`, Iyy: `I_{yy,${linkIndex}}`, Izz: `I_{zz,${linkIndex}}`,
        Ixy: `I_{xy,${linkIndex}}`, Ixz: `I_{xz,${linkIndex}}`, Iyz: `I_{yz,${linkIndex}}`,
        armature: `I_{a${linkIndex}}`, viscous: `F_{v${linkIndex}}`, coulomb: `F_{c${linkIndex}}`,
      };
      const sign = coefficient < 0 ? '-' : '+';
      const magnitude = Math.abs(coefficient);
      const multiplier = Math.abs(magnitude - 1) < 1e-12 ? '' : `${magnitude.toPrecision(5)}\\,`;
      return `${sign} ${multiplier}${symbols[label.parameter] ?? label.parameter}`;
    }).join(' ');
    katex.render(formula.replace(/^\+\s*/, ''), formulaCell, { throwOnError: false });
    const referenceCell = document.createElement('td');
    referenceCell.textContent = parameter.modelReferenceValue.toPrecision(6);
    const valueCell = document.createElement('td');
    valueCell.textContent = parameter.value.toPrecision(6);
    row.append(indexCell, formulaCell, referenceCell, valueCell);
    return row;
  }));
  const state = result.type === 'complete' ? 'ready' : 'running';
  setIdentificationStatus(
    result.type === 'complete'
      ? `离线拟合完成 · 独立验证 ${result.validationSampleCount} 条`
      : `数据采集中 · 仿真 ${result.throughTimeSeconds.toFixed(1)} s`,
    state,
  );
}

identificationWorker.addEventListener('message', (event) => {
  if (event.data.type === 'estimate' || event.data.type === 'complete') {
    renderIdentificationResult(event.data);
  } else if (event.data.type === 'error') {
    setIdentificationStatus(`辨识计算失败 · ${event.data.message}`, 'error');
  } else if (event.data.type === 'reset') {
    setIdentificationStatus('等待激励数据', '');
  }
});

function collectIdentificationSample() {
  if (identificationFinished) return;
  const sampleIndex = Math.round(data.time / timeStep);
  // Keep the plant and plots at 500 Hz while reducing regression workload to
  // 100 Hz. Fit once, after the trajectory has finished.
  if (sampleIndex % 5 !== 0) return;
  const { matrix, labels } = computeFr3Regressor(model, data);
  if (!identificationLabelsSent) {
    identificationWorker.postMessage({ type: 'labels', labels });
    identificationWorker.postMessage({ type: 'standard-reference', parameters: extractFr3ParameterVector(model) });
    identificationLabelsSent = true;
  }
  for (let joint = 0; joint < jointNames.length; joint += 1) {
    const dof = dofAddresses[joint];
    identificationWorker.postMessage({
      type: 'sample',
      sampleIndex,
      timeSeconds: data.time,
      velocity: data.qvel[dof],
      regressor: matrix[joint],
      torque: data.qfrc_actuator[dof],
    });
  }
}

function finishOfflineIdentification() {
  if (data.time >= duration && !identificationFinished) {
    identificationFinished = true;
    identificationWorker.postMessage({ type: 'finish', throughTimeSeconds: duration });
  }
}

const scene = new THREE.Scene();
scene.background = new THREE.Color('#11171b');
scene.add(new THREE.HemisphereLight(0xe5f0fa, 0x33383b, 2.2));
const keyLight = new THREE.DirectionalLight(0xffffff, 3);
keyLight.position.set(3.5, -4, 6);
scene.add(keyLight);
const fillLight = new THREE.DirectionalLight(0x9fc5e8, 1.3);
fillLight.position.set(-4, 2, 3);
scene.add(fillLight);
const grid = new THREE.GridHelper(2, 20, 0x52616a, 0x283239);
grid.rotation.x = Math.PI / 2;
grid.position.z = -0.015;
scene.add(grid);

function setStatus(message, state) {
  status.textContent = message;
  status.className = `status status-${state}`;
}

function createRenderer() {
  renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setSize(viewport.clientWidth, viewport.clientHeight, false);
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.15;
  renderer.shadowMap.enabled = false;
  camera = new THREE.PerspectiveCamera(38, viewport.clientWidth / viewport.clientHeight, 0.01, 20);
  camera.up.set(0, 0, 1);
  camera.position.set(2.2, -2.5, 1.85);
  camera.lookAt(0, 0, 0.45);
  controls = new OrbitControls(camera, renderer.domElement);
  controls.target.set(0, 0, 0.42);
  controls.enableDamping = true;
  controls.dampingFactor = 0.075;
  controls.update();
  renderer.domElement.setAttribute('aria-label', 'FR3 激励轨迹 WebGL 仿真视图');
  viewport.replaceChildren(renderer.domElement);
}

function appendEndEffectorTracePoint() {
  if (!endEffectorTrace || endEffectorSiteId < 0) return;
  const sourceOffset = endEffectorSiteId * 3;
  const targetOffset = endEffectorTracePointCount * 3;
  endEffectorTracePositions[targetOffset] = data.site_xpos[sourceOffset];
  endEffectorTracePositions[targetOffset + 1] = data.site_xpos[sourceOffset + 1];
  endEffectorTracePositions[targetOffset + 2] = data.site_xpos[sourceOffset + 2];
  endEffectorTracePointCount += 1;
  endEffectorTraceAttribute.needsUpdate = true;
  endEffectorTrace.geometry.setDrawRange(0, endEffectorTracePointCount);
}

function initializeEndEffectorTrace() {
  endEffectorSiteId = model.site('attachment_site').id;
  const capacity = Math.ceil(duration / timeStep) + 1;
  endEffectorTracePositions = new Float32Array(capacity * 3);
  const geometry = new THREE.BufferGeometry();
  endEffectorTraceAttribute = new THREE.BufferAttribute(endEffectorTracePositions, 3);
  endEffectorTraceAttribute.setUsage(THREE.DynamicDrawUsage);
  geometry.setAttribute('position', endEffectorTraceAttribute);
  geometry.setDrawRange(0, 0);
  endEffectorTrace = new THREE.Line(geometry, new THREE.LineBasicMaterial({
    color: '#f7f7f0',
    transparent: true,
    opacity: 0.96,
    depthTest: false,
    depthWrite: false,
  }));
  endEffectorTrace.frustumCulled = false;
  endEffectorTrace.renderOrder = 10;
  scene.add(endEffectorTrace);
}

function buildMeshGeometry(meshId) {
  const vertexStart = model.mesh_vertadr[meshId];
  const vertexCount = model.mesh_vertnum[meshId];
  const faceStart = model.mesh_faceadr[meshId];
  const faceCount = model.mesh_facenum[meshId];
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(
    new Float32Array(model.mesh_vert.slice(vertexStart * 3, (vertexStart + vertexCount) * 3)), 3,
  ));
  geometry.setIndex(new THREE.BufferAttribute(
    new Uint32Array(model.mesh_face.slice(faceStart * 3, (faceStart + faceCount) * 3)), 1,
  ));
  geometry.computeVertexNormals();
  return geometry;
}

function syncRenderParts() {
  mujoco.mjv_updateScene(
    model, data, optionDescription, perturbDescription, cameraDescription,
    mujoco.mjtCatBit.mjCAT_ALL.value, sceneDescription,
  );
  const visibleKeys = new Set();
  const geoms = sceneDescription.geoms;
  for (let sceneGeomId = 0; sceneGeomId < sceneDescription.ngeom; sceneGeomId += 1) {
    const geom = geoms.get(sceneGeomId);
    if (!geom) continue;
    try {
      if (geom.type !== mujoco.mjtGeom.mjGEOM_MESH.value || geom.dataid < 0) continue;
      const meshId = Math.floor(geom.dataid / 2);
      const key = `${geom.objid}:${meshId}`;
      visibleKeys.add(key);
      let part = renderParts.get(key);
      if (!part) {
        part = new THREE.Mesh(buildMeshGeometry(meshId), new THREE.MeshStandardMaterial({
          color: new THREE.Color(geom.rgba[0], geom.rgba[1], geom.rgba[2]),
          roughness: 0.68,
          metalness: 0.02,
          side: THREE.DoubleSide,
        }));
        part.matrixAutoUpdate = false;
        scene.add(part);
        renderParts.set(key, part);
      }
      const m = geom.mat;
      const p = geom.pos;
      part.matrix.set(
        m[0], m[1], m[2], p[0], m[3], m[4], m[5], p[1],
        m[6], m[7], m[8], p[2], 0, 0, 0, 1,
      );
      part.matrixWorldNeedsUpdate = true;
      part.visible = true;
    } finally {
      geom.delete();
    }
  }
  geoms.delete();
  for (const [key, part] of renderParts) {
    if (!visibleKeys.has(key)) part.visible = false;
  }
}

function recordState() {
  const reference = fr3FourierReferenceAt(Math.min(data.time, duration), home);
  const q = jointAddresses.map((address) => data.qpos[address]);
  const qd = dofAddresses.map((address) => data.qvel[address]);
  const qdd = dofAddresses.map((address) => data.qacc[address]);
  const torque = actuatorAddresses.map((address) => data.actuator_force[address]);
  records.push({ time: data.time, reference: Array.from(reference.q), referenceVelocity: Array.from(reference.qd), referenceAcceleration: Array.from(reference.qdd), q, qd, qdd, torque });
}

function drawChart() {
  const width = chart.width;
  const height = chart.height;
  chartContext.clearRect(0, 0, width, height);
  chartContext.fillStyle = '#fafaf6';
  chartContext.fillRect(0, 0, width, height);
  const joint = Number(jointSelect.value);
  const panelWidth = (width - 68 - 22 - 40) / 2;
  const panelHeight = (height - 32 - 42 - 46) / 2;
  const panels = [
    { x: 68, y: 32, title: `位置 · J${joint + 1} [rad]`, series: [['reference', '#647b98', '参考'], ['q', '#c7785c', '实际']] },
    { x: 68 + panelWidth + 40, y: 32, title: `速度 · J${joint + 1} [rad/s]`, series: [['referenceVelocity', '#647b98', '参考'], ['qd', '#c7785c', '实际']] },
    { x: 68, y: 32 + panelHeight + 46, title: `加速度 · J${joint + 1} [rad/s²]`, series: [['referenceAcceleration', '#647b98', '参考'], ['qdd', '#c7785c', '实际']] },
    { x: 68 + panelWidth + 40, y: 32 + panelHeight + 46, title: `执行器力矩 · J${joint + 1} [N·m]`, series: [['torque', '#55765d', 'τ actuator']] },
  ];
  const valueAt = (record, key) => {
    if (key === 'reference') return record.reference[joint];
    if (key === 'referenceVelocity') return record.referenceVelocity[joint];
    if (key === 'referenceAcceleration') return record.referenceAcceleration[joint];
    if (key === 'q') return record.q[joint];
    if (key === 'qd') return record.qd[joint];
    if (key === 'qdd') return record.qdd[joint];
    return record.torque[joint];
  };
  chartContext.font = '14px sans-serif';
  chartContext.textBaseline = 'middle';
  for (const panel of panels) {
    const x1 = panel.x + panelWidth;
    const plotLeft = panel.x + 52;
    const plotRight = x1 - 10;
    const plotTop = panel.y + 34;
    const plotBottom = panel.y + panelHeight - 30;
    let lower = Infinity;
    let upper = -Infinity;
    for (const record of records) {
      for (const [key] of panel.series) {
        const value = valueAt(record, key);
        lower = Math.min(lower, value);
        upper = Math.max(upper, value);
      }
    }
    const span = Math.max(upper - lower, panel.series[0][0] === 'torque' ? 0.5 : 0.08);
    const padding = span * 0.1;
    lower -= padding;
    upper += padding;
    if (panel.series[0][0] === 'torque') {
      const torqueLimit = [87, 87, 87, 87, 12, 12, 12][joint];
      lower = Math.max(lower, -torqueLimit * 1.08);
      upper = Math.min(upper, torqueLimit * 1.08);
    }
    const xAt = (time) => plotLeft + (plotRight - plotLeft) * time / duration;
    const yAt = (value) => plotTop + (plotBottom - plotTop) * (upper - value) / (upper - lower);
    chartContext.fillStyle = '#4e594d';
    chartContext.textAlign = 'left';
    chartContext.fillText(panel.title, panel.x, panel.y + 12);
    for (let tick = 0; tick <= 3; tick += 1) {
      const value = upper - (upper - lower) * tick / 3;
      const y = yAt(value);
      chartContext.strokeStyle = tick === 2 ? '#bdc3b9' : '#e3e6de';
      chartContext.lineWidth = 1;
      chartContext.beginPath(); chartContext.moveTo(plotLeft, y); chartContext.lineTo(plotRight, y); chartContext.stroke();
      chartContext.fillStyle = '#777d72';
      chartContext.textAlign = 'right';
      chartContext.fillText(value.toFixed(2), plotLeft - 8, y);
    }
    for (const tick of [0, 10, 20]) {
      const x = xAt(tick);
      chartContext.strokeStyle = '#e3e6de';
      chartContext.beginPath(); chartContext.moveTo(x, plotTop); chartContext.lineTo(x, plotBottom); chartContext.stroke();
      chartContext.fillStyle = '#777d72'; chartContext.textAlign = 'center';
      chartContext.fillText(String(tick), x, plotBottom + 15);
    }
    chartContext.strokeStyle = '#aeb4a9';
    chartContext.strokeRect(plotLeft, plotTop, plotRight - plotLeft, plotBottom - plotTop);
    for (const [key, color, label] of panel.series) {
      chartContext.strokeStyle = color;
      chartContext.lineWidth = 2;
      chartContext.beginPath();
      const maxBuckets = Math.max(80, Math.floor(plotRight - plotLeft));
      const buckets = new Map();
      records.forEach((record, index) => {
        const bucketId = Math.min(maxBuckets - 1, Math.floor(record.time / duration * maxBuckets));
        const value = valueAt(record, key);
        let bucket = buckets.get(bucketId);
        if (!bucket) {
          bucket = { min: { index, value }, max: { index, value } };
          buckets.set(bucketId, bucket);
        } else {
          if (value < bucket.min.value) bucket.min = { index, value };
          if (value > bucket.max.value) bucket.max = { index, value };
        }
      });
      let firstPoint = true;
      for (const [bucketId, bucket] of buckets) {
        const points = bucket.min.index === bucket.max.index
          ? [bucket.min]
          : [bucket.min, bucket.max].sort((a, b) => a.index - b.index);
        const x = plotLeft + (plotRight - plotLeft) * (bucketId + 0.5) / maxBuckets;
        for (const point of points) {
          const y = yAt(point.value);
          if (firstPoint) { chartContext.moveTo(x, y); firstPoint = false; }
          else chartContext.lineTo(x, y);
        }
      }
      chartContext.stroke();
      const legendX = x1 - panel.series.length * 94 + panel.series.indexOf(panel.series.find((line) => line[0] === key)) * 94;
      chartContext.strokeStyle = color;
      chartContext.setLineDash(key.startsWith('reference') ? [5, 4] : []);
      chartContext.beginPath(); chartContext.moveTo(legendX, panel.y + 12); chartContext.lineTo(legendX + 16, panel.y + 12); chartContext.stroke();
      chartContext.setLineDash([]);
      chartContext.fillStyle = '#646b60'; chartContext.textAlign = 'left'; chartContext.fillText(label, legendX + 22, panel.y + 12);
    }
  }
}

function updateReadouts() {
  const time = Math.min(data.time, duration);
  const torques = actuatorAddresses.map((address) => data.actuator_force[address]);
  timeOutput.textContent = `${time.toFixed(2)} / ${duration.toFixed(2)} s`;
  scrubber.value = String(time);
  maxTorqueOutput.textContent = `${Math.max(...torques.map(Math.abs)).toFixed(2)} N·m`;
}

function resetEpisode() {
  accumulator = 0;
  mujoco.mj_resetDataKeyframe(model, data, model.key('home').id);
  actuatorAddresses.forEach((address, index) => { data.ctrl[address] = home[index]; });
  mujoco.mj_forward(model, data);
  endEffectorTracePointCount = 0;
  endEffectorTrace?.geometry.setDrawRange(0, 0);
  appendEndEffectorTracePoint();
  records = [];
  recordState();
  updateReadouts();
  drawChart();
  syncRenderParts();
}

function updatePlayButton() {
  playButton.textContent = playing ? '暂停' : '继续';
  playButton.setAttribute('aria-label', playing ? '暂停仿真' : '继续仿真');
}

function resetSimulation() {
  playing = false;
  identificationFinished = false;
  identificationLabelsSent = false;
  identificationWorker.postMessage({ type: 'reset' });
  identificationRank.textContent = '等待拟合';
  identificationTrainingRms.textContent = '— N·m';
  identificationValidationRms.textContent = '等待后 6 秒';
  identificationParameterCount.textContent = '0 项';
  identificationParameters.innerHTML = '<tr><td colspan="4">激励结束后显示离线拟合结果</td></tr>';
  resetEpisode();
  updatePlayButton();
  setStatus('已复位 · 按继续启动循环', 'ready');
}

function advance(deltaSeconds) {
  if (playing) {
    accumulator += Math.min(deltaSeconds, 0.05) * speedMultiplier;
    while (accumulator >= timeStep && data.time < duration) {
      const reference = fr3FourierReferenceAt(data.time, home);
      actuatorAddresses.forEach((address, index) => { data.ctrl[address] = reference.q[index]; });
      mujoco.mj_step(model, data);
      accumulator -= timeStep;
      // mj_step advances the state while leaving derived fields at the pre-step
      // state. Recompute at the advanced timestamp so q, qd, and actuator force
      // in this sample all describe the same simulation time.
      const sampleReference = fr3FourierReferenceAt(data.time, home);
      actuatorAddresses.forEach((address, index) => { data.ctrl[address] = sampleReference.q[index]; });
      mujoco.mj_forward(model, data);
      appendEndEffectorTracePoint();
      // MuJoCo advances at 2 ms per step, so recording each step gives 500 Hz.
      recordState();
      collectIdentificationSample();
    }
    finishOfflineIdentification();
    if (data.time >= duration) {
      resetEpisode();
      setStatus('循环执行傅里叶激励', 'running');
    }
  }
  syncRenderParts();
  controls.update();
  renderer.render(scene, camera);
  updateReadouts();
  drawChart();
}

function animate(timestamp) {
  requestAnimationFrame(animate);
  if (!previousFrame) previousFrame = timestamp;
  const deltaSeconds = (timestamp - previousFrame) / 1000;
  previousFrame = timestamp;
  advance(deltaSeconds);
}

function resize() {
  if (!renderer || !camera || viewport.clientWidth === 0 || viewport.clientHeight === 0) return;
  camera.aspect = viewport.clientWidth / viewport.clientHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(viewport.clientWidth, viewport.clientHeight, false);
}

async function loadModel() {
  createRenderer();
  const assetUrl = (assetPath) => new URL(`${import.meta.env.BASE_URL}${assetPath}`, document.baseURI);
  const response = await fetch(assetUrl('fr3-browser.xml'));
  if (!response.ok) throw new Error(`模型读取失败（HTTP ${response.status}）`);
  const xml = await response.text();
  mujoco = await loadMujoco();
  const vfs = new mujoco.MjVFS();
  const meshFiles = [...xml.matchAll(/<mesh\b[^>]*\bfile="([^"]+)"/g)].map((match) => match[1]);
  try {
    await Promise.all(meshFiles.map(async (file) => {
      const meshResponse = await fetch(assetUrl(`assets/${file}`));
      if (!meshResponse.ok) throw new Error(`网格资源读取失败 ${file}（HTTP ${meshResponse.status}）`);
      vfs.addBuffer(`assets/${file}`, new Uint8Array(await meshResponse.arrayBuffer()));
    }));
    model = mujoco.MjModel.from_xml_string(xml, vfs);
  } finally {
    vfs.delete();
  }
  data = new mujoco.MjData(model);
  if (Math.abs(model.opt.timestep - timeStep) > 1e-12) {
    throw new Error(`500 Hz 采样要求仿真步长为 2 ms，当前模型步长为 ${(model.opt.timestep * 1000).toFixed(3)} ms`);
  }
  if (model.njnt !== 7 || model.nu !== 7 || model.nq !== 7 || model.nv !== 7) {
    throw new Error(`FR3 模型维度异常：njnt=${model.njnt}, nu=${model.nu}, nq=${model.nq}, nv=${model.nv}`);
  }
  jointAddresses = jointNames.map((name) => model.jnt(name).qposadr);
  dofAddresses = jointNames.map((name) => model.jnt(name).dofadr);
  actuatorAddresses = jointNames.map((name) => model.actuator(name).id);
  initializeEndEffectorTrace();
  sceneDescription = new mujoco.MjvScene(model, 1000);
  cameraDescription = new mujoco.MjvCamera();
  optionDescription = new mujoco.MjvOption();
  perturbDescription = new mujoco.MjvPerturb();
  mujoco.mjv_defaultCamera(cameraDescription);
  mujoco.mjv_defaultOption(optionDescription);
  mujoco.mjv_defaultPerturb(perturbDescription);
  mujoco.mj_resetDataKeyframe(model, data, model.key('home').id);
  actuatorAddresses.forEach((address, index) => { data.ctrl[address] = home[index]; });
  mujoco.mj_forward(model, data);
  resetSimulation();
  playButton.disabled = false;
  resetButton.disabled = false;
  speedButtons.forEach((button) => { button.disabled = false; });
  playing = true;
  updatePlayButton();
  setStatus(`FR3 已加载 · ${renderParts.size} 个网格实例 · 数据采样 ${sampleFrequencyHz} Hz · 自动循环`, 'running');
  requestAnimationFrame(animate);
}

playButton.addEventListener('click', () => {
  playing = !playing;
  updatePlayButton();
  setStatus(playing ? '循环执行傅里叶激励' : '仿真已暂停', playing ? 'running' : 'ready');
});
resetButton.addEventListener('click', resetSimulation);
jointSelect.addEventListener('change', drawChart);
speedButtons.forEach((button) => {
  button.addEventListener('click', () => {
    speedMultiplier = Number(button.dataset.speed);
    speedButtons.forEach((speedButton) => {
      const active = speedButton === button;
      speedButton.classList.toggle('is-active', active);
      speedButton.setAttribute('aria-pressed', String(active));
    });
  });
});
new ResizeObserver(resize).observe(viewport);

drawChart();
katex.render(String.raw`\tau_i=k_{p,i}(q_i^*-q_i)-k_{v,i}\dot q_i`, document.querySelector('#position-servo-equation'), {
  displayMode: false,
  throwOnError: false,
});
loadModel().catch((error) => {
  console.error(error);
  errorPanel.hidden = false;
  errorPanel.textContent = `激励仿真初始化失败：${error instanceof Error ? error.message : String(error)}`;
  setStatus('仿真加载失败', 'error');
});
