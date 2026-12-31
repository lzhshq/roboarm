import {fr3FourierReferenceAt} from '../../../experiments/fr3-fourier-excitation.mjs';
import {dt, limit, stride} from './capture.mjs';
import {predict, period, speeds} from './friction.mjs';
import {drawSignal, envelope, palette, xFraction} from './plot.js';
import offline from './offline.json';
import {staticSite} from './session.js';

const trials = ['V1 · 0.8× 慢速', 'V2 · 1.3× 变幅变号', 'V3 · 反向', '三条合并'];
const scopeNames = {
  same_state_sliding: '同状态滑动',
  same_state_low_sliding: '低速滑动',
  rollout: '闭环滚动',
};
const fields = ['角度', '速度', '加速度', '力矩'];
const units = ['rad', 'rad/s', 'rad/s²', 'N·m'];
const joints = Array.from({length: 7}, (_, i) => 'J' + (i + 1));
const fmt = n => n == null ? '—' : Math.abs(n) < .001 && n !== 0 ? n.toExponential(4) : n.toFixed(4);
const num = n => n.toLocaleString('en-US');
const key = (name, value) => `<div class="key"><span>${name}</span><b>${value}</b></div>`;
const button = (id, label, {disabled = false, primary = false} = {}) =>
  `<button id="${id}"${disabled ? ' disabled' : ''}${primary ? ' class="solid"' : ''}>${label}</button>`;
const options = (labels, selected) => labels.map((label, index) =>
  `<option value="${index}"${index === selected ? ' selected' : ''}>${label}</option>`,
).join('');
const leg = (name, alternate = '') => `<span class="${alternate}">${name}</span>`;

export function createIdentificationUI(session, {navigate, pause, refresh, download}) {
  const $ = selector => document.querySelector(selector);
  const controls = $('#id-controls');
  const data = $('#id-data');
  const inData = selector => data.querySelector(selector);
  const report = $('#report');
  let mounted;
  let chartMode = 'fit';
  let drawKey, referenceCache;
  let expandedDetails = false;
  const on = (id, fn) => { const el = $('#' + id); if (el) el.onclick = fn; };
  const jump = (id, target) => on(id, () => navigate(target));
  const sweepProgress = () => key('已完成轴', session.completeSweeps + ' / 7');
  const dataProgress = () => key('本轮傅里叶', num(session.capture.size) + ' / 20,000') +
    key('有效滑动方程', num(session.capture.count) + ' 条');
  const serviceDetails = () => `<details id="id-service-details"${expandedDetails ? ' open' : ''}>
    <summary>本轮数据与服务</summary>
    <p id="service-state">${staticSite ? '在线静态版 · 采集与扫速可用；求解和留出验证需本地运行。' : session.connected === false ? '计算服务未连接 · 采集与扫速可用' : session.connected ? '本地计算服务已连接' : '本地服务待检查'}</p>
    ${staticSite ? '' : button('id-health','检查计算服务')}
    ${mounted === 'id-fourier' ? `<label>记录回看<input type="checkbox" id="id-review"${session.review ? ' checked' : ''}></label>
      ${button('id-raw','导出原始 Float64')}${button('id-export','导出本轮 JSON')}` : ''}
  </details>`;

  function acquisition() {
    return `<div class="row"><b>五阶傅里叶激励</b><span class="stageName">1 kHz</span></div>
      <p>七轴力矩控制 · PD 与重力前馈</p><hr>
      <div id="id-progress"></div>
      <p>${session.capture.complete ? '本轮记录已就绪。联合线性可直接运行，两步法还需七轴扫速。' :
      '同步记录角度、速度、加速度和电机力矩。逐轴保留 |速度| ≥ 0.05 rad/s 的样本。'}</p>
      ${session.capture.complete && !staticSite ? button('id-fit-next', '使用本轮数据辨识 →', {primary:true}) : ''}
      ${button('id-friction-next', '进入摩擦辨识 →')}${serviceDetails()}`;
  }
  function friction() {
    return `<div class="row"><b>正反向扫速</b><span class="stageName">Stribeck</span></div>
      <div class="selectors">
        <select id="id-axis" aria-label="扫速关节">${options(joints, session.axis)}</select>
        <select id="id-speed" aria-label="扫速倍率">${[1, 2, 4, 8, 16].map(n =>
          `<option value="${n}"${n === session.speed ? ' selected' : ''}>${n}×</option>`).join('')}</select>
      </div>
      <div id="id-progress"></div>
      <div class="pairBtns sweep-actions">${button('id-finish-axis','完成本轴')}${button('id-finish-all','完成剩余关节')}</div>
      ${button('id-two-next','传入两步法 →',{primary:true,disabled:session.completeSweeps!==7})}
      <div id="id-sweep-markers" aria-label="扫速档位"></div>
      <p>正反向配对 · 13 档速度 × 21 个位置。每轴最多 273 对。</p>
      ${button('id-pairs','配对样本与参数')}
      ${serviceDetails()}`;
  }
  function fit() {
    const two = session.route === 'two';
    const result = session.fits[session.route];
    const complete = session.capture.complete;
    const needsSweep = two && session.completeSweeps !== 7;
    const routeButtons = `<div class="seg">
      <button id="id-linear" aria-pressed="${!two}">联合线性</button>
      <button id="id-two" aria-pressed="${two}">两步法</button>
    </div>`;
    const results = result ? `<div class="summary"><small>训练 RMSE · N·m</small><strong>${fmt(result.rmse)}</strong></div>
      ${key('矩阵秩 / 列数', result.info.rank + ' / ' + result.info.columns)}
      ${key('求解状态', result.info.solver_status)}
      ${result.info.solver_attempts?.length ? `<details><summary>求解尝试</summary>${
        result.info.solver_attempts.map((attempt, i) => key('第 ' + (i + 1) + ' 次', attempt.status + ' · ' + attempt.iterations + ' 轮')).join('')
      }</details>` : ''}
      ${result.info.solver_status !== 'optimal' ? '<p class="warn">精度不足，请复核或重试同一轮记录。</p>' : ''}
      <div class="pairBtns">${button('id-params','七轴完整参数')}${button('id-save-fit','导出参数 JSON')}</div>` : '';
    return routeButtons + `<p>${two ? '使用七轴扫速估计的 Stribeck 参数扣除摩擦，再估计 77 列惯性。'
      : '直接使用本轮采集，同时估计 77 列惯性和 14 列库仑、黏性参数。'}</p>
      ${dataProgress()}${two ? sweepProgress() : ''}
      ${!complete ? button('id-to-capture','前往傅里叶采集 →') : ''}
      ${needsSweep ? button('id-to-sweep','前往七轴摩擦扫速 →') : ''}
      ${staticSite ? '<p class="warn">在线静态版不运行 Python；请从源码在本地启动完整工作流。</p>' : ''}
      ${button('id-compute','运行' + (two ? '两步法' : '联合线性') + '辨识',{primary:true,disabled:staticSite||!!session.busy||!complete||needsSweep})}
      ${results}${button('id-validation-next','下一步 · 辨识效果验证 →',{disabled:!session.matched})}
      ${serviceDetails()}`;
  }
  function validationRows() {
    const trial = session.trial === 3 ? 'held_out_pooled' : session.validation?.replay[session.trial].name;
    return session.validation?.scores.filter(row => row.trajectory === trial && row.scope === session.scope) ?? [];
  }
  function validation() {
    const result = validationRows().find(row => row.joint === 'all');
    return `${key('联合线性', session.fits.linear?.info.solver_status ?? '未拟合')}
      ${key('两步法', session.fits.two?.info.solver_status ?? '未拟合')}
      ${button('id-back-fit','前往参数集辨识 →')}
      ${staticSite ? '<p class="warn">运行留出验证需要本地 Python 服务。</p>' : ''}
      ${button('id-validate','运行三条留出轨迹',{primary:true,disabled:staticSite||!!session.busy||!session.matched})}
      ${result ? `<div class="selectors">
        <select id="id-trial" aria-label="留出轨迹">${options(trials, session.trial)}</select>
        <select id="id-scope" aria-label="验证方式">${Object.entries(scopeNames).map(([value,label]) =>
          `<option value="${value}"${value===session.scope?' selected':''}>${label}</option>`).join('')}</select>
        </div>
        <small>七轴力矩 RMSE · N·m</small>
        <div class="compareValues">
          <div>联合线性<strong>${fmt(result.linear_rmse_nm)}</strong></div>
          <div>两步法<strong>${fmt(result.two_step_rmse_nm)}</strong></div>
        </div>
        ${key('有效样本', num(result.samples) + ' 条')}
        ${button('id-scores','七轴与全部 96 行统计')}` :
        '<p>用慢速、变幅变号和反向的新轨迹检验同一轮采集产生的两组参数。</p>'}
      ${Object.values(session.fits).some(f => f.info.solver_status !== 'optimal') ?
        '<p class="warn">候选参数存在精度不足状态，请复核或重拟合。</p>' : ''}`;
  }
  function measured() {
    const [nominal, fitted] = offline.real[7];
    return `<p>ScienceDB · 留出轨迹 001 · 历史同状态力矩预测</p>
      <small>七轴力矩 RMSE · N·m</small>
      <div class="compareValues"><div>名义<strong>${fmt(nominal)}</strong></div><div>辨识<strong>${fmt(fitted)}</strong></div></div>
      ${button('id-real','查看实测报告',{primary:true})}${button('id-history','查看历史三方法报告')}`;
  }
  function table(title, headers, rows, note = '') {
    pause();
    $('#report-title').textContent = title;
    $('#report-content').innerHTML = `<p>${note}</p><div class="table-scroll"><table>
      <thead><tr>${headers.map(h => `<th scope="col">${h}</th>`).join('')}</tr></thead>
      <tbody>${rows.map(row => `<tr>${row.map(v => `<td>${v}</td>`).join('')}</tr>`).join('')}</tbody></table></div>`;
    report.showModal();
  }
  function showHistory() {
    const rows = offline.results.flatMap((byScope, trial) => byScope.flatMap((byJoint, scope) =>
      byJoint.map(([count, linear, two, joint], axis) => [
        trials[trial], ['闭环滚动', '同状态滑动', '低速滑动'][scope], joints[axis] ?? '七轴', num(count), fmt(linear), fmt(two), fmt(joint),
      ]),
    ));
    table('历史报告 · 三方法', ['轨迹','范围','关节','样本数','联合线性 N·m','两步法 N·m','加权联合 N·m'], rows,
      '历史设计实验汇总。第三条加权联合路线的求解状态为 optimal_inaccurate。');
  }
  function showMeasured() {
    table('实测报告 · ScienceDB 001', ['关节','名义 RMSE N·m','辨识 RMSE N·m','误差降幅'],
      offline.real.map(([nominal, fitted], i) => [joints[i] ?? '七轴', fmt(nominal), fmt(fitted), ((1 - fitted / nominal) * 100).toFixed(2) + '%']),
      '历史计算汇总 · 10.57760/sciencedb.018e2 · 使用 100 条训练轨迹，留出轨迹每 10 帧取 1 帧，共 985 个评估状态。');
  }

  function seek(index) {
    pause();
    session.cursor = index;
    if (mounted === 'id-fourier') {
      session.review = true;
      if ($('#id-review')) $('#id-review').checked = true;
    }
    session.pose();
    refresh();
    draw();
  }
  function render() {
    const focused = document.activeElement?.id;
    mounted = session.view;
    drawKey = null;
    $('#id-joint')?.remove();
    const content = {
      'id-fourier': acquisition,
      'id-friction': friction,
      'id-fit': fit,
      'id-validation': validation,
      'id-measured': measured,
    }[mounted];
    controls.innerHTML = '<p id="id-error" class="job" role="status"></p>' + content();
    controls.querySelector('details#id-service-details')?.addEventListener('toggle', event => { expandedDetails = event.target.open; });
    const isSweep = mounted === 'id-friction';
    const isMeasured = mounted === 'id-measured';
    const isValidation = mounted === 'id-validation';
    if (!isSweep && !isMeasured) {
      $('#close-data').insertAdjacentHTML('beforebegin',
        `<select id="id-joint" aria-label="显示关节">${options(joints,session.joint)}</select>`);
    }
    const tabs = isSweep ? ['Stribeck', '残差'] : fields;
    data.innerHTML = `${isValidation || isMeasured ? '' : `<div class="seg id-seg">${tabs.map((label, i) =>
      `<button id="id-field-${i}" aria-pressed="${isSweep ? (i===0)===(chartMode==='fit') : session.field===i}">${label}</button>`).join('')}</div>`}
      <div class="row"><span id="id-readout"></span><span class="id-unit"></span></div>
      <div id="id-plot" aria-label="辨识曲线"></div>
      <div class="id-legend" aria-label="图例"></div><output id="id-metric"></output>
      <label id="id-cursor-label" hidden>记录回看 <input id="id-cursor" aria-label="记录回看时刻" type="range" min="0" step="1"></label>
      ${mounted === 'id-fourier' ? '' : button('id-export', '导出本轮 JSON')}`;
    tabs.forEach((_, i) => on('id-field-' + i, () => {
      if (isSweep) chartMode = i ? 'residual' : 'fit';
      else session.field = i;
      render();
    }));
    $('#id-plot').onclick = event => {
      const length = replayLength();
      if (!length || isSweep || isMeasured || !$('#id-plot svg')) return;
      const fraction = xFraction(event, $('#id-plot'));
      seek(Math.min(length-1, Math.round(fraction * (mounted === 'id-fourier' ? limit : length-1))));
    };
    $('#id-cursor').oninput = event => seek(+event.target.value);

    jump('id-fit-next', 'id-fit');
    jump('id-friction-next', 'id-friction');
    jump('id-to-capture', 'id-fourier');
    jump('id-to-sweep', 'id-friction');
    jump('id-validation-next', 'id-validation');
    jump('id-back-fit', 'id-fit');
    on('id-two-next', () => { session.route = 'two'; navigate('id-fit'); });
    on('id-linear', () => { session.route = 'linear'; render(); });
    on('id-two', () => { session.route = 'two'; render(); });
    on('id-health', async () => { await session.health(); if (document.body.dataset.experiment.startsWith('id-')) render(); });
    on('id-compute', () => session.solve(session.route));
    on('id-validate', () => session.solve('validate'));
    on('id-finish-axis', () => { pause(); session.completeAxis(); session.pose(); refresh(); render(); });
    on('id-finish-all', () => { pause(); session.completeAll(); refresh(); render(); });
    on('id-raw', () => download('RoboArm-fourier.f64', session.capture.values.slice(0,session.capture.size*stride),'application/octet-stream'));
    on('id-export', () => download('RoboArm-identification.json', JSON.stringify(session.export()),'application/json'));
    on('id-save-fit', () => download('RoboArm-'+session.route+'.json',JSON.stringify(session.fits[session.route],null,2),'application/json'));
    on('id-params', () => {
      const fit = session.fits[session.route];
      const headers = ['关节','库仑 N·m','黏性 N·m·s/rad'];
      if (session.route === 'two') headers.push('低速增量 N·m', '特征速度 rad/s');
      headers.push('惯性参数（SI）','折算惯量 kg·m²');
      table('七轴完整参数', headers, fit.friction.map((parts, i) => [
        joints[i], ...parts.map(fmt),
        `<details><summary>质量 ${fmt(fit.inertia[i*10])} kg</summary>${fit.inertia.slice(i*10, i*10+10).map(fmt).join(' · ')}</details>`,
        fmt(fit.inertia[i+70]),
      ]), '质量和惯量是一组物理可行解。导出的 JSON 保留全精度。');
    });
    on('id-pairs', () => {
      const sweep = session.ensureSweep();
      table('Stribeck 配对与拟合', ['速度 rad/s','位置偏移 rad','正向 N·m','反向 N·m','半差 N·m'],
        sweep.pairs.map(p => [p.v,p.offset,p.plus,p.minus,p.half].map(fmt)),
        sweep.model ? 'Fc、B、低速增量、特征速度依次为 ' + sweep.model.p.map(fmt).join('，') : '至少完成五档速度后计算拟合。');
    });
    on('id-scores', () => table('三轨迹与合并统计 · 96 行',
      ['轨迹','范围','关节','标量数','联合线性 RMSE N·m','两步法 RMSE N·m'],
      session.validation.scores.map(r => [r.trajectory,scopeNames[r.scope],r.joint,num(r.samples),fmt(r.linear_rmse_nm),fmt(r.two_step_rmse_nm)])));
    on('id-real', showMeasured);
    on('id-history', showHistory);

    for (const [id, property] of [['id-axis','axis'],['id-speed','speed'],['id-joint','joint'],['id-trial','trial']]) {
      const el = $('#' + id);
      if (!el) continue;
      el.onchange = event => {
        if (property === 'axis' || property === 'trial') pause();
        session[property] = +event.target.value;
        if (property === 'axis' || property === 'trial') session.pose();
        render();
        refresh();
      };
    }
    if ($('#id-scope')) $('#id-scope').onchange = event => { session.scope = event.target.value; render(); };
    if ($('#id-review')) $('#id-review').onchange = event => {
      pause();
      session.review = event.target.checked;
      if (session.review) session.cursor = Math.max(0, session.capture.size-1);
      session.pose();
      refresh();
    };
    draw();
    if (focused) document.getElementById(focused)?.focus({preventScroll:true});
  }
  function replayLength() {
    if (mounted === 'id-validation') return session.validation?.replay[session.trial]?.q.length ?? 0;
    return session.capture.size;
  }
  function showSignal(plot, readout, legend, metric) {
    const {data: state, capture, joint, field} = session;
    const time = i => i * dt;
    const read = i => capture.values[i * stride + field * 7 + joint];
    const last = Math.min(capture.size-1, mounted === 'id-fourier' && !session.review ? capture.size-1 : session.cursor);
    const initial = [state.qpos, state.qvel, state.qacc, state.qfrc_actuator][field][joint];
    const real = last < 0 ? initial : read(last);
    const length = last + 1;
    const hasReference = mounted === 'id-fourier' && field < 3;
    const referenceAt = i => {
      if (referenceCache?.values !== capture.values) referenceCache = {values:capture.values, samples:[]};
      return referenceCache.samples[i] ??= fr3FourierReferenceAt(time(i), session.plant.origin);
    };
    const expected = i => {
      const {q, qd, qdd} = referenceAt(i);
      return [q, qd, qdd][field][joint];
    };
    // The capture's first row is t=0. Before the first step, use the live initial state.
    const series = [{color:palette[0],points:length ? envelope(length,read,time) : [[0,real]]}];
    if (hasReference) {
      const points = [];
      for (let i = 0; i < last; i += 80) points.push([time(i),expected(i)]);
      const index = Math.max(0,last);
      points.push([time(index),expected(index)]);
      series.push({color:palette[1],dashed:true,points});
    }
    readout.textContent = real.toFixed(3);
    inData('.id-unit').textContent = units[field];
    legend.innerHTML = leg(field === 3 ? '电机力矩' : '仿真值') +
      (hasReference ? leg('参考 ' + expected(Math.max(0,last)).toFixed(3), 'reference') : '');
    metric.textContent = mounted === 'id-fourier' && !session.review ? '' : '记录回看 · ' + time(Math.max(0,last)).toFixed(3) + ' s';
    // Replay cursor may select a prefix, but the waveform stays available through the full record.
    if (length < capture.size) series[0].points = envelope(capture.size, read, time);
    drawSignal(plot, {series,maximum:mounted === 'id-fourier' ? limit*dt : Math.max(dt, time(capture.size-1)),
      cursor:{time:time(Math.max(0,last)),value:real}, unit:units[field],caption:joints[joint]+fields[field]});
  }
  function showFriction(plot,readout,legend,metric) {
    const sweep = session.ensureSweep();
    const residual = chartMode === 'residual';
    readout.textContent = sweep.torque.toFixed(3);
    inData('.id-unit').textContent = 'N·m';
    const model = sweep.model;
    legend.innerHTML = residual ? leg('均值 − 拟合') : leg('配对均值') + (model ? leg('Stribeck 拟合','reference') : '');
    const points = residual && !model ? [] : sweep.groups.map(g => [g.v,residual ? g.mean-predict(model.p,g.v) : g.mean]).sort((a,b) => a[0]-b[0]);
    const series = [{color:palette[0],points,dots:true}];
    const maximum = Math.max(...speeds);
    if (model && !residual) series.push({color:palette[1],dashed:true,
      points:Array.from({length:101},(_,i) => [i*maximum/100,predict(model.p,i*maximum/100)])});
    metric.textContent = model ? '拟合 RMSE ' + fmt(model.rmse) + ' N·m · vₛ ' + fmt(model.p[3]) + ' rad/s' : '至少完成 5 档后拟合';
    drawSignal(plot,{series,maximum,unit:'N·m',axis:'rad/s',caption:residual?'摩擦拟合残差':'摩擦特性'});
  }
  function showValidation(plot,readout,legend,metric) {
    const replay = session.validation?.replay[session.trial];
    const rows = validationRows();
    inData('.id-unit').textContent = rows.length ? 'N·m' : '';
    if (!replay) {
      plot.innerHTML = rows.length ? rows.filter(r => r.joint !== 'all').map(row =>
        key(row.joint, fmt(row.linear_rmse_nm) + ' / ' + fmt(row.two_step_rmse_nm))).join('')
        : '<p>完成验证后查看各关节的力矩误差。</p>';
      legend.innerHTML = rows.length ? leg('联合线性') + leg('两步法','reference') : '';
      metric.textContent = rows.length ? '选择单条轨迹可回看时序和参考姿态。' : '';
      return;
    }
    const index = Math.min(session.cursor,replay.time.length-1);
    const rollout = session.scope === 'rollout';
    const joint = session.joint;
    const valid = i => rollout || replay.valid[i][joint] && (session.scope !== 'same_state_low_sliding' || Math.abs(replay.v[i][joint]) < .15);
    const value = (i,k) => valid(i) ? replay.errors[(rollout ? 2 : 0)+k][i][joint] : null;
    const series = palette.map((color,k) => ({color,dashed:k===1,points:envelope(replay.time.length,i=>value(i,k),i=>replay.time[i])}));
    readout.textContent = fmt(value(index,0));
    legend.innerHTML = leg('联合线性') + leg('两步法 ' + fmt(value(index,1)),'reference');
    metric.textContent = trials[session.trial] + ' · ' + replay.time[index].toFixed(3) + ' s' +
      (valid(index) ? '' : ' · 当前样本未计入此范围');
    drawSignal(plot,{series,maximum:replay.time.at(-1),cursor:{time:replay.time[index],value:value(index,0)},unit:'N·m',caption:joints[joint]+'留出力矩误差'});
  }
  function draw() {
    if (mounted !== session.view) return;
    const isSweep = mounted === 'id-friction';
    const progress = $('#id-progress');
    const sweep = isSweep ? session.ensureSweep() : null;
    const signature = [session.capture.size, session.cursor, session.field, session.joint, session.review, sweep?.time, session.trial, session.scope].join('/');
    const error = $('#id-error');
    error.textContent = [session.busy,session.error,session.fault].filter(Boolean).join(' · ');
    error.classList.toggle('warn',!!(session.error || session.fault));
    if (drawKey !== signature && progress) {
      progress.innerHTML = isSweep ? sweepProgress() + key('配对样本', sweep.pairs.length+' / 273') +
        key('给定速度', sweep.v.toFixed(3)+' rad/s') :
        dataProgress() + key('当前最大绝对力矩', Math.max(...session.data.qfrc_actuator.map(Math.abs)).toFixed(2)+' N·m');
      if (isSweep) $('#id-sweep-markers').innerHTML = speeds.map((speed,i) =>
        `<span class="${i<sweep.groups.length?'done':''}" title="${speed} rad/s"></span>`).join('');
    }
    const bar = $('#platform-progress');
    bar.setAttribute('aria-label', isSweep ? '本轴扫速进度' : '本轮采集进度');
    bar.max = isSweep ? period*1000 : limit;
    bar.value = isSweep ? sweep.time*1000 : session.capture.size;
    $('#duration-label').textContent = isSweep ? period.toFixed(1)+' s' : '20 s';
    const slider = $('#id-cursor');
    const length = replayLength();
    slider.max = Math.max(0,length-1);
    slider.value = Math.min(session.cursor,Math.max(0,length-1));
    $('#id-cursor-label').hidden = !length || isSweep || mounted === 'id-measured' || mounted === 'id-fourier' && !session.review;
    if ($('.data-panel').hidden || document.body.classList.contains('focus')) { drawKey = null; return; }
    if (drawKey === signature) return;
    drawKey = signature;
    const args = ['#id-plot','#id-readout','.id-legend','#id-metric'].map(inData);
    if (isSweep) showFriction(...args);
    else if (mounted === 'id-validation') showValidation(...args);
    else if (mounted === 'id-measured') args[0].innerHTML = '<p>历史实测汇总。打开实测报告查看逐轴误差和数据来源。</p>';
    else showSignal(...args);
  }
  session.onchange = () => {
    if (document.body.dataset.experiment?.startsWith('id-')) {
      if (session.view === 'id-validation') session.pose();
      render();
      refresh();
    }
  };
  return {render,draw};
}
