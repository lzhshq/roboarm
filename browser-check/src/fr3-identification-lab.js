import katex from 'katex';
import 'katex/dist/katex.min.css';
import { fr3FourierReferenceAt, FR3_FOURIER_BASE_FREQUENCY_RAD_PER_SEC } from '../../experiments/fr3-fourier-excitation.mjs';
import './style.css';
import './fr3-identification-lab.css';

const home = [0, 0, 0, -1.57079, 0, 1.57079, -0.7853];
const duration = 20;
const degrees = 180 / Math.PI;
const canvas = document.querySelector('#fourier-chart');
const ctx = canvas.getContext('2d');
const colors = ['#55765d', '#cb795c', '#647b98', '#a58a50', '#826c98', '#5f9290', '#a36d72'];

function drawFourierFigure() {
  const width = canvas.width;
  const height = canvas.height;
  const plotWidth = 470;
  const plotHeight = 185;
  const panels = [
    { x: 94, y: 34, key: 'q', title: 'q  [rad]', unit: 'rad' },
    { x: 645, y: 34, key: 'qd', title: 'q̇  [rad/s]', unit: 'rad/s' },
    { x: 94, y: 290, key: 'qdd', title: 'q̈  [rad/s²]', unit: 'rad/s²' },
  ];
  const sampleCount = 1001;
  const trajectories = Array.from({ length: sampleCount }, (_, index) => {
    const time = duration * index / (sampleCount - 1);
    return { time, ...fr3FourierReferenceAt(time, home) };
  });

  ctx.clearRect(0, 0, width, height);
  ctx.textBaseline = 'middle';
  const lineDash = [[], [], [], [9, 5], [3, 4], [12, 4, 2, 4], [2, 4]];
  const ticks = [0, 5, 10, 15, 20];

  for (const panel of panels) {
    const allValues = trajectories.flatMap((sample) => Array.from(sample[panel.key]));
    const magnitude = Math.max(...allValues.map(Math.abs)) * 1.12;
    const limit = Math.max(magnitude, panel.key === 'q' ? 0.5 : 0.1);
    const top = panel.y;
    const bottom = top + plotHeight;
    const left = panel.x;
    const right = left + plotWidth;
    const xAt = (time) => left + plotWidth * time / duration;
    const yAt = (value) => top + plotHeight * (limit - value) / (2 * limit);

    ctx.fillStyle = '#30382f';
    ctx.font = 'italic 19px "Times New Roman", serif';
    ctx.textAlign = 'center';
    ctx.fillText(panel.title, left + plotWidth / 2, top - 17);
    ctx.textAlign = 'right';
    ctx.font = '15px "Times New Roman", serif';
    for (let tick = -2; tick <= 2; tick += 1) {
      const value = limit * tick / 2;
      const y = yAt(value);
      ctx.strokeStyle = tick === 0 ? '#c7c9c1' : '#e4e5df';
      ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(left, y); ctx.lineTo(right, y); ctx.stroke();
      ctx.fillStyle = '#51574e'; ctx.fillText(value.toFixed(1), left - 9, y);
    }
    ctx.textAlign = 'center';
    for (const tick of ticks) {
      const x = xAt(tick);
      ctx.strokeStyle = '#e1e3dc'; ctx.beginPath(); ctx.moveTo(x, top); ctx.lineTo(x, bottom); ctx.stroke();
      ctx.fillStyle = '#51574e'; ctx.font = '15px "Times New Roman", serif'; ctx.fillText(String(tick), x, bottom + 15);
    }
    ctx.strokeStyle = '#42473f'; ctx.lineWidth = 1.25; ctx.strokeRect(left, top, plotWidth, plotHeight);

    for (let joint = 0; joint < 7; joint += 1) {
      ctx.beginPath(); ctx.strokeStyle = colors[joint]; ctx.lineWidth = 2.2; ctx.setLineDash(lineDash[joint]);
      trajectories.forEach((sample, index) => {
        const x = xAt(sample.time), y = yAt(sample[panel.key][joint]);
        if (index === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      });
      ctx.stroke();
    }
    ctx.setLineDash([]);
    ctx.fillStyle = '#41473e'; ctx.font = 'italic 17px "Times New Roman", serif';
    ctx.fillText('Time [s]', left + plotWidth / 2, bottom + 36);
  }

  const legendX = 650, legendY = 320, legendWidth = 450, legendHeight = 160;
  ctx.fillStyle = '#fafaf6'; ctx.strokeStyle = '#8d9288'; ctx.lineWidth = 1.2;
  ctx.fillRect(legendX, legendY, legendWidth, legendHeight); ctx.strokeRect(legendX, legendY, legendWidth, legendHeight);
  ctx.textAlign = 'left'; ctx.textBaseline = 'middle'; ctx.font = '16px "Times New Roman", serif';
  for (let joint = 0; joint < 7; joint += 1) {
    const column = joint < 4 ? 0 : 1;
    const row = joint < 4 ? joint : joint - 4;
    const x = legendX + 22 + column * 220;
    const y = legendY + 20 + row * 32;
    ctx.beginPath(); ctx.strokeStyle = colors[joint]; ctx.lineWidth = 2.5; ctx.setLineDash(lineDash[joint]);
    ctx.moveTo(x, y); ctx.lineTo(x + 48, y); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = '#353b33'; ctx.fillText(`Joint ${joint + 1}`, x + 60, y);
  }
  ctx.textAlign = 'center'; ctx.font = '14px "Times New Roman", serif'; ctx.fillStyle = '#62685e';
  ctx.fillText('Finite Fourier excitation · L = 5', legendX + legendWidth / 2, legendY + legendHeight - 22);
  ctx.textAlign = 'left';
}

const omega = FR3_FOURIER_BASE_FREQUENCY_RAD_PER_SEC;
katex.render(String.raw`\begin{aligned}
\dot q_i(t) &= \sum_{l=1}^{5}\left(a_{il}\cos(l\omega_f t)+b_{il}\sin(l\omega_f t)\right),\\
q_i(t) &= q_{i0}+\sum_{l=1}^{5}\left(\frac{a_{il}}{l\omega_f}\sin(l\omega_f t)-\frac{b_{il}}{l\omega_f}\cos(l\omega_f t)\right),\\
\ddot q_i(t) &= \omega_f\sum_{l=1}^{5}l\left(b_{il}\cos(l\omega_f t)-a_{il}\sin(l\omega_f t)\right),\\
\omega_f &= 0.1\pi\;\mathrm{rad/s}
\end{aligned}`, document.querySelector('#equation-math'), { displayMode: true, throwOnError: false });

document.querySelectorAll('[data-katex-display]').forEach((element) => {
  katex.render(element.dataset.katexDisplay, element, {
    displayMode: true,
    throwOnError: false,
  });
});

document.querySelectorAll('[data-katex]').forEach((element) => {
  katex.render(element.dataset.katex, element, {
    displayMode: false,
    throwOnError: false,
  });
});

drawFourierFigure();

const chapterLinks = [...document.querySelectorAll('.dynamic-toc a[href^="#"], .main-nav a[href^="#"]')]
  .filter((link, index, links) => links.findIndex((candidate) => candidate.hash === link.hash) === index);
const chapterSections = chapterLinks
  .map((link) => document.querySelector(link.getAttribute('href')))
  .filter(Boolean);
if ('IntersectionObserver' in window) {
  const chapterObserver = new IntersectionObserver((entries) => {
    const visible = entries
      .filter((entry) => entry.isIntersecting)
      .sort((first, second) => second.intersectionRatio - first.intersectionRatio)[0];
    if (!visible) return;
    chapterLinks.forEach((link) => {
      const active = link.hash === `#${visible.target.id}`;
      link.classList.toggle('active', active);
      if (active) link.setAttribute('aria-current', 'location');
      else link.removeAttribute('aria-current');
    });
  }, { rootMargin: '-24% 0px -56% 0px', threshold: [0, 0.2, 0.5, 0.8] });
  chapterSections.forEach((section) => chapterObserver.observe(section));
}
