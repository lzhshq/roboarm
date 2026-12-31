// The prototype's plot grid, with screen-sized envelopes over full-resolution records.
export const palette = ['#0876e8', '#c96512'];
const left = 45, right = 271, top = 10, bottom = 106;

export function envelope(length, read, sampleTime) {
  const points = [];
  const stride = Math.max(1, Math.ceil(length / 240));
  for (let start = 0; start < length; start += stride) {
    const end = Math.min(start + stride, length);
    let low, high;
    for (let i = start; i < end; i++) {
      const value = read(i);
      if (!Number.isFinite(value)) {
        // Preserve gaps from the per-axis sliding mask.
        if (low) points.push(...orderedExtrema(low, high));
        low = high = undefined;
        if (points.at(-1)?.[1] !== null) points.push([sampleTime(i), null]);
        continue;
      }
      if (!low || value < low[1]) low = [sampleTime(i), value];
      if (!high || value > high[1]) high = [sampleTime(i), value];
    }
    if (low) points.push(...orderedExtrema(low, high));
  }
  return points;
}
function orderedExtrema(low, high) {
  if (low[0] === high[0]) return [low];
  return low[0] < high[0] ? [low, high] : [high, low];
}

export function drawSignal(element, {series, maximum, cursor, unit, axis = 's', caption}) {
  let min = Infinity, max = -Infinity;
  for (const {points} of series) {
    for (const [, value] of points) {
      if (!Number.isFinite(value)) continue;
      min = Math.min(min, value);
      max = Math.max(max, value);
    }
  }
  if (!Number.isFinite(min)) min = max = 0;
  if (max - min < 0.02) {
    min -= 0.01;
    max += 0.01;
  }
  maximum = Math.max(0.001, maximum);
  const x = v => left + (right - left) * v / maximum;
  const y = v => top + (bottom - top) * (max - v) / (max - min);
  const label = v => Math.abs(v) > 0 && Math.abs(v) < 0.005 ? v.toExponential(1) : v.toFixed(2);
  const grid = [max, (max + min) / 2, min].map(v =>
    `<path d="M${left} ${y(v)}H${right}" stroke="#dfe8f1"/><text x="40" y="${y(v) + 3}" text-anchor="end">${label(v)}</text>`,
  ).join('');
  const ticks = [0, .25, .5, .75, 1].map(f => {
    const value = Number((maximum * f).toFixed(2));
    const end = f === 1;
    return `<text text-anchor="${end ? 'end' : 'middle'}" x="${end ? 280 : x(maximum * f)}" y="126">${value}${end ? ' ' + axis : ''}</text>`;
  }).join('');
  const curves = series.map(({points, color, dashed, dots}) => {
    let pen = false;
    const path = points.map(([time, value]) => {
      if (!Number.isFinite(value)) { pen = false; return ''; }
      const point = (pen ? 'L' : 'M') + x(time).toFixed(2) + ' ' + y(value).toFixed(2);
      pen = true;
      return point;
    }).join('');
    const markers = dots ? points.filter(p => Number.isFinite(p[1])).map(([t, v]) =>
      `<circle cx="${x(t)}" cy="${y(v)}" r="3" fill="${color}"/>`,
    ).join('') : '';
    return `<path d="${path}" fill="none" stroke="${color}" stroke-width="1.9" stroke-linejoin="round"${dashed ? ' stroke-dasharray="4 3"' : ''}/>${markers}`;
  }).join('');
  const mark = cursor ? `<path d="M${x(cursor.time)} 6V110" stroke="#357ed1" stroke-dasharray="3 3"/>${
    Number.isFinite(cursor.value) ? `<circle r="4" cx="${x(cursor.time)}" cy="${y(cursor.value)}" fill="#0876e8" stroke="white"/>` : ''
  }` : '';
  element.innerHTML = `<svg viewBox="0 0 282 136" role="img" aria-label="${caption}，横轴 ${axis}，纵轴 ${unit}" font-size="10.5" fill="#62738c">${grid}${ticks}${curves}${mark}</svg>`;
}

export function xFraction(event, element) {
  const bounds = element.querySelector('svg').getBoundingClientRect();
  return Math.max(0, Math.min(1, ((event.clientX - bounds.left) * 282 / bounds.width - left) / (right - left)));
}
