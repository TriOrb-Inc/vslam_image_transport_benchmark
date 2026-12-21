import { startPlot, grid, marker, plotColors } from "./plot-utils.js?v=2";

// 軌跡は縦横を等縮尺で表示する。時系列の横軸は GT の開始からの経過秒。
const $ = id => document.getElementById(id);
const xy = $("xy-plot");
const errors = $("error-plot");
const slider = $("plot-time");
const metric = $("error-kind");
let series = [];
let keyframes = [];
let mapPixels = [];
let highlighted = -1;
let maxGap;
let frame;
let timeAxis;

function nearest(points, t) {
  let lo = 0, hi = points.length - 1;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (points[mid].t < t) lo = mid + 1;
    else hi = mid;
  }
  if (lo && t - points[lo - 1].t <= points[lo].t - t) return lo - 1;
  return lo;
}

const seconds = ns => Number(ns) / 1e9;

function drawSeries(ctx, item, project) {
  ctx.beginPath();
  ctx.strokeStyle = item.color;
  ctx.lineWidth = item.id ? 1.8 : 2.2;
  ctx.setLineDash(item.id ? [] : [5, 4]);
  let prev;
  for (const p of item.points) {
    const pos = project(p);
    if (pos) {
      if (prev && (p.continuous ?? (p.t - prev.t <= maxGap))) {
        ctx.lineTo(pos.x, pos.y);
      } else {
        ctx.moveTo(pos.x, pos.y);
        ctx.lineTo(pos.x + 0.1, pos.y);
      }
    }
    prev = pos && p;
  }
  ctx.lineCap = "round";
  ctx.stroke();
  ctx.setLineDash([]);
}

function drawKeyframes(ctx, project) {
  mapPixels = keyframes.map(project);
  ctx.lineWidth = 1;
  ctx.strokeStyle = plotColors.background;
  ctx.fillStyle = plotColors.keyframe;
  for (const [i, pos] of mapPixels.entries()) {
    ctx.save();
    ctx.translate(pos.x, pos.y);
    // キャンバスの下方向が正なのでヨー角の符号を反転する。
    ctx.rotate(-keyframes[i].yaw);
    if (i === highlighted) {
      ctx.scale(1.65, 1.65);
      ctx.fillStyle = "#fff";
    }
    ctx.beginPath();
    ctx.moveTo(7, 0);
    ctx.lineTo(-3.5, -3.5);
    ctx.lineTo(-2, 0);
    ctx.lineTo(-3.5, 3.5);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }
  const p = keyframes[highlighted];
  const info = $("keyframe-info");
  info.hidden = !keyframes.length;
  if (keyframes.length) {
    info.textContent = p
      ? `キーフレーム ${highlighted + 1} / ${keyframes.length}　XYZ (${p.x.toFixed(3)}, ${p.y.toFixed(3)}, ${p.z.toFixed(3)}) m　方位 ${(p.yaw * 180 / Math.PI).toFixed(1)}°`
      : "矢印にポインタを合わせるか、図を選択して左右キーで座標と方位を確認できます。";
  }
}

function drawXY(selected) {
  const plot = startPlot(xy);
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (const points of [keyframes, ...series.map(item => item.points)]) {
    for (const p of points) {
      minX = Math.min(minX, p.x);
      maxX = Math.max(maxX, p.x);
      minY = Math.min(minY, p.y);
      maxY = Math.max(maxY, p.y);
    }
  }
  const cx = (minX + maxX) / 2, cy = (minY + maxY) / 2;
  const scale = Math.max((maxX - minX) / plot.width, (maxY - minY) / plot.height, 0.0001) * 1.12;
  const dx = scale * plot.width / 2, dy = scale * plot.height / 2;
  const { x, y } = grid(plot, cx - dx, cx + dx, cy - dy, cy + dy, "X (m)", "Y (m)");
  const project = p => ({ x: x(p.x), y: y(p.y) });
  for (const item of series.slice(1)) drawSeries(plot.ctx, item, project);
  if (series.length) drawSeries(plot.ctx, series[0], project);
  drawKeyframes(plot.ctx, project);
  selected.forEach((p, i) => {
    if (p) marker(plot.ctx, series[i].color, project(p), i ? 4 : 6);
  });
}

function value(p) {
  const v = p?.[metric.value];
  if (v == null) return null;
  return metric.value.toLowerCase().includes("yaw") ? v * 180 / Math.PI : v;
}

function drawErrors(selected, t, unit) {
  const plot = startPlot(errors);
  const { ctx, left, width, top, height } = plot;
  const gt = series[0].points;
  const duration = seconds(gt.at(-1).t - gt[0].t);
  const runs = series.slice(1);
  let low = 0, high = 0, hasValues = false;
  for (const item of runs) {
    for (const p of item.points) {
      const v = value(p);
      if (v == null) continue;
      hasValues = true;
      low = Math.min(low, v);
      high = Math.max(high, v);
    }
  }
  const pad = Math.max(high - low, 0.001) * 0.09;
  const { x, y } = grid(plot, 0, duration || 1, low - pad, high + pad, "t (s)", unit);
  timeAxis = { left, width, duration };
  if (!hasValues) {
    ctx.textAlign = "center";
    ctx.fillText("対応する区間がありません", left + width / 2, top + height / 2);
    return;
  }
  const project = p => value(p) == null ? null : { x: x(seconds(p.t - gt[0].t)), y: y(value(p)) };
  for (const item of runs) {
    drawSeries(ctx, item, project);
    // evo の区間ごとの RPE は終点にだけ値がある。線でつながらない点も見えるようにする。
    if (metric.value.startsWith("rpe")) {
      item.points.forEach((p, i, points) => {
        if (value(p) != null && value(points[i - 1]) == null && value(points[i + 1]) == null) {
          marker(ctx, item.color, project(p), 3);
        }
      });
    }
  }
  const cursor = x(seconds(t - gt[0].t));
  ctx.beginPath();
  ctx.moveTo(cursor, top);
  ctx.lineTo(cursor, top + height);
  ctx.strokeStyle = plotColors.labels;
  ctx.lineWidth = 1;
  ctx.stroke();
  runs.forEach((item, i) => marker(ctx, item.color, project(selected[i + 1]), 4));
}

function draw() {
  if (!xy.clientWidth) return;
  if (!series.length) {
    if (keyframes.length) drawXY([]);
    return;
  }
  const gt = series[0].points;
  const t = gt[slider.valueAsNumber].t;
  const unit = metric.value.toLowerCase().includes("yaw") ? "°" : "m";
  const selected = series.map(({ points }) => {
    const p = points[nearest(points, t)];
    return p.t >= t - maxGap / 2n && p.t <= t + maxGap / 2n ? p : null;
  });
  drawXY(selected);
  if (series.length > 1) drawErrors(selected, t, unit);
  $("plot-seconds").textContent = seconds(t - gt[0].t).toFixed(3) + " s";
  $("point-values").replaceChildren(...selected.map((p, i) => {
    const label = document.createElement("span");
    const v = value(p);
    const text = i === 0 ? `(${p.x.toFixed(3)}, ${p.y.toFixed(3)}) m`
      : v == null ? "—" : v.toFixed(4) + " " + unit;
    label.style.color = series[i].color;
    label.textContent = series[i].name + "  " + text;
    return label;
  }));
}

function redraw() {
  cancelAnimationFrame(frame);
  frame = requestAnimationFrame(draw);
}

slider.oninput = redraw;
metric.onchange = redraw;
function highlight(index) {
  if (index === highlighted) return;
  highlighted = index;
  redraw();
}

xy.onpointerdown = xy.onpointermove = event => {
  let hit = -1, distance = 12;
  mapPixels.forEach(({ x, y }, index) => {
    const d = Math.hypot(event.offsetX - x, event.offsetY - y);
    if (d < distance) {
      hit = index;
      distance = d;
    }
  });
  highlight(hit);
};
xy.onpointerleave = event => {
  if (event.pointerType === "mouse") highlight(-1);
};
xy.onblur = () => highlight(-1);
xy.onkeydown = event => {
  if (!keyframes.length || !["ArrowLeft", "ArrowRight"].includes(event.key)) return;
  event.preventDefault();
  const step = event.key === "ArrowRight" ? 1 : -1;
  highlight((Math.max(highlighted, step < 0 ? 0 : -1) + step + keyframes.length) % keyframes.length);
};
errors.onpointermove = event => {
  if (!timeAxis || !series.length) return;
  const { left, width, duration } = timeAxis;
  const fraction = Math.max(0, Math.min(1, (event.offsetX - left) / width));
  const gt = series[0].points;
  const t = gt[0].t + BigInt(Math.round(duration * 1e9 * fraction));
  const index = nearest(gt, t);
  if (index !== slider.valueAsNumber) {
    slider.value = index;
    redraw();
  }
};
new ResizeObserver(redraw).observe(xy);

export function updatePlots(items, maxGapMs, overlay) {
  if (series[0]?.points !== items[0]?.points) slider.value = 0;
  series = items;
  keyframes = overlay || [];
  mapPixels = [];
  highlighted = -1;
  xy.tabIndex = keyframes.length ? 0 : -1;
  $("time-cursor").hidden = $("point-values").hidden = !series.length;
  timeAxis = null;
  maxGap = BigInt(Math.round(maxGapMs * 1e6));
  $("error-chart").hidden = series.length < 2;
  slider.max = Math.max(0, (series[0]?.points.length ?? 0) - 1);
  redraw();
}
