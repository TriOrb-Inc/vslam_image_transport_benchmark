// Canvas の描画色は、表や凡例と同じ CSS 変数から取得する。
const rootStyle = getComputedStyle(document.documentElement);
const color = name => rootStyle.getPropertyValue("--" + name).trim();
export const plotColors = {
  background: color("inset"), grid: color("border"), labels: color("muted"),
  text: color("text"), accent: color("accent"), orange: color("orange"), keyframe: color("keyframe"),
};

export function startPlot(canvas) {
  const { clientWidth: w, clientHeight: h } = canvas;
  const { fontSize, fontFamily } = getComputedStyle(canvas);
  const scale = window.devicePixelRatio || 1;
  canvas.width = Math.round(w * scale);
  canvas.height = Math.round(h * scale);
  const ctx = canvas.getContext("2d");
  ctx.scale(scale, scale);
  ctx.font = `${fontSize} ${fontFamily}`;
  ctx.lineJoin = "round";
  return { ctx, w, h, left: 56, top: 17, width: w - 82, height: h - 53 };
}

export function grid(plot, xmin, xmax, ymin, ymax, xLabel, yLabel) {
  const { ctx, left, top, width, height } = plot;
  const x = v => left + (v - xmin) * width / (xmax - xmin);
  const y = v => top + (ymax - v) * height / (ymax - ymin);
  ctx.fillStyle = plotColors.labels;
  ctx.strokeStyle = plotColors.grid;
  ctx.beginPath();
  for (const horizontal of [true, false]) {
    const intervals = horizontal ? Math.max(2, Math.floor(width / 74)) : Math.max(2, Math.floor(height / 48));
    const min = horizontal ? xmin : ymin;
    const step = ((horizontal ? xmax : ymax) - min) / intervals;
    const digits = Math.max(0, Math.min(5, 1 - Math.floor(Math.log10(step))));
    for (let i = 0; i <= intervals; i++) {
      const v = min + i * step;
      const label = +v.toFixed(digits) + "";
      if (horizontal) {
        ctx.moveTo(x(v), top);
        ctx.lineTo(x(v), top + height);
        ctx.textAlign = "center";
        ctx.fillText(label, x(v), top + height + 15, 59);
      } else {
        ctx.moveTo(left, y(v));
        ctx.lineTo(left + width, y(v));
        ctx.textAlign = "right";
        ctx.fillText(label, left - 7, y(v) + 4, 44);
      }
    }
  }
  ctx.stroke();
  ctx.textAlign = "center";
  ctx.fillText(xLabel, left + width / 2, top + height + 31);
  ctx.textAlign = "left";
  ctx.fillText(yLabel, 5, 11);
  return { x, y };
}

export function marker(ctx, color, pos, radius) {
  if (!pos) return;
  ctx.beginPath();
  ctx.arc(pos.x, pos.y, radius, 0, 2 * Math.PI);
  ctx.fillStyle = color;
  ctx.fill();
  ctx.strokeStyle = plotColors.background;
  ctx.lineWidth = 1;
  ctx.stroke();
}
