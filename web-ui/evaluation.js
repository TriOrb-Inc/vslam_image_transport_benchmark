import { setupFilePicker, updateClearButton } from "./evaluation-files.js?v=2";
import { evaluate, parseTum } from "./trajectory.js?v=2";
import { updatePlots } from "./trajectory-plots.js?v=2";
import { plotColors } from "./plot-utils.js?v=2";

const $ = id => document.getElementById(id);
const palette = [plotColors.accent, plotColors.orange, "#a69bff", "#fb8ead", "#78bdff", "#c0dc76"];
let groundTruth;
let keyframes;
const estimates = [];
const units = { time: "ms", frames: "フレーム", meters: "m", degrees: "°" };
let results = [];
let settings;
let nextId = 0;
let evaluationTimer;

function showView() {
  const active = location.hash === "#evaluation";
  for (const name of ["evaluation", "playback"]) {
    const visible = active === (name === "evaluation");
    $(name + "-view").hidden = !visible;
    if (visible) $("nav-" + name).setAttribute("aria-current", "page");
    else $("nav-" + name).removeAttribute("aria-current");
  }
}
window.addEventListener("hashchange", showView);
showView();

function element(tag, text, className) {
  const el = document.createElement(tag);
  if (text != null) el.textContent = text;
  if (className) el.className = className;
  return el;
}

function key(color) {
  const swatch = element("span", null, "series-key");
  swatch.style.setProperty("--series", color);
  return swatch;
}

function timestamp(t) {
  return (t / 1000000000n) + "." + String(t % 1000000000n).padStart(9, "0");
}

function resetEstimate(entry) {
  entry.request?.abort();
  entry.request = entry.result = entry.evaluationError = null;
}

function fileItem(entry) {
  const { name, color, poses, error } = entry;
  const item = element("div", null, "trajectory-item");
  const info = element("div", displayName(entry));
  if (poses && entry === keyframes) {
    info.append(element("small", poses.length.toLocaleString() + " 点 · 地図座標のまま表示"));
  } else if (poses) {
    const duration = Number(poses.at(-1).t - poses[0].t) / 1e9;
    info.append(element("small", poses.length.toLocaleString() + " 点 · " + duration.toFixed(3) + " s"),
      element("small", timestamp(poses[0].t) + " 〜 " + timestamp(poses.at(-1).t)));
  } else {
    info.append(element("small", error ? "読み込みエラー" : "読み込み中…"));
  }
  info.querySelector("small").prepend(entry.source === "host" ? "ホスト · " : "クライアント · ");
  const remove = element("button", "×", "icon-button");
  remove.type = "button";
  remove.setAttribute("aria-label", name + " を解除");
  remove.onclick = () => {
    if (entry === groundTruth) {
      groundTruth = null;
      estimates.forEach(resetEstimate);
    } else if (entry === keyframes) {
      keyframes = null;
    } else {
      resetEstimate(entry);
      estimates.splice(estimates.indexOf(entry), 1);
    }
    refresh();
  };
  item.append(key(color), info, remove);
  return item;
}

// 読み込み中にファイルを入れ替えても、その時点で選択中の項目だけを表示する。
async function selectFiles(files, kind, source, runIds) {
  const isGT = kind === "gt";
  const isMap = kind === "keyframe";
  if (!files.length) return;
  if (isGT) estimates.forEach(resetEstimate);
  const pending = files.map(async file => {
    const id = isGT || isMap ? 0 : ++nextId;
    const color = isGT ? plotColors.text : isMap ? plotColors.keyframe : palette.find(c => !estimates.some(e => e.color === c))
      || `hsl(${id * 137.5 % 360} 80% 70%)`;
    const runId = source === "host" && kind === "estimate" ? runIds?.get(file.name) : null;
    const entry = { id, name: file.name, color, source, runId };
    if (isGT) groundTruth = entry;
    else if (isMap) keyframes = entry;
    else estimates.push(entry);
    try {
      // 大きい bag を誤ってドロップしても全体をメモリへ読み込まない。
      if ((await file.slice(0, 1024).text()).includes("\0")) {
        throw new Error("TUM形式のテキストファイルを選択してください。");
      }
      const text = await file.text();
      entry.poses = parseTum(text, { keyframes: isMap });
      if (!isMap) entry.text = text;
      if (entry === keyframes) $("show-keyframes").checked = true;
    } catch (error) {
      entry.error = error.message;
    }
  });
  refresh();
  await Promise.all(pending);
  refresh();
}

for (const kind of ["gt", "estimate", "keyframe"]) {
  setupFilePicker(kind, (files, source, runIds) => selectFiles(files, kind, source, runIds));
}
$("clear-files").onclick = () => {
  estimates.forEach(resetEstimate);
  estimates.length = 0;
  nextId = 0;
  groundTruth = null;
  keyframes = null;
  refresh();
};
$("show-keyframes").onchange = refreshPlots;
for (const id of ["alignment", "max-gap", "rpe-mode", "rpe-delta", "rpe-interval"]) {
  $(id).oninput = () => {
    estimates.forEach(resetEstimate);
    refresh(id === "alignment" ? 0 : 250);
  };
}

function notice(id, messages) {
  $(id).textContent = messages.join("\n");
  $(id).hidden = !messages.length;
}

function displayName(entry) {
  const duplicate = entry.id && estimates.some(other => other !== entry && other.name === entry.name);
  return duplicate ? entry.name + " (#" + entry.id + ")" : entry.name;
}

function scoreRow({ name, color, summary, saved, save_error }) {
  const row = element("tr");
  const label = element("th", name);
  label.scope = "row";
  label.prepend(key(color));
  if (saved) {
    const files = element("details", null, "score-storage");
    files.append(element("summary", "実験に自動保存済み"),
      element("code", saved.summary_file), element("code", saved.points_file));
    label.append(files);
  } else {
    label.append(save_error ? element("small", "保存に失敗", "score-storage save-error")
      : element("small", "手動保存のみ", "score-storage"));
  }
  row.append(label);
  for (const stats of [summary.ate, summary.yaw, summary.rpe, summary.rpeYaw]) {
    const cell = element("td", stats ? stats.rmse.toFixed(4) : "—");
    if (stats) cell.title = `対象 ${stats.count} 点　平均 ${stats.mean.toFixed(4)}　P95 ${stats.p95.toFixed(4)}　最大 ${stats.max.toFixed(4)}`;
    row.append(cell);
  }
  row.append(element("td", summary.matched + " / " + summary.total),
             element("td", (100 * summary.gtCovered / summary.gtTotal).toFixed(2)));
  const headers = document.querySelectorAll(".score-table thead th");
  for (const cell of row.querySelectorAll("td")) cell.dataset.label = headers[cell.cellIndex].textContent;
  return row;
}

function readSettings(errors) {
  const rpeMode = $("rpe-mode").value;
  const time = rpeMode === "time";
  const interval = $("rpe-interval");
  $("rpe-delta").closest("label").hidden = !time;
  interval.closest("label").hidden = time;
  interval.step = rpeMode === "frames" ? "1" : "any";
  interval.min = rpeMode === "frames" ? "1" : "0";
  interval.max = rpeMode === "degrees" ? "180" : "";
  $("rpe-unit").textContent = units[rpeMode];

  const maxGapMs = $("max-gap").valueAsNumber;
  const delta = time ? $("rpe-delta").valueAsNumber : interval.valueAsNumber;
  if (!Number.isSafeInteger(maxGapMs) || maxGapMs < 1) errors.push("最大欠測間隔は1 ms以上の整数で指定してください。");
  if (time && (!Number.isSafeInteger(delta) || delta < 51)) errors.push("RPEの時間差は51 ms以上の整数で指定してください。");
  if (!time && (!(delta > 0) || !interval.checkValidity() || (rpeMode === "frames" && !Number.isSafeInteger(delta)))) {
    const range = { frames: "1以上の整数", meters: "0より大きい距離", degrees: "0°より大きく180°以下の角度" };
    errors.push(`RPEの間隔は${range[rpeMode]}で指定してください。`);
  }
  return { alignment: $("alignment").value, maxGapMs, rpeMode, ...(time ? { rpeDeltaMs: delta } : { rpeDelta: delta }) };
}

async function evaluateEstimate(entry) {
  entry.request = new AbortController();
  const { signal } = entry.request;
  try {
    const link = entry.runId ? { run_id: entry.runId, groundTruthName: groundTruth.name } : null;
    const result = await evaluate(groundTruth.text, entry.text, settings, signal, link);
    if (signal.aborted) return;
    entry.result = result;
    if (entry.runId && result.saved?.run_id === entry.runId) {
      document.dispatchEvent(new CustomEvent("evaluation-saved", { detail: result.saved }));
    } else {
      result.saved = null;
      if (entry.runId) result.save_error ||= "実験への保存を確認できませんでした。";
    }
  } catch (error) {
    if (!signal.aborted) {
      entry.evaluationError = error instanceof TypeError
        ? "評価サーバーとの通信に失敗しました。接続を確認してファイルを選び直してください。"
        : error.message || "軌跡を評価できませんでした。";
    }
  }
  if (signal.aborted) return;
  entry.request = null;
  refresh();
}

function refresh(delay = 0) {
  $("gt-list").replaceChildren(...(groundTruth ? [fileItem(groundTruth)] : []));
  $("estimate-list").replaceChildren(...estimates.map(fileItem));
  $("keyframe-list").replaceChildren(...(keyframes ? [fileItem(keyframes)] : []));
  $("show-keyframes").disabled = !keyframes?.poses;
  if (!keyframes?.poses) $("show-keyframes").checked = false;
  $("keyframe-count").textContent = keyframes?.poses ? keyframes.poses.length.toLocaleString() + " 点" : "";
  updateClearButton();
  const errors = [];
  settings = readSettings(errors);
  // 一度に1件だけ送る。地図の変更や推定軌跡の追加では評価済みの軌跡を再送しない。
  const runs = groundTruth?.poses && !errors.length ? estimates.filter(e => e.poses) : [];
  const pending = runs.filter(e => !e.result && !e.evaluationError);
  clearTimeout(evaluationTimer);
  if (pending.length && !pending.some(e => e.request)) {
    evaluationTimer = setTimeout(() => evaluateEstimate(pending[0]), delay);
  }
  notice("evaluation-progress", pending.length
    ? [`evoで評価中…　${runs.length - pending.length + 1} / ${runs.length} 件`] : []);
  $("export-scores").disabled = $("export-points").disabled = Boolean(pending.length);
  for (const file of [groundTruth, ...estimates, keyframes]) {
    const error = file?.error || file?.evaluationError;
    if (error) errors.push(displayName(file) + "　" + error);
  }
  const warnings = [];
  results = [];
  for (const entry of runs) {
    if (!entry.result) continue;
    const name = displayName(entry);
    warnings.push(...entry.result.summary.warnings.map(message => name + "　" + message));
    if (entry.result.save_error) {
      warnings.push(name + "　" + entry.result.save_error + "　集計JSONと時系列CSVは手動で保存できます。");
    }
    results.push({ id: entry.id, name, color: entry.color, ...entry.result });
  }
  notice("evaluation-errors", errors);
  notice("evaluation-warnings", warnings);
  $("scores").hidden = !results.length;
  $("score-body").replaceChildren(...results.map(scoreRow));
  if (results.length) {
    const interval = settings.rpeMode === "time" ? `${settings.rpeDeltaMs} ms（±50 ms）`
      : `${settings.rpeDelta} ${units[settings.rpeMode]}`;
    $("score-note").textContent = `evo ${results[0].engine.version} で評価。誤差はRMSEで表示。RPEの間隔は ${interval}。`;
  }
  refreshPlots();
}

function refreshPlots() {
  const gt = groundTruth?.poses;
  const overlay = $("show-keyframes").checked ? keyframes?.poses : null;
  $("plot-empty").hidden = Boolean(gt || overlay);
  $("plot-prompt").textContent = keyframes?.poses ? "キーフレームは非表示です"
    : "基準軌跡（GT）またはキーフレームを選択してください";
  $("plots").hidden = !gt && !overlay;
  $("plot-status").textContent = results.length ? "GT + " + results.length + " 件"
    : gt ? (overlay ? "GT + 地図" : "GTのみ") : overlay ? "地図のみ" : "GT未選択";
  const series = gt ? [{ ...groundTruth, name: "GT", points: gt }, ...results] : [];
  $("plot-legend").replaceChildren(...series.map(item => {
    const label = element("span", item.name);
    label.prepend(key(item.color));
    return label;
  }));
  if (overlay) {
    const label = element("span", "キーフレームの位置と向き");
    label.prepend(element("span", "➤", "keyframe-symbol"));
    $("plot-legend").append(label);
  }
  const gap = settings.maxGapMs;
  updatePlots(series, Number.isSafeInteger(gap) && gap > 0 ? gap : 100, overlay);
}

function download(name, type, data) {
  const link = element("a");
  link.href = URL.createObjectURL(new Blob([data], { type }));
  link.download = name;
  link.click();
  setTimeout(() => URL.revokeObjectURL(link.href), 1000);
}

$("export-scores").onclick = () => {
  const report = {
    engine: results[0].engine,
    plane: "xy_yaw",
    groundTruth: groundTruth.name,
    settings: settings.rpeMode === "time" ? { ...settings, rpeToleranceMs: 50 } : settings,
    units: { ate: "m", yaw: "deg", rpe: "m", rpeYaw: "deg" },
    results: results.map(({ id, name, summary, saved }) => ({ id, run_id: saved?.run_id ?? null, name, ...summary })),
  };
  download("trajectory-summary.json", "application/json", JSON.stringify(report, null, 2));
};

$("export-points").onclick = () => {
  const deg = 180 / Math.PI;
  const rows = ["run_id,run_label,timestamp_s,gt_x_m,gt_y_m,gt_yaw_deg,aligned_x_m,aligned_y_m,aligned_yaw_deg,error_m,yaw_error_deg,rpe_m,rpe_yaw_deg,id"];
  for (const { id, name, points, saved } of results) {
    const label = `"${id} - ${name.replaceAll('"', '""')}"`;
    for (const p of points) {
      rows.push([saved?.run_id, label, timestamp(p.t), p.gtX, p.gtY, p.gtYaw * deg, p.x, p.y, p.yaw * deg, p.error,
        p.yawError * deg, p.rpe, p.rpeYaw == null ? null : p.rpeYaw * deg, id].join(","));
    }
  }
  download("trajectory-points.csv", "text/csv", rows.join("\n") + "\n");
};
