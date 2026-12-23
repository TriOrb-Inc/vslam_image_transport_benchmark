import { startPlot, grid, marker, plotColors } from "./plot-utils.js?v=2";

// 配信を開始した試行の条件で計測値を読み取る。
const $ = id => document.getElementById(id);
const count = value => Number.isFinite(value) ? value.toLocaleString("ja-JP") : "—";
const decimal = (value, unit = "") => Number.isFinite(value) ? value.toFixed(2) + unit : "—";

function values(id, entries) {
  $(id).replaceChildren(...entries.map(([label, value]) => {
    const item = document.createElement("span");
    const number = document.createElement("strong");
    number.textContent = value;
    item.append(label + " ", number);
    return item;
  }));
}

function row(label, data) {
  const tr = document.createElement("tr");
  const header = document.createElement("th");
  header.scope = "row";
  header.textContent = label;
  tr.append(header);
  for (const value of data) tr.insertCell().textContent = value;
  return tr;
}

const canvas = $("timing-plot");
let series = [];
let cursor = -1;
let axis;

export function resetTimingCursor() {
  cursor = -1;
  axis = null;
  series = [];
}

function drawTiming() {
  if (!canvas.clientWidth || !series.length) return;
  const plot = startPlot(canvas);
  const { ctx, left, top, width, height } = plot;
  const high = series.reduce((max, p) => Math.max(max, p.aoi_ms ?? 0, p.e2e_ms ?? 0), 1);
  const duration = series.at(-1).t_ms / 1000 || 0.001;
  const { x, y } = grid(plot, 0, duration, 0, high, "t (s)", "ms");
  axis = { left, width };
  const selected = series[cursor];
  if (selected) {
    const current = x(selected.t_ms / 1000);
    ctx.beginPath();
    ctx.moveTo(current, top);
    ctx.lineTo(current, top + height);
    ctx.strokeStyle = plotColors.labels;
    ctx.stroke();
  }

  // AoI は連続する集計区間だけを結び、姿勢の到着がない区間には E2E を描かない。
  ctx.beginPath();
  for (const [i, point] of series.entries()) {
    if (!Number.isFinite(point.aoi_ms)) continue;
    const px = x(point.t_ms / 1000), py = y(point.aoi_ms);
    if (Number.isFinite(series[i - 1]?.aoi_ms)) ctx.lineTo(px, py);
    else ctx.moveTo(px, py);
  }
  ctx.strokeStyle = plotColors.accent;
  ctx.lineWidth = 1.8;
  ctx.stroke();
  for (const [index, point] of series.entries()) {
    const px = x(point.t_ms / 1000);
    const isolated = !Number.isFinite(series[index - 1]?.aoi_ms) && !Number.isFinite(series[index + 1]?.aoi_ms);
    if (Number.isFinite(point.aoi_ms) && (point === selected || series.length < 50 || isolated)) {
      marker(ctx, plotColors.accent, { x: px, y: y(point.aoi_ms) }, point === selected ? 4 : 2.5);
    }
    if (Number.isFinite(point.e2e_ms)) marker(ctx, plotColors.orange, { x: px, y: y(point.e2e_ms) }, point === selected ? 4 : 2.6);
  }
  $("timing-cursor").textContent = selected
    ? `区間開始 ${(selected.t_ms / 1000).toFixed(3)} s · E2E ${decimal(selected.e2e_ms, " ms")} · AoI ${decimal(selected.aoi_ms, " ms")}`
    : "ポインタまたは左右キーで区間ごとの値を確認できます。";
}

canvas.onpointermove = canvas.onpointerdown = event => {
  if (!axis) return;
  const fraction = Math.max(0, Math.min(1, (event.offsetX - axis.left) / axis.width));
  cursor = Math.round(fraction * (series.length - 1));
  drawTiming();
};
canvas.onpointerleave = canvas.onblur = () => { cursor = -1; drawTiming(); };
canvas.onkeydown = event => {
  if (!["ArrowLeft", "ArrowRight"].includes(event.key)) return;
  event.preventDefault();
  cursor = Math.min(series.length - 1, Math.max(0, cursor + (event.key === "ArrowRight" ? 1 : -1)));
  drawTiming();
};
new ResizeObserver(drawTiming).observe(canvas);

function renderTiming(status, cameraName) {
  const timing = status.timing;
  $("timing-metrics").hidden = !timing?.enabled;
  if (!timing?.enabled) return;
  const m = status.timing_metrics || {};
  const source = timing.reference_source || status.streams?.[0]?.source;
  const reference = source ? `${cameraName(source)} · ${source}` : "—";
  $("timing-source").textContent = `${reference} → ${timing.topic} · AoI集計周期 ${timing.period_ms} ms`;
  const rows = [["遅延 E2E", m.e2e_ms], ["鮮度 AoI", m.aoi_ms], ["姿勢更新間隔", m.update_interval_ms]];
  $("timing-values").replaceChildren(...rows.map(([label, stats]) =>
    row(label, [count(stats?.count), decimal(stats?.mean), decimal(stats?.p50), decimal(stats?.p95), decimal(stats?.max)])));
  values("timing-highlights", [
    [status.initial_pose_metrics ? "本計測の初回姿勢まで" : "初回姿勢まで", decimal(m.first_pose_ms, " ms")],
    [`AoI ${timing.threshold_ms} ms超`, decimal(m.over_threshold_pct, " %")],
    ["姿勢未取得の集計回数", count(m.no_pose_samples)],
  ]);
  values("timing-counts", [
    ["基準画像", count(m.source_frames)], ["受信姿勢", count(m.received_poses)],
    ["時刻一致", count(m.matched_poses)], ["不一致", count(m.unmatched_poses)],
    ["重複", count(m.duplicate_poses)], ["時刻逆転", count(m.out_of_order_poses)],
    ["対応姿勢のない画像", count(m.without_pose_frames)],
  ]);
  const warnings = [];
  if (m.error) warnings.push(m.error);
  const expected = status.expected_source_frames?.[source];
  if (status.state === "finished" && Number.isFinite(expected) && expected !== m.source_frames) {
    warnings.push(`基準画像は予定${count(expected)}枚のうち${count(m.source_frames)}枚を観測しました。計測値は観測できた画像に限ります。`);
  }
  if (!m.matched_poses && m.source_frames > 0) warnings.push("撮影時刻の一致する姿勢を受信していません。姿勢トピック、型、header.stamp を確認してください。");
  if (m.fallback_frames) warnings.push(`${count(m.fallback_frames)}枚はDDS送信時刻を取得できず、画像の購読時刻を起点にしました。`);
  if (m.ambiguous_source_frames) warnings.push(`撮影時刻の重複した画像${count(m.ambiguous_source_frames)}枚を照合から除外しました。`);
  if (m.before_source_poses) warnings.push(`基準画像より先に受信した姿勢${count(m.before_source_poses)}件を不一致に含めました。`);
  const warning = $("timing-warning");
  warning.textContent = warnings.join(" ");
  warning.hidden = !warning.textContent;
  series = m.series || [];
  $("timing-chart").hidden = !series.some(p => Number.isFinite(p.aoi_ms) || Number.isFinite(p.e2e_ms));
  drawTiming();
}

function renderSelection(selection) {
  $("selection-metrics").hidden = !selection;
  if (!selection) return;
  const frames = [
    ["入力（枚）", count(selection.received_frames)], ["圧縮へ（枚）", count(selection.published_frames)],
    ["待機（枚）", count(selection.queued_frames)], ["破棄（枚）", count(selection.dropped_frames)],
    ["待ち時間 p95", selection.published_frames > 0 ? decimal(selection.duration_p95_ms, " ms") : "—"],
  ];
  if (selection.sync_cameras) {
    frames.push(["圧縮へ（組）", count(selection.published_groups)], ["同期成立後の破棄（組）", count(selection.dropped_groups)]);
  }
  values("selection-frames", frames);
  const drops = [
    ["期限超過", selection.expired_frames], ["最新画像に置換", selection.replaced_frames],
    ["同期不成立", selection.incomplete_frames], ["バッファ超過", selection.buffer_limit_frames],
    ["停止時の破棄", selection.cancelled_frames],
  ].filter(([, value]) => value > 0);
  $("selection-drops").hidden = !drops.length;
  values("selection-drops", drops.map(([label, value]) => [label, count(value) + "枚"]));
  const start = selection.sync_cameras ? "各組の先頭画像" : "各画像";
  $("selection-wait").textContent = `待ち時間は${start}の到着から圧縮に渡すまでです。p95は圧縮に渡した直近最大2,048枚で集計します。圧縮後の破棄は送信帯域の欄で確認できます。`;
}

function renderBandwidth(bandwidth, formatSize) {
  $("bandwidth-metrics").hidden = !bandwidth;
  if (!bandwidth) return;
  values("bandwidth-packets", [
    ["上限", `${count(bandwidth.bandwidth_kbps)} kbps`],
    ...(Number.isFinite(bandwidth.source_duration_s) ? [
      ["平均生成量", decimal(bandwidth.generated_kbps, " kbps")],
      ["1眼あたりの平均符号化速度", decimal(bandwidth.encoded_fps_per_camera, " fps")],
      ["基準の再生時間", decimal(bandwidth.source_duration_s, " 秒")],
    ] : []),
    ["H.264平均送出レート", decimal(bandwidth.payload_kbps, " kbps")],
    ["入力", count(bandwidth.received_frames)], ["送出", count(bandwidth.published_frames)],
    ["待機", count(bandwidth.queued_frames)], ["破棄", count(bandwidth.dropped_frames)],
  ]);
  values("bandwidth-buffer", [
    ["送出量", formatSize(bandwidth.output_bytes)], ["破棄量", formatSize(bandwidth.dropped_bytes)],
    ["バッファ使用量", formatSize(bandwidth.buffer_bytes)], ["ピーク", formatSize(bandwidth.peak_buffer_bytes)],
  ]);
  const drops = [
    ["バッファ超過", bandwidth.buffer_limit_drops], ["待機時間超過", bandwidth.backlog_limit_drops],
    ["停止時の破棄", bandwidth.cancelled_frames],
  ].filter(([, value]) => value > 0).map(([label, value]) => `${label} ${count(value)}枚`);
  $("bandwidth-loss").hidden = !drops.length;
  $("bandwidth-loss").textContent = drops.join(" · ");
  const durations = [bandwidth.duration_mean_ms, bandwidth.duration_p95_ms, bandwidth.duration_max_ms];
  $("bandwidth-wait").textContent = bandwidth.published_frames > 0
    ? `帯域制限ノード内の滞留時間（平均 / 直近最大2,048件のp95 / 最大） ${durations.map(value => decimal(value)).join(" / ")} ms。送出レートは映像データのみで計算します。実回線の通信時間やDDSのヘッダー・再送は計測対象外です。`
    : "送出後に帯域制限ノード内の滞留時間を表示します。";
  if (Number.isFinite(bandwidth.source_duration_s)) {
    $("bandwidth-wait").textContent += " 平均生成量と符号化速度の分母は、各眼の本計測予定枚数を再生時の入力fpsで割った値の最大です。";
  }
}

function renderFrames(frames, cameraName, external) {
  $("frame-counts").hidden = !frames?.length;
  if (!frames?.length) return;
  const rows = document.createDocumentFragment();
  frames.forEach((stream) => {
    const heading = row(`${cameraName(stream.source)} · ${stream.source} · bag予定 ${count(stream.expected_frames)} 枚`, []);
    heading.firstChild.colSpan = 5;
    heading.className = "frame-group";
    rows.append(heading);
    for (const [index, stage] of stream.stages.entries()) {
      const tr = row(stage.label, [stage.received, stage.published, stage.dropped, stage.missing].map(count));
      if (stage.dropped > 0) tr.cells[3].className = "loss";
      if (stage.missing > 0) tr.cells[4].className = "loss";
      // An external decoder can stay alive across preparation and multiple trials.
      const sent = stream.stages[index - 1]?.published;
      if (external && stage.key === "receiver" && Number.isFinite(sent) && stage.received > sent) {
        tr.cells[0].textContent += "（入力が前段の送出数を超過。集計区間を確認）";
        tr.cells[1].className = "loss";
        tr.cells[4].textContent = "—";
      }
      rows.append(tr);
    }
  });
  $("frame-rows").replaceChildren(rows);
}

export function renderRunMetrics(status, cameraName, formatSize) {
  renderTiming(status, cameraName);
  renderSelection(status.transport?.selection);
  renderBandwidth(status.transport?.bandwidth, formatSize);
  const external = status.mode === "h264" && status.h264?.decoder === "external";
  renderFrames(status.frame_counts, cameraName, external);
  $("counter-help").textContent = "この試行の診断JSONを取り込むと、ホスト上の実験結果を更新します。"
    + (external ? "外部デコーダーの件数は、準備画像と前の試行を除いた本計測分だけを同じファイルに含めてください。" : "");
  const slam = status.slam_counts || {};
  values("slam-count-values", [
    ["画像受信（枚）", count(slam.received_images)], ["同期（組）", count(slam.synced_bundles)],
    ["引き渡し（組）", count(slam.dispatched_bundles)], ["上限超過で破棄（組）", count(slam.dropped_overflow)],
    ["古いため破棄（組）", count(slam.dropped_stale)], ["処理（組）", count(slam.processed_bundles)],
    ["姿勢推定成功（件）", count(slam.successful_poses)],
  ]);
  $("counter-prompt").textContent = status.slam_counts ? "診断JSONを差し替える" : "診断JSONを取り込む";
}
