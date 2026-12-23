const $ = id => document.getElementById(id);
const capacity = kib => !kib ? "環境設定を使用" : kib % 1024 === 0 ? kib / 1024 + " MiB" : kib + " KiB";

export function setupDds() {
  for (const id of ["dds-player-shm", "dds-output-shm"]) {
    const field = $(id);
    for (const kib of [0, 512, 1024, 2048, 4096, 8192, 16384, 32768, 65536, 131072]) {
      field.add(new Option(capacity(kib), String(kib)));
    }
  }
}

export function ddsSettings(mode) {
  return {
    player_shm_kib: Number($("dds-player-shm").value) || null,
    output_shm_kib: mode === "raw" ? null : Number($("dds-output-shm").value) || null,
    statistics: $("dds-statistics").checked,
  };
}

export function restoreDds(settings) {
  for (const [id, kib] of [["dds-player-shm", settings?.player_shm_kib], ["dds-output-shm", settings?.output_shm_kib]]) {
    const field = $(id);
    const value = Number.isInteger(kib) && kib >= 512 && kib <= 131072 ? kib : 0;
    field.value = String(value);
    if (field.selectedIndex === -1) { // Custom capacity requested via API.
      field.add(new Option(capacity(value), String(value), false, true));
    }
  }
  $("dds-statistics").checked = settings?.statistics === true;
}

export function renderDdsSettings(mode) {
  const external = mode === "h264" && $("h264-decoder").value === "external";
  const selection = mode === "h264" && Number($("h264-bandwidth").value) > 0 && $("h264-queue-policy").value !== "fifo";
  $("dds-selection-help").hidden = !selection;
  $("dds-player-shm").setAttribute("aria-describedby", selection ? "shm-help dds-selection-help" : "shm-help");
  $("dds-output-field").hidden = $("dds-output-help").hidden = mode === "raw";
  $("dds-output-label").textContent = mode === "delay" ? "遅延中継側" : external ? "外部デコーダー側" : "デコーダー側";
  $("dds-output-help").textContent = external
    ? "容量は受信コマンドに反映されます。変更後は新しいコマンドで外部デコーダーを起動してください。"
    : "SLAMへ生画像を送る各ノードに適用します。SLAM側の設定は変わりません。";
  $("dds-warning").hidden = !$("dds-statistics").checked;
}

function element(tag, text, css) {
  const el = document.createElement(tag);
  if (text !== undefined) el.textContent = text;
  if (css) el.className = css;
  return el;
}

const count = value => Number.isFinite(value) ? value.toLocaleString("ja-JP") : "—";

export function renderDdsResults(container, run, cameraName) {
  const config = run?.dds;
  const live = container.id === "dds-live";
  container.hidden = !config || (live && !config.statistics)
    || !(config.statistics || config.player_shm_kib || config.output_shm_kib);
  if (container.hidden) return;
  const history = run.dds_history;
  const thinning = run.mode === "h264" && run.h264?.bandwidth_kbps > 0
    && ["latest", "deadline"].includes(run.h264.queue_policy);
  const signature = JSON.stringify([run.run_id, config, history, run.state, thinning]);
  if (container.ddsSignature === signature) return;
  container.ddsSignature = signature;
  const output = run.mode === "delay" ? "中継" : run.h264?.decoder === "external" ? "外部復号コマンド" : "復号";
  const description = ["再生 " + capacity(config.player_shm_kib)];
  if (run.mode !== "raw") description.push(output + " " + capacity(config.output_shm_kib));
  description.push("統計収集 " + (config.statistics ? "ON" : "OFF"));
  container.replaceChildren(element("h4", config.statistics ? "DDS統計 · 画像の受信履歴" : "Fast DDS の設定"),
    element("p", "SHM · " + description.join("  /  "), "metrics-caption"));
  if (!config.statistics) return;
  if (!history || history.state === "error") {
    container.append(element("p", history?.error || "DDS統計を取得できていません。", "help-text dds-notice"));
    return;
  }
  const warn = new Set();
  if (thinning) warn.add("本計測の受信率はbagの予定枚数を基準にするため、圧縮前に間引いた画像も受信率の低下に含まれます。");
  const scroll = element("div", undefined, "metrics-scroll");
  scroll.tabIndex = 0;
  const table = element("table", undefined, "run-table");
  table.setAttribute("aria-label", "画像Readerの受信履歴");
  const head = table.createTHead().insertRow();
  for (const text of ["対象", "予定枚数", "受信枚数", "受信率"]) head.append(element("th", text));
  const body = table.createTBody();
  function row(label, data, total = false) {
    const tr = body.insertRow();
    if (total) tr.className = "dds-row-total";
    const name = element("th", label);
    name.scope = "row";
    if (data.target) name.title = data.target;
    tr.append(name, element("td", count(data.expected_frames)), element("td", count(data.received_frames)),
      element("td", Number.isFinite(data.reception_pct) ? data.reception_pct.toFixed(2) + "%" : "—"));
  }
  const showPrep = run.initial_pose_metrics?.sent_groups > 0;
  if (showPrep && history.preparation_total) row("初期定位 · 合計", history.preparation_total, true);
  const prepOnly = showPrep && !Object.keys(run.initial_pose_metrics?.main_first_stamps_ns || {}).length;
  const streams = prepOnly ? history.preparation_streams : history.streams;
  for (const stream of streams || []) {
    if (stream.readers?.length > 1) warn.add("複数の通信経路を検出したため、対象の受信枚数は合算しません。");
    else if (stream.received_frames == null) warn.add("統計の通知がないカメラがあります。SLAM側の統計設定と接続を確認してください。");
    else if (stream.expected_frames != null && stream.received_frames > stream.expected_frames) warn.add("受信枚数が予定を超えたため受信率を表示できません。");
    row(cameraName(stream.source), stream);
  }
  if (!prepOnly && history.total) row("本計測 · 合計", history.total, true);
  scroll.append(table);
  container.append(scroll);
  container.append(element("p", "受信枚数は画像がDDSの受信履歴に入った際の通知数です。区間完了後に予定枚数に対する割合を表示します。通知の欠落も含むため、SLAMの処理枚数とは異なります。", "help-text"));
  for (const text of warn) container.append(element("p", text, "help-text dds-notice"));
}
