// 保存ファイルと /api/run-export は同じ形式。評価用のデータだけを保持する。
export async function readRunReport(file) {
  let data;
  try {
    if ((await file.slice(0, 1024).text()).includes("\0")) throw new Error();
    data = JSON.parse(await file.text());
  } catch {
    throw new Error("実験結果のJSONファイルを選択してください。");
  }
  const run = data?.run;
  const record = value => value && typeof value === "object" && !Array.isArray(value);
  const rows = (items, valid) => Array.isArray(items) && items.every(item => record(item) && valid(item));
  const invalid = new Error("実験結果の形式が正しくありません。配信時に保存されたJSONを選択してください。");
  if (data?.schema_version !== 1 || !record(run)
      || typeof run.run_id !== "string" || !run.run_id || typeof run.bag_id !== "string"
      || !Number.isFinite(run.rate) || typeof run.state !== "string"
      || !["raw", "delay", "h264"].includes(run.mode)
      || !rows(run.streams, item => typeof item.source === "string" && typeof item.target === "string")
      || (run.mode === "delay" && !Number.isFinite(run.delay?.delay_ms))
      || (run.mode === "h264" && !["crf", "qp", "bitrate"].includes(run.h264?.quality_mode))) {
    throw invalid;
  }
  if (!rows(run.frame_counts ?? [], item => rows(item.stages, stage => typeof stage.label === "string"))
      || !rows(run.evaluations ?? [], item => item.run_id === run.run_id && record(item.settings)
        && record(item.summary) && typeof item.evaluation_id === "string")
      || !rows(run.dds_history?.streams ?? [], item => typeof item.source === "string")
      || !rows(run.dds_history?.preparation_streams ?? [], item => typeof item.source === "string")
      || !rows(run.transport?.streams ?? [], item => typeof item.source === "string")
      || !rows(run.timing_metrics?.series ?? [], point => Number.isFinite(point.t_ms))) {
    throw invalid;
  }
  // フレーム単位の詳細とログはブラウザの集計表示には不要。
  delete run.frame_records;
  delete run.timing_trace;
  delete run.logs;
  return run;
}

// Display saved evaluations without requiring the original GT to be opened again.
export function renderSavedEvaluations(run) {
  const rows = document.getElementById("saved-evaluation-rows");
  rows.replaceChildren();
  document.getElementById("run-evaluations").hidden = !run.evaluations?.length;
  const alignment = { none: "なし", first: "先頭姿勢", se2: "SE(2)" };
  const units = { frames: "フレーム", meters: "m", degrees: "°" };
  const rmse = stat => Number.isFinite(stat?.rmse) ? stat.rmse.toFixed(4) : "—";
  for (const item of run.evaluations || []) {
    const { settings, summary } = item;
    const interval = settings.rpeMode === "time" ? settings.rpeDeltaMs + " ms"
      : settings.rpeDelta + " " + units[settings.rpeMode];
    const row = rows.insertRow();
    const gt = document.createElement("th");
    gt.scope = "row";
    gt.textContent = item.groundTruthName || "GT";
    gt.title = item.summary_file || item.evaluation_id;
    row.append(gt);
    for (const value of [alignment[settings.alignment] || "—", settings.maxGapMs + " ms", interval,
      rmse(summary.ate), rmse(summary.yaw), rmse(summary.rpe), rmse(summary.rpeYaw),
      summary.matched + " / " + summary.total]) {
      row.insertCell().textContent = value;
    }
  }
}
