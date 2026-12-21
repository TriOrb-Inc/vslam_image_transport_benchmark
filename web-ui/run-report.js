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
