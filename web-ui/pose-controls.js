// 初期定位待ち・ログ保存・計時で同じ姿勢トピックを使う。
const $ = id => document.getElementById(id);
const initialModes = {
  once: "各カメラの先頭画像を1枚ずつ送り、姿勢が届くまで待ちます。",
  repeat: "先頭の画像組を1秒ごとに新しい時刻で送ります。本計測も時刻をずらすので、元の時刻を使う外部IMUなどとの併用は避けてください。",
  advance: "先頭から2秒おきに実際の画像組を送ります。姿勢が届いたら最後に送った組の次から本計測を始めます。",
};
const stateLabels = {
  starting: "準備中", waiting: "初回姿勢を待機中", ready: "初回姿勢を受信",
  timeout: "タイムアウト", stopped: "待機を停止", error: "待機エラー",
};

export function usesPose({ initial_pose, timing }) {
  return Boolean(timing?.enabled || timing?.save_poses || (initial_pose?.mode && initial_pose.mode !== "off"));
}

export function renderPoseFields(activeTiming) {
  const mode = $("initial-pose-mode").value;
  const save = $("save-poses").checked;
  const timing = $("timing-enabled").checked;
  $("initial-pose-fields").hidden = mode === "off";
  $("initial-pose-help").textContent = initialModes[mode] || "";
  $("pose-log-help").hidden = !save;
  $("timing-fields").hidden = !save;
  $("timing-parameters").hidden = !timing;
  $("timing-tail-ms").closest("label").hidden = !save && !timing;
  if (!save) closePoseTopics();
  $("pose-guidance").hidden = !save && !timing && mode === "off";
  $("pose-current").hidden = save;
  const topic = $("timing-topic").value.trim();
  $("pose-topic-example").hidden = topic !== "/public_pose";
  if (!save && (timing || mode !== "off")) {
    const types = $("timing-message-type");
    const selected = activeTiming?.message_type || types.value;
    const type = Array.from(types.options).find(option => option.value === selected);
    const cameras = $("timing-reference-source");
    // The empty option selects the first enabled camera, not necessarily camera1.
    const source = activeTiming?.reference_source || cameras.value || cameras.options[1]?.value;
    const camera = Array.from(cameras.options).find(option => option.value === source);
    $("pose-current-topic").textContent = `${topic || "未設定"} · ${type?.text || selected}`;
    $("pose-current-source").textContent = camera?.text || source || "未選択";
  }
}

let queryId = 0;
export function closePoseTopics() {
  if ($("pose-topics").hidden) return;
  queryId++;
  $("pose-topics").hidden = true;
  $("pose-topics-button").setAttribute("aria-expanded", "false");
  $("pose-topics-button").textContent = "候補を表示";
}

export function setupPoseTopics(request) {
  const button = $("pose-topics-button");
  const message = $("pose-topics-message");
  const choices = $("pose-topic-choices");
  const input = $("timing-topic");
  button.addEventListener("click", async () => {
    if (!$("pose-topics").hidden) return closePoseTopics();
    const query = ++queryId;
    $("pose-topics").hidden = false;
    button.setAttribute("aria-expanded", "true");
    button.textContent = "候補を閉じる";
    choices.replaceChildren();
    message.textContent = "配信中のトピックを検索中…";
    try {
      const { topics, error } = await request("/api/pose-topics");
      if (query !== queryId) return;
      if (error) throw new Error(error);
      message.textContent = topics.length
        ? "候補を選ぶとメッセージ型も設定されます。"
        : "対応する配信が見つかりません。トピック名と型を直接指定できます。";
      for (const topic of topics) {
        const choice = document.createElement("button");
        choice.type = "button";
        choice.className = "mono";
        const type = document.createElement("small");
        type.textContent = topic.type;
        choice.append(topic.name, type);
        if (topic.publisher_count > 1) {
          const warning = document.createElement("small");
          warning.className = "pose-warning";
          warning.textContent = `同じ型の配信元が${topic.publisher_count}件あります。姿勢が混在します。`;
          choice.append(warning);
        }
        choice.addEventListener("click", () => {
          input.value = topic.name;
          $("timing-message-type").value = topic.message_type;
          closePoseTopics();
          input.dispatchEvent(new Event("input", { bubbles: true }));
          input.focus();
        });
        choices.append(choice);
      }
    } catch (error) {
      if (query === queryId) message.textContent = `${error.message} トピック名と型を直接指定できます。`;
    }
  });
}

export function renderPoseStatus(container, run) {
  const metrics = run?.initial_pose_metrics;
  const log = run?.pose_log;
  const rows = [];
  function row(text, className = "") {
    const p = document.createElement("p");
    p.className = className;
    p.textContent = text;
    rows.push(p);
  }
  if (run?.timing?.topic && usesPose(run)) {
    const type = Array.from($("timing-message-type").options).find(o => o.value === run.timing.message_type)?.text;
    row([run.timing.topic, type].filter(Boolean).join(" · "), "mono");
  }
  if (run?.initial_pose && run.initial_pose.mode !== "off" && metrics) {
    const label = Array.from($("initial-pose-mode").options).find(o => o.value === run.initial_pose.mode)?.text;
    const fields = [label, stateLabels[metrics.state]];
    if (Number.isFinite(metrics.wait_ms)) fields.push(`待ち時間 ${(metrics.wait_ms / 1000).toFixed(3)} 秒`);
    if (Number.isFinite(metrics.sent_groups)) fields.push(`準備画像 ${metrics.sent_groups} 組`);
    if (metrics.skipped_frames > 0) fields.push(`スキップ ${metrics.skipped_frames} 枚`);
    row(fields.filter(Boolean).join(" · "));
    if (metrics.error) row(metrics.error, "pose-error");
    if (metrics.state === "timeout" && Number.isFinite(log?.received)) {
      if (log.received === 0) {
        row("姿勢の受信は0件です。SLAMの画像受信と、姿勢トピックが配信ホストに届くかを個別に確認してください。", "pose-error");
        if (run.initial_pose.mode === "once") row("先頭の画像組は1回だけ送信し、再送していません。");
      } else {
        row(`姿勢を${log.received}件受信しましたが、待機中に準備画像に対応する有効な姿勢を確認できませんでした。基準カメラ、header.stamp、姿勢の値を確認してください。`, "pose-error");
      }
    }
  }
  if (run?.timing?.save_poses && log) {
    const saved = log.trajectory_file ? "本計測のTUM" : "TUM対象";
    row(`姿勢ログ · 受信 ${log.received ?? 0} 件 · ${saved} ${log.saved ?? 0} 件`);
    const path = log.trajectory_file || log.directory;
    if (path) row(path, "pose-file mono");
    if (run.state === "finished" && !log.saved && !log.error) {
      row("TUM対象の姿勢がありません。observations.csv の除外理由を確認してください。", "pose-error");
    }
  } else if (run?.initial_pose?.mode === "repeat" && log?.directory) {
    row(`${log.directory}/image_stamps.csv`, "pose-file mono");
  }
  if (log?.error) row(log.error, "pose-error");
  container.hidden = !rows.length;
  // 状態の再取得で保存先の文字列選択を解除しない。
  if (rows.length !== container.childElementCount || rows.some((p, i) => !p.isEqualNode(container.children[i]))) {
    container.replaceChildren(...rows);
  }
}
