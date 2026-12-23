import { renderRunMetrics, resetTimingCursor } from "./run-metrics.js?v=7";
import { closePoseTopics, renderPoseFields, renderPoseStatus, setupPoseTopics, usesPose } from "./pose-controls.js?v=4";
import { setupFilePicker, updateClearButton } from "./evaluation-files.js?v=2";
import { readRunReport, renderSavedEvaluations } from "./run-report.js?v=2";
import { ddsSettings, renderDdsResults, renderDdsSettings, restoreDds, setupDds } from "./dds-controls.js?v=2";

(() => {
  const $ = (id) => document.getElementById(id);
  const storageKey = "vslam-benchmark-settings-v1";
  const busyStates = new Set(["starting", "playing", "draining", "stopping"]);
  const modes = ["raw", "delay", "h264"];
  const topicPattern = /^\/[A-Za-z_][A-Za-z_0-9]*(?:\/[A-Za-z_][A-Za-z_0-9]*)*$/;
  const reservedTopics = ["/clock", "/rosout", "/parameter_events"];
  const modeLabels = Object.fromEntries(modes.map(mode => [mode, $(`tab-${mode}`).textContent]));
  const stateLabels = {
    idle: "待機中", starting: "配信準備中", playing: "配信中",
    draining: "残りの画像を送出中", stopping: "停止処理中", stopped: "停止済み", finished: "再生完了", error: "配信エラー",
  };
  const cards = new Map();
  let saved = readSaved();
  let bags = [];
  let status = { state: "idle", streams: [], logs: [], rate: 1, bag_id: null };
  let selectedBag = null;
  let mappingSettings = [];
  let selectedMode = "raw";
  let perTopicDelays = {};
  let receiverCommands = [];
  let receiverPending = false;
  let countersPending = false;
  let selectedReport = null;
  let reportRead = 0;
  let connected = false;
  let hostIp = "";
  let rosAvailable = false;
  let rosError = null;
  let loadingBags = false;
  let actionPending = false;
  let disposed = false;
  let statusTimer;
  let previewTimer;
  let lastLogs = "";

  function readSaved() {
    try {
      const data = JSON.parse(localStorage.getItem(storageKey) || "{}");
      return data && typeof data === "object" && !Array.isArray(data) ? data : {};
    } catch (_) { return {}; }
  }

  function currentSettings() {
    const wait = $("h264-max-wait-ms").valueAsNumber;
    return {
      mappings: mappingSettings.map(({ source, target, enabled }) => ({ source, target, enabled })),
      rate: Number($("playback-rate").value),
      publish_clock: $("publish-clock").checked,
      dds: ddsSettings(selectedMode),
      initial_pose: {
        mode: $("initial-pose-mode").value, timeout_sec: Number($("initial-pose-timeout-sec").value),
      },
      timing: {
        enabled: $("timing-enabled").checked, save_poses: $("save-poses").checked,
        topic: $("timing-topic").value.trim(),
        message_type: $("timing-message-type").value, reference_source: $("timing-reference-source").value,
        period_ms: Number($("timing-period-ms").value), threshold_ms: Number($("timing-threshold-ms").value),
        tail_ms: Number($("timing-tail-ms").value),
      },
      delay: {
        delay_ms: Number($("delay-ms").value), jitter_ms: Number($("jitter-ms").value),
        jitter_mode: $("jitter-mode").value,
        seed: Number($("delay-seed").value), per_topic_delay_ms: { ...perTopicDelays },
        queue_size: Number($("delay-queue-size").value), max_buffer_mb: Number($("delay-buffer-mb").value),
      },
      h264: {
        quality_mode: $("quality-mode").value, crf: Number($("h264-crf").value), qp: Number($("h264-qp").value),
        bitrate_kbps: Number($("h264-bitrate").value), gop_size: Number($("h264-gop").value),
        keyframe_mode: $("h264-keyframe-mode").value,
        bandwidth_kbps: Number($("h264-bandwidth").value), max_buffer_mb: Number($("h264-buffer-mb").value),
        queue_policy: $("h264-queue-policy").value, sync_cameras: $("h264-sync-cameras").checked,
        max_wait_ms: Number.isInteger(wait) && wait >= 1 && wait <= 30000 ? wait : 200,
        preset: $("h264-preset").value, decoder: $("h264-decoder").value,
      },
    };
  }

  function persist() {
    if (!selectedBag) return;
    if (!saved.bags || typeof saved.bags !== "object" || Array.isArray(saved.bags)) saved.bags = {};
    saved.selectedBag = selectedBag.id;
    const previous = saved.bags[selectedBag.id] || {};
    saved.bags[selectedBag.id] = { ...previous, mode: selectedMode,
      modes: { ...(previous.modes || {}), [selectedMode]: currentSettings() } };
    try { localStorage.setItem(storageKey, JSON.stringify(saved)); } catch (_) { /* Storage may be unavailable. */ }
  }

  function restoreSettings(settings = {}) {
    closePoseTopics();
    const stored = Array.isArray(settings.mappings) ? settings.mappings : [];
    mappingSettings = mappingsForBag(selectedBag, stored);
    const rate = Number(settings.rate);
    $("playback-rate").value = rate >= 0.1 && rate <= 4 ? rate : 1;
    $("publish-clock").checked = Boolean(settings.publish_clock);
    restoreDds(settings.dds);
    const delay = settings.delay || {};
    const h264 = settings.h264 || {};
    $("h264-sync-cameras").checked = h264.sync_cameras !== false;
    const timing = settings.timing || {};
    $("timing-enabled").checked = timing.enabled === true;
    $("save-poses").checked = timing.save_poses === true;
    renderTimingSources(timing.reference_source || "");
    const values = {
      "initial-pose-mode": settings.initial_pose?.mode || "off",
      "initial-pose-timeout-sec": settings.initial_pose?.timeout_sec ?? 90,
      "timing-topic": timing.topic ?? "/public_pose",
      "timing-message-type": timing.requested_message_type || timing.message_type || "auto",
      "timing-period-ms": timing.period_ms ?? 50, "timing-threshold-ms": timing.threshold_ms ?? 200,
      "timing-tail-ms": timing.tail_ms ?? 2000,
      "delay-ms": delay.delay_ms ?? 100, "jitter-ms": delay.jitter_ms ?? 0, "delay-seed": delay.seed ?? 1,
      "jitter-mode": delay.jitter_mode === "common" ? "common" : "independent",
      "delay-queue-size": delay.queue_size ?? 200, "delay-buffer-mb": delay.max_buffer_mb ?? 256,
      "quality-mode": ["crf", "qp", "bitrate"].includes(h264.quality_mode) ? h264.quality_mode : "crf",
      "h264-crf": h264.crf ?? 23, "h264-qp": h264.qp ?? 23, "h264-bitrate": h264.bitrate_kbps ?? 8000,
      "h264-gop": h264.gop_size ?? 20, "h264-preset": h264.preset || "veryfast",
      "h264-keyframe-mode": h264.keyframe_mode === "staggered" ? "staggered" : "aligned",
      "h264-queue-policy": ["deadline", "latest"].includes(h264.queue_policy) ? h264.queue_policy : "fifo",
      "h264-max-wait-ms": h264.max_wait_ms ?? 200,
      "h264-decoder": h264.decoder === "external" ? "external" : "local",
      "h264-bandwidth": h264.bandwidth_kbps ?? 0, "h264-buffer-mb": h264.max_buffer_mb ?? 256,
    };
    for (const [id, value] of Object.entries(values)) {
      $(id).value = value;
      $(id).setCustomValidity("");
    }
    if (!$("initial-pose-mode").value) $("initial-pose-mode").value = "off";
    if (!$("timing-message-type").value) $("timing-message-type").value = "auto";
    perTopicDelays = delay.per_topic_delay_ms && typeof delay.per_topic_delay_ms === "object" ? { ...delay.per_topic_delay_ms } : {};
    renderMode();
  }

  function activateMode(mode) {
    if (!modes.includes(mode) || isBusy() || actionPending || receiverPending || mode === selectedMode) return;
    persist();
    selectedMode = mode;
    receiverCommands = [];
    const bagSettings = selectedBag && saved.bags && saved.bags[selectedBag.id];
    restoreSettings(bagSettings && bagSettings.modes && bagSettings.modes[mode] || {});
    showNotice("action-error", null);
    renderMappings(); renderMonitor(); updateControls(); persist();
  }

  function renderMode() {
    for (const mode of modes) {
      const active = selectedMode === mode;
      $(`tab-${mode}`).setAttribute("aria-selected", String(active));
      $(`tab-${mode}`).tabIndex = active ? 0 : -1;
      if (mode !== "raw") $(`mode-panel-${mode}`).hidden = !active;
    }
    $("mode-panel").setAttribute("aria-labelledby", `tab-${selectedMode}`);
    $("mode-settings").hidden = selectedMode === "raw";
    const quality = $("quality-mode").value;
    for (const name of ["crf", "qp", "bitrate"]) $(`${name}-field`).hidden = quality !== name;
    const gop = Number($("h264-gop").value);
    const validGop = Number.isInteger(gop) && gop >= 1 && gop <= 300;
    const staggered = $("h264-keyframe-mode").value === "staggered";
    $("gop-help").textContent = !validGop ? "Iフレーム間隔は1〜300で指定します。"
      : gop === 1 ? "すべてIフレーム。P・Bフレームは使用しません。"
      : `Iフレーム1枚 + Pフレーム${staggered ? "最大" : ""}${gop - 1}枚。Bフレームは使用しません。`;
    const diagram = $("gop-diagram");
    diagram.replaceChildren();
    if (validGop) {
      diagram.append(create("span", "frame-i", "I"));
      for (let i = 1; i < Math.min(gop, 7); i++) diagram.append(create("span", "frame-p", "P"));
      if (gop > 7) diagram.append(create("span", "frame-more", `… ×${gop - 7}`));
      diagram.append(create("span", "frame-boundary", "→"), create("span", "frame-i", "I"));
    }
    for (const button of document.querySelectorAll("[data-gop]")) button.setAttribute("aria-pressed", String(Number(button.dataset.gop) === gop));
    renderKeyframePreview(validGop ? gop : 0, staggered);
    $("external-decoder-note").hidden = $("h264-decoder").value !== "external";
    $("prepare-receiver").hidden = $("h264-decoder").value !== "external";
    renderQueueSettings();
    renderPoseFields();
    renderDdsSettings(selectedMode);
    renderPerTopicDelays();
  }

  function renderQueueSettings() {
    const limited = Number($("h264-bandwidth").value) > 0;
    $("h264-buffer-field").hidden = $("h264-queue-settings").hidden = !limited;
    const policy = $("h264-queue-policy").value;
    $("h264-wait-field").hidden = policy !== "deadline";
    $("h264-sync-field").hidden = policy === "fifo" || streamList().length < 2;
    $("h264-preparation-help").hidden = policy === "fifo" || $("initial-pose-mode").value === "off";
    $("h264-raw-buffer-help").hidden = policy === "fifo";
    $("h264-queue-help").textContent = {
      fifo: "すべての画像を圧縮し、送信バッファに届いた順に送ります。帯域が不足すると送信待ちが長くなります。",
      deadline: "圧縮を待つ間に上限を超えた画像を破棄し、残った画像を古い順に圧縮します。",
      latest: "送信に空きができたとき、圧縮待ちの最新画像だけを選びます。すでに圧縮した画像は順に送ります。",
    }[policy];
  }

  function renderKeyframePreview(gop, staggered) {
    if (selectedMode !== "h264") return;
    const streams = streamList();
    const preview = $("keyframe-preview");
    preview.hidden = !staggered || gop < 2 || streams.length < 2;
    $("keyframe-mode-help").textContent = !gop ? ""
      : gop === 1 ? "GOPが1のときは、どちらの配置でも全画像がIフレームになります。"
      : streams.length < 2 ? "複数のカメラを選ぶと、Iフレームの位置を分散できます。"
      : staggered ? "先頭は全カメラでIフレームです。次のIフレームからカメラごとに位置をずらします。"
      : "全カメラで同じフレーム番号をIフレームにします。";
    if (preview.hidden) return;
    const positions = $("keyframe-positions");
    const cameraName = cameraNamesFor(selectedBag);
    positions.replaceChildren();
    streams.forEach(({ source }, index) => {
      // 配信するカメラだけをリクエスト順に数え、先頭の共通Iフレームを含める。
      const next = Math.floor(index * gop / streams.length) || gop;
      positions.append(create("dt", "", cameraName(source)), create("dd", "", `0, ${next}, ${next + gop} …`));
    });
    $("keyframe-overlap").hidden = gop >= streams.length;
  }

  function renderTimingSources(reference = $("timing-reference-source").value) {
    const select = $("timing-reference-source");
    const active = mappingSettings.filter((item) => item.enabled);
    const first = active.length ? `（${active[0].camera}）` : "";
    select.replaceChildren(new Option(`選択中の先頭カメラ${first}`, ""));
    active.forEach(({ source, camera }) => select.add(new Option(`${camera} · ${source}`, source)));
    select.value = active.some((mapping) => mapping.source === reference) ? reference : "";
  }

  function renderPerTopicDelays() {
    const container = $("per-topic-delays");
    container.replaceChildren();
    const enabled = mappingSettings.filter((mapping) => mapping.enabled);
    if (!enabled.length) container.append(create("p", "help-text", "配信するカメラを選択してください。"));
    enabled.forEach((mapping) => {
      const row = create("label", "per-topic-delay");
      const label = create("span", "");
      label.append(create("strong", "", mapping.camera), create("small", "mono", mapping.source));
      const unit = create("span", "input-with-unit");
      const input = create("input");
      input.type = "number"; input.min = "0"; input.max = "5000"; input.step = "1"; input.required = true;
      input.value = perTopicDelays[mapping.source] ?? 0;
      input.setAttribute("aria-label", `${mapping.camera} ${mapping.source} の追加遅延（ms）`);
      input.dataset.source = mapping.source;
      input.disabled = isBusy() || actionPending;
      input.addEventListener("input", () => {
        perTopicDelays[mapping.source] = Number(input.value);
        input.setCustomValidity("");
        $("jitter-ms").setCustomValidity("");
        persist();
      });
      unit.append(input, create("span", "", "ms"));
      row.append(label, unit); container.append(row);
    });
  }

  function create(tag, className, text) {
    const element = document.createElement(tag);
    if (className) element.className = className;
    if (text !== undefined) element.textContent = text;
    return element;
  }

  function showNotice(id, message) {
    const element = $(id);
    element.textContent = message || "";
    element.hidden = !message;
  }

  function errorText(error) {
    return error instanceof Error ? error.message : String(error);
  }

  async function request(path, options = {}) {
    const { timeoutMs = 10000, ...fetchOptions } = options;
    const controller = new AbortController();
    const timeout = window.setTimeout(() => controller.abort(), timeoutMs);
    try {
      const response = await fetch(path, {
        ...fetchOptions,
        headers: { "Content-Type": "application/json", ...fetchOptions.headers },
        signal: controller.signal,
        cache: "no-store",
      });
      const body = await response.json().catch(() => null);
      if (!response.ok) {
        const detail = body && body.detail;
        const message = typeof detail === "string" ? detail
          : Array.isArray(detail) ? detail.map((item) => item.msg || String(item)).join(" / ")
          : `API エラー (${response.status})`;
        throw new Error(message);
      }
      if (body === null) throw new Error("API から有効な応答を取得できませんでした。");
      return body;
    } catch (error) {
      if (error.name === "AbortError") throw new Error("API の応答がタイムアウトしました。");
      throw error;
    } finally {
      clearTimeout(timeout);
    }
  }

  function cameraNamesFor(bag, run) {
    const numbers = new Map((bag?.topics || []).map((topic, index) => [topic.name, topic.camera_number ?? index + 1]));
    // 保存済みの番号を優先する。旧結果では元のbag、なければ実験の全配信元の順を使う。
    (run?.streams || []).forEach(({ source }, index) => {
      numbers.set(source, run.camera_numbers?.[source] ?? numbers.get(source) ?? index + 1);
    });
    return (source) => numbers.has(source) ? `camera${numbers.get(source)}` : source;
  }

  function formatSize(value) {
    if (!Number.isFinite(value)) return "—";
    if (value < 1024) return `${value.toLocaleString("ja-JP")} B`;
    if (value < 1024 * 1024) return `${(value / 1024).toFixed(0)} KB`;
    if (value < 1024 * 1024 * 1024) return `${(value / (1024 * 1024)).toFixed(1)} MB`;
    return `${(value / (1024 * 1024 * 1024)).toFixed(2)} GB`;
  }

  function isBusy() { return busyStates.has(status.state); }

  function syncRunningSettings() {
    if (!isBusy() || !selectedBag || status.bag_id !== selectedBag.id) return;
    if (modes.includes(status.mode)) selectedMode = status.mode;
    const current = currentSettings();
    const streams = Array.isArray(status.streams) ? status.streams : [];
    const timing = usesPose(status) ? { ...status.timing } : { ...current.timing, enabled: false, save_poses: false };
    if (!timing.enabled) {
      timing.period_ms = current.timing.period_ms;
      timing.threshold_ms = current.timing.threshold_ms;
      if (!timing.save_poses) timing.tail_ms = current.timing.tail_ms;
    }
    // サーバーでは先頭カメラの指定を具体的なトピック名に解決する。選択方法は保持する。
    if (!current.timing.reference_source && timing.reference_source === streams[0]?.source) timing.reference_source = "";
    const h264 = { ...(status.h264 || current.h264) };
    if (!h264.bandwidth_kbps) h264.queue_policy = current.h264.queue_policy;
    restoreSettings({ ...current, delay: status.delay || current.delay, h264,
      timing, initial_pose: status.initial_pose?.mode && status.initial_pose.mode !== "off"
        ? status.initial_pose : { ...current.initial_pose, mode: "off" },
      dds: status.dds, rate: status.rate, publish_clock: status.publish_clock });
    if (streams.length) {
      let changed = false;
      for (const mapping of mappingSettings) {
        const stream = streams.find((item) => item.source === mapping.source);
        const enabled = Boolean(stream);
        const target = stream ? targetOverride(stream.source, stream.target) : mapping.target;
        changed = changed || mapping.enabled !== enabled || mapping.target !== target;
        mapping.enabled = enabled;
        mapping.target = target;
      }
      if (changed) { renderMappings(); renderPerTopicDelays(); }
      renderTimingSources(timing.reference_source);
      renderPoseFields(status.timing);
    }
    if (Number.isFinite(status.rate)) $("playback-rate").value = status.rate;
    if (typeof status.publish_clock === "boolean") $("publish-clock").checked = status.publish_clock;
    if (status.transport && Array.isArray(status.transport.receiver_commands)) receiverCommands = status.transport.receiver_commands;
    persist();
  }

  // 旧設定では変換しない配信先にも配信元と同じ名前が保存されている。
  function targetOverride(source, target) {
    return typeof target === "string" && target.trim() !== source ? target : "";
  }

  function outputTopic(mapping) {
    return mapping.target.trim() || mapping.source;
  }

  function mappingsForBag(bag, stored = []) {
    const cameraName = cameraNamesFor(bag);
    return (bag?.topics || []).map((topic) => {
      const item = stored.find(candidate => candidate?.source === topic.name);
      return {
        camera: cameraName(topic.name), source: topic.name, type: topic.type,
        enabled: item?.enabled !== false,
        target: targetOverride(topic.name, item?.target),
      };
    });
  }

  function activateBag(id, preserve = false) {
    const previousId = selectedBag && selectedBag.id;
    selectedBag = bags.find((bag) => bag.id === id) || null;
    $("bag-select").value = selectedBag ? selectedBag.id : "";
    const path = selectedBag ? `assets/${selectedBag.id}` : "assets/";
    $("bag-path").textContent = path;
    $("bag-path").title = path;
    $("bag-select").title = path;
    if (!selectedBag) {
      mappingSettings = [];
      $("bag-duration").textContent = "—";
      $("bag-frames").textContent = "—";
      $("bag-size").textContent = "—";
      showNotice("bag-message", "assets 内に対応する rosbag が見つかりません。ファイルを追加して再読み込みしてください。");
    } else {
      const settings = saved.bags && saved.bags[selectedBag.id];
      if (preserve && previousId === selectedBag.id) {
        mappingSettings = mappingsForBag(selectedBag, mappingSettings);
      } else {
        selectedMode = settings && modes.includes(settings.mode) ? settings.mode : "raw";
        receiverCommands = [];
        restoreSettings(settings && settings.modes && settings.modes[selectedMode] || settings || {});
      }
      $("bag-duration").textContent = Number.isFinite(selectedBag.duration_sec) ? `${selectedBag.duration_sec.toFixed(2)} s` : "—";
      const frames = (selectedBag.topics || []).reduce((sum, topic) => sum + (topic.message_count || 0), 0);
      $("bag-frames").textContent = frames.toLocaleString("ja-JP");
      $("bag-size").textContent = formatSize(selectedBag.size_bytes);
      showNotice("bag-message", selectedBag.error ? `読み込みエラー: ${selectedBag.error}` : null);
    }
    renderMappings();
    renderTimingSources();
    renderMode();
    renderMonitor();
    updateControls();
    persist();
  }

  function renderMappings() {
    const container = $("mappings");
    container.replaceChildren();
    if (!mappingSettings.length) {
      container.append(create("p", "empty-text", selectedBag ? "配信できる画像トピックがありません。" : "rosbag を選択してください。"));
      return;
    }
    mappingSettings.forEach((mapping, index) => {
      const row = create("div", `mapping-item${mapping.enabled ? "" : " is-disabled"}`);
      const top = create("div", "mapping-top");
      const label = create("label", "mapping-label");
      const checkbox = create("input");
      checkbox.type = "checkbox";
      checkbox.checked = mapping.enabled;
      checkbox.dataset.mappingIndex = index;
      checkbox.setAttribute("aria-label", `${mapping.camera} ${mapping.source} を配信`);
      label.append(checkbox, create("span", "", mapping.camera));
      top.append(label, create("span", "mapping-type", mapping.type === "sensor_msgs/msg/CompressedImage" ? "COMPRESSED" : "IMAGE"));
      const source = create("p", "mapping-source");
      source.append(create("span", "", "SOURCE"), document.createTextNode(mapping.source));
      const targetLabel = create("label", "mapping-target-label", "配信先トピック");
      targetLabel.htmlFor = `target-${index}`;
      const input = create("input", "mapping-target");
      input.id = `target-${index}`;
      input.type = "text";
      input.value = mapping.target;
      input.setAttribute("aria-describedby", "mapping-help");
      input.spellcheck = false;
      input.autocomplete = "off";
      input.setAttribute("autocapitalize", "off");
      input.dataset.mappingIndex = index;
      input.placeholder = "-";
      input.addEventListener("input", () => {
        mapping.target = input.value;
        input.setCustomValidity("");
        receiverCommands = [];
        persist();
        renderMonitor();
        updateControls();
      });
      checkbox.addEventListener("change", () => {
        mapping.enabled = checkbox.checked;
        row.classList.toggle("is-disabled", !mapping.enabled);
        renderTimingSources();
        persist();
        receiverCommands = [];
        renderMode();
        renderMonitor();
        updateControls();
      });
      row.append(top, source, targetLabel, input);
      container.append(row);
    });
  }

  async function loadBags() {
    if (loadingBags) return;
    loadingBags = true;
    updateControls();
    try {
      const result = await request("/api/bags");
      bags = Array.isArray(result.bags) ? result.bags : [];
      rosAvailable = result.ros_available === true;
      rosError = result.ros_error;
      const select = $("bag-select");
      select.replaceChildren();
      if (!bags.length) {
        const option = create("option", "", "rosbag が見つかりません");
        option.value = "";
        select.append(option);
      }
      bags.forEach((bag) => {
        const option = create("option", "", bag.name || bag.id);
        option.value = bag.id;
        select.append(option);
      });
      const requested = isBusy() && status.bag_id ? status.bag_id : (selectedBag && selectedBag.id) || saved.selectedBag;
      const next = bags.find((bag) => bag.id === requested) || bags[0];
      activateBag(next && next.id, true);
      syncRunningSettings();
      showNotice("ros-warning", rosAvailable ? null : rosError || "ROS 2 が利用できません。ROS 2 Jazzy の Docker コンテナから起動してください。");
      showNotice("action-error", null);
    } catch (error) {
      showNotice("action-error", `rosbag 一覧を読み込めませんでした。${errorText(error)}`);
      if (!bags.length) {
        $("bag-select").replaceChildren(create("option", "", "一覧を取得できません"));
        showNotice("bag-message", "API の接続を確認し、再読み込みしてください。");
      }
    } finally {
      loadingBags = false;
      updateControls();
    }
  }

  function updateControls() {
    const locked = isBusy() || actionPending || receiverPending || countersPending;
    if (locked) closePoseTopics();
    $("bag-select").disabled = locked || loadingBags || !bags.length;
    $("refresh-bags").disabled = locked || loadingBags;
    $("reset-mappings").disabled = locked || !mappingSettings.length;
    for (const checkbox of $("mappings").querySelectorAll("input[type=checkbox]")) checkbox.disabled = locked;
    for (const input of $("mappings").querySelectorAll("input[type=text]")) {
      input.disabled = locked || !mappingSettings[Number(input.dataset.mappingIndex)].enabled;
    }
    for (const id of ["playback-rate", "publish-clock"]) $(id).disabled = locked;
    for (const tab of document.querySelectorAll("[data-mode]")) tab.disabled = locked;
    for (const control of document.querySelectorAll(".experiment-settings :is(input, select, button)")) {
      control.disabled = locked || Boolean(control.closest(".experiment-settings [hidden]"));
    }
    $("prepare-receiver").disabled = locked || receiverPending || !connected || !selectedBag;
    const writable = canAttachCounters();
    $("counter-file").disabled = locked || !connected || !writable;
    $("counter-picker").hidden = $("counter-help").hidden = !writable;
    const enabled = mappingSettings.filter((mapping) => mapping.enabled);
    const invalidType = selectedMode !== "raw" && enabled.some((mapping) => mapping.type !== "sensor_msgs/msg/Image");
    $("play").disabled = locked || !connected || !rosAvailable || !selectedBag || Boolean(selectedBag.error) || !enabled.length || invalidType;
    $("stop").disabled = !connected || !isBusy() || status.state === "stopping" || actionPending;
    $("play").querySelector("span").textContent = status.state === "starting" ? "準備中…" : status.state === "playing" ? "配信中" : "配信開始";
    showNotice("action-hint", !connected ? "API に接続すると操作できます。"
      : !rosAvailable ? "配信には ROS 2 Jazzy の実行環境が必要です。"
      : receiverPending ? "受信コマンドを準備しています。"
      : locked ? "配信設定の変更は停止後に行えます。"
      : !selectedBag ? "再生する rosbag を選択してください。"
      : selectedBag.error ? "rosbag の読み込みエラーを確認してください。"
      : !enabled.length ? "配信する画像トピックを1つ以上選択してください。"
      : invalidType ? "遅延配信・H.264配信ではraw Imageのトピックを選択してください。"
      : null);
  }

  function streamList() {
    const measured = matchesRun() ? status.streams || [] : [];
    if (isBusy() && measured.length) return measured;
    return mappingSettings.filter((mapping) => mapping.enabled).map((mapping) => {
      const target = outputTopic(mapping);
      return measured.find(item => item.source === mapping.source && item.target === target)
        || { source: mapping.source, target, received_frames: 0, preview_available: false };
    });
  }

  function externalDecoder() {
    return selectedMode === "h264" && $("h264-decoder").value === "external";
  }

  function matchesRun() {
    return selectedBag && status.bag_id === selectedBag.id && (status.mode || "raw") === selectedMode
      && (selectedMode !== "h264" || externalDecoder() === (status.h264?.decoder === "external"));
  }

  function cardKey(stream) {
    return JSON.stringify([selectedBag?.id, selectedMode, externalDecoder(), stream.source, stream.target]);
  }

  function createCard(stream) {
    const root = create("article", "preview-card");
    const heading = create("div", "preview-card-heading");
    const label = create("span", "preview-source-label", "Image source topic");
    const title = create("h4", "", stream.source);
    const state = create("span", "preview-state", "画像待機中");
    heading.append(label, title, state);
    const viewport = create("div", "preview-viewport");
    const placeholder = create("div", "preview-placeholder");
    const icon = document.createElementNS("http://www.w3.org/2000/svg", "svg");
    icon.setAttribute("viewBox", "0 0 32 32");
    icon.setAttribute("fill", "none");
    icon.setAttribute("stroke", "currentColor");
    icon.setAttribute("aria-hidden", "true");
    const rect = document.createElementNS("http://www.w3.org/2000/svg", "rect");
    for (const [key, value] of Object.entries({ x: 3, y: 6, width: 26, height: 20, rx: 3 })) rect.setAttribute(key, value);
    const circle = document.createElementNS("http://www.w3.org/2000/svg", "circle");
    for (const [key, value] of Object.entries({ cx: 16, cy: 16, r: 6 })) circle.setAttribute(key, value);
    icon.append(rect, circle);
    const placeholderText = create("span", "", "配信開始後に画像を表示");
    placeholder.append(icon, placeholderText);
    const image = create("img");
    image.alt = `${stream.source}の配信画像`;
    image.hidden = true;
    const overlay = create("span", "preview-overlay");
    overlay.hidden = true;
    viewport.append(placeholder, image, overlay);
    const info = create("div", "preview-info");
    const topics = create("p", "preview-topics");
    topics.append("topic : ", create("span", "", stream.target || "配信先未設定"));
    topics.title = topics.textContent;
    const details = create("div", "preview-details");
    const resolution = create("span", "", "— × — / —");
    const count = create("span", "", "0 frames");
    details.append(resolution, count);
    const error = create("p", "preview-error");
    error.hidden = true;
    info.append(topics, details, error);
    root.append(heading, viewport, info);
    return { root, state, image, overlay, placeholder, placeholderText, resolution, count, error,
      stream, url: null, loading: false, controller: null, lastSignature: null, removed: false };
  }

  function removeCard(card) {
    card.removed = true;
    if (card.controller) card.controller.abort();
    if (card.url) URL.revokeObjectURL(card.url);
    card.root.remove();
  }

  function renderMonitor() {
    const streams = streamList();
    $("stream-count").textContent = streams.length;
    // Older external-decoder reports used zero even though there was no preview subscriber.
    const preview = !externalDecoder() && !(matchesRun() && status.preview_enabled === false);
    const received = $("received-count");
    if (preview && streams.every(stream => Number.isFinite(stream.received_frames))) {
      const total = streams.reduce((sum, stream) => sum + stream.received_frames, 0);
      received.replaceChildren(document.createTextNode(total.toLocaleString("ja-JP")), create("span", "", "枚"));
    } else {
      received.textContent = "—";
    }
    const rate = isBusy() ? status.rate : Number($("playback-rate").value);
    $("current-rate").replaceChildren(document.createTextNode((Number(rate) || 1).toFixed(1)), create("span", "", "×"));
    const badge = $("playback-state");
    badge.className = `state-badge ${status.state}`;
    const stateLabel = !connected ? "接続待機中"
      : status.state === "playing" && status.initial_pose_metrics?.state === "waiting" ? "初回姿勢を待機中"
      : status.state === "draining" && (status.timing?.enabled || status.timing?.save_poses)
      ? "残りの画像・姿勢を待機中" : stateLabels[status.state] || status.state;
    badge.textContent = `status:${stateLabel}`;
    renderPoseStatus($("pose-status"), matchesRun() ? status : null);
    renderDdsResults($("dds-live"), matchesRun() ? status : null, cameraNamesFor(selectedBag, status));
    $("nav-playback").classList.toggle("running", connected && isBusy());
    const activeKeys = new Set(streams.map(cardKey));
    const recorded = new Map((selectedBag?.topics || []).map(topic => [topic.name, topic]));
    for (const [key, card] of cards) {
      if (!activeKeys.has(key)) { removeCard(card); cards.delete(key); }
    }
    const grid = $("previews");
    const empty = grid.querySelector(".preview-empty");
    if (streams.length && empty) empty.remove();
    if (!streams.length && !empty) {
      const block = create("div", "preview-empty");
      block.append(create("h4", "", "配信する画像を選択"), create("p", "", "rosbag と画像トピックを選択すると、ここにプレビューが表示されます。"));
      grid.append(block);
    }
    streams.forEach((stream, index) => {
      const key = cardKey(stream);
      let card = cards.get(key);
      if (!card) {
        card = createCard(stream);
        cards.set(key, card);
        grid.insertBefore(card.root, grid.children[index] || null);
      }
      card.stream = stream;
      const live = connected && isBusy() && status.state !== "stopping" && stream.preview_available && preview;
      card.state.textContent = !connected && card.url ? "接続切断 · 最終フレーム"
        : !preview ? "プレビュー対象外" : live ? "受信中" : card.url ? "最終フレーム" : "画像待機中";
      card.state.classList.toggle("live", Boolean(live));
      card.placeholderText.textContent = !preview ? "復号した画像は受信側で確認してください。"
        : isBusy() ? "配信先トピックの画像を待機中…" : "配信開始後に画像を表示";
      if (!preview) { card.image.hidden = true; card.overlay.hidden = true; card.placeholder.hidden = false; }
      else if (card.url) { card.image.hidden = false; card.overlay.hidden = false; card.placeholder.hidden = true; }
      const topic = recorded.get(stream.source);
      const width = stream.width || topic?.width;
      const height = stream.height || topic?.height;
      let encoding = stream.encoding || topic?.encoding;
      if (topic?.type === "sensor_msgs/msg/CompressedImage" && stream.encoding) {
        // CompressedImage.format は元の encoding と圧縮方式を含む場合がある。
        const [original, codec] = stream.encoding.split(";", 2);
        encoding = (codec && original.trim()) || topic.encoding || stream.encoding;
      }
      card.resolution.textContent = `${width || "—"} × ${height || "—"} / ${encoding || "—"}`;
      card.resolution.title = stream.width && stream.height ? "受信画像の解像度と形式"
        : width && height ? "rosbag の先頭画像の解像度と形式" : "画像情報を取得できません";
      card.count.textContent = preview && Number.isFinite(stream.received_frames)
        ? `${stream.received_frames.toLocaleString("ja-JP")} frames` : "—";
      card.overlay.textContent = typeof stream.stamp_sec === "number" ? `STAMP ${stream.stamp_sec.toFixed(3)}` : "RECORDED IMAGE";
      card.error.textContent = stream.preview_error ? `プレビュー: ${stream.preview_error}` : "";
      card.error.hidden = !stream.preview_error;
    });
    const logLines = Array.isArray(status.logs) ? status.logs : [];
    const text = logLines.join("\n");
    if (text !== lastLogs) {
      const logs = $("logs");
      const atBottom = logs.scrollHeight - logs.clientHeight - logs.scrollTop < 30;
      logs.textContent = text || "ログはまだありません。";
      if (atBottom) logs.scrollTop = logs.scrollHeight;
      lastLogs = text;
    }
    $("log-count").textContent = `${logLines.length} LINES`;
    renderReceiverInstructions();
    const saveError = status.result_save_error || "";
    if ($("run-save-error").textContent !== saveError) showNotice("run-save-error", saveError);
    // 配信中の更新で読み込み済みの実験結果を置き換えない。
    if (!selectedReport) renderRunResults(isBusy() ? status : null);
  }

  function describeRun({ mode, delay, h264, streams }, cameraName) {
    if (mode === "delay") {
      if (delay.dispatch_mode === "immediate") return `${modeLabels.delay} · 即時中継`;
      const extra = delay.per_topic_delay_ms || {};
      let summary = `${modeLabels.delay} · ${delay.delay_ms} ms${delay.jitter_ms ? ` ± ${delay.jitter_ms} ms` : "（固定）"}`;
      if (delay.jitter_ms) summary += delay.jitter_mode === "common" ? "（同じ撮影時刻で共通）" : "（カメラごとに独立）";
      const overrides = streams.filter(item => extra[item.source] > 0);
      if (overrides.length) summary += ` · ${overrides.map(item => `${cameraName(item.source)} +${extra[item.source]} ms`).join(" / ")}`;
      return summary;
    }
    if (mode === "h264") {
      const quality = h264.quality_mode === "bitrate" ? `${h264.bitrate_kbps} kbps/カメラ` : `${h264.quality_mode.toUpperCase()} ${h264[h264.quality_mode]}`;
      const staggered = h264.keyframe_mode === "staggered";
      const gop = h264.gop_size === 1 ? "全Iフレーム" : `GOP ${h264.gop_size}（I + ${staggered ? "最大" : ""}${h264.gop_size - 1} P）`;
      const placement = staggered ? "均等に分散" : "同時";
      const decoder = h264.decoder === "external" ? "外部デコーダー" : "配信ホストで復号";
      const selection = h264.queue_policy === "deadline" ? `圧縮前の待ち時間上限 ${h264.max_wait_ms} ms`
        : h264.queue_policy === "latest" ? "最新画像を優先" : "";
      const sync = streams.length > 1 && selection ? (h264.sync_cameras === false ? " · カメラ別" : " · 同期組単位") : "";
      const limit = h264.bandwidth_kbps
        ? `合計上限 ${h264.bandwidth_kbps.toLocaleString("ja-JP")} kbps · ${selection || "順次配信（FIFO）"}${sync}`
        : "帯域制限なし";
      return `${modeLabels.h264} · ${quality} · ${gop} · キーフレーム配置 ${placement} · ${decoder} · ${limit}`;
    }
    return `${modeLabels.raw} · 元画像をそのまま配信`;
  }

  function renderReceiverInstructions() {
    const external = externalDecoder();
    const commands = isBusy() && matchesRun() && Array.isArray(status.transport?.receiver_commands)
      ? status.transport.receiver_commands : receiverCommands;
    $("receiver-instructions").hidden = !external || !commands.length;
    $("receiver-command").textContent = commands.join("\n\n");
  }

  function canAttachCounters() {
    return selectedReport?.source === "host" && selectedReport.run.run_id === status.run_id
      && (status.result_file?.endsWith("/runs/" + selectedReport.name)
          || status.result_file === "runs/" + selectedReport.name)
      && ["finished", "stopped"].includes(status.state);
  }

  function selectReport(report) {
    selectedReport = report;
    const list = $("run-list");
    list.replaceChildren();
    showNotice("counter-message", null);
    showNotice("run-file-error", null);
    resetTimingCursor();
    if (report) {
      const { name, source, run } = report;
      const item = create("div", "trajectory-item");
      const info = create("div", "", name);
      const time = Date.parse(run.started_at);
      const origin = source === "host" ? "ホスト" : "クライアント";
      info.append(create("small", "", Number.isFinite(time) ? origin + " · " + new Date(time).toLocaleString("ja-JP") : origin));
      const remove = create("button", "icon-button", "×");
      remove.type = "button";
      remove.setAttribute("aria-label", name + " を解除");
      remove.onclick = clearReport;
      item.append(info, remove);
      list.append(item);
    }
    renderRunResults(report?.run ?? (isBusy() ? status : null));
    updateControls();
    updateClearButton();
  }

  function clearReport() {
    reportRead++;
    selectReport(null);
  }

  async function loadReport([file], source) {
    const read = ++reportRead;
    try {
      const run = await readRunReport(file);
      if (read === reportRead) selectReport({ run, source, name: file.name });
    } catch (error) {
      if (read === reportRead) throw error;
    }
  }

  document.addEventListener("evaluation-saved", ({ detail: saved }) => {
    const run = selectedReport?.run;
    if (selectedReport?.source !== "host" || run.run_id !== saved.run_id
        || saved.report_file !== "result/runs/" + selectedReport.name) return;
    const history = run.evaluations ??= [];
    const index = history.findIndex(item => item.evaluation_id === saved.evaluation_id);
    if (index === -1) history.push(saved);
    else history[index] = saved;
    renderSavedEvaluations(run);
  });

  function renderRunResults(run) {
    const results = $("run-results");
    results.hidden = !run?.run_id;
    if (results.hidden) return;
    const cameraName = cameraNamesFor(bags.find(bag => bag.id === run.bag_id), run);
    const summary = describeRun(run, cameraName);
    $("run-heading").textContent = selectedReport ? "実験結果"
      : run.initial_pose_metrics?.state === "waiting" ? "初回姿勢待ち" : "計測中";
    $("run-description").textContent = `${run.bag_id} · ${summary} · ${run.rate}× · ${stateLabels[run.state] || run.state}`;
    renderPoseStatus($("run-pose-status"), run);
    renderSavedEvaluations(run);
    renderDdsResults($("dds-metrics"), run, cameraName);
    renderRunMetrics(run, cameraName, formatSize);
    const measured = run.transport?.streams || [];
    const metrics = $("transport-metrics");
    metrics.replaceChildren();
    $("transport-details").hidden = !measured.length;
    if (measured.length) {
      measured.forEach((stream) => {
        const inputStream = (run.streams || []).find((item) => item.source === stream.source && item.target === stream.target);
        const expected = inputStream && inputStream.expected_frames;
        const block = create("div", "transport-stream");
        block.append(create("strong", "", cameraName(stream.source || stream.target)));
        const stages = create("div", "transport-stages");
        for (const stage of ["selection", "sender", "bandwidth", "receiver"]) {
          const values = stream[stage];
          if (!values || typeof values !== "object") continue;
          const row = create("div", "transport-stage");
          const title = run.mode === "delay" ? "遅延ノード"
            : { selection: "圧縮前の画像選別", sender: "送信（エンコード）", bandwidth: "帯域制限", receiver: "受信（デコード）" }[stage];
          row.append(create("span", "stage-label", title));
          const counts = create("div", "transport-values");
          for (const [label, key] of [["入力", "received_frames"], ["送出", "published_frames"], ["破棄", "dropped_frames"], ["待機", "queued_frames"]]) {
            if (!Number.isFinite(values[key])) continue;
            const planned = stage === (stream.selection ? "selection" : "sender") && key === "received_frames" && Number.isFinite(expected)
              ? ` / bag予定 ${expected.toLocaleString("ja-JP")}枚` : "";
            counts.append(create("span", "", `${label} ${values[key].toLocaleString("ja-JP")}枚${planned}`));
          }
          if (run.mode === "h264" && stage === "sender") {
            if (Number.isInteger(stream.keyframe_offset)) counts.append(create("span", "", `Iフレームの位相 ${stream.keyframe_offset}フレーム`));
            if (Number.isFinite(values.keyframes)) counts.append(create("span", "", `I ${values.keyframes}枚`));
            if (Number.isFinite(values.pframes)) counts.append(create("span", "", `P ${values.pframes}枚`));
          }
          if (Number.isFinite(values.output_bytes)) counts.append(create("span", "", `送出 ${formatSize(values.output_bytes)}`));
          if (Number.isFinite(values.dropped_bytes)) counts.append(create("span", "", `破棄 ${formatSize(values.dropped_bytes)}`));
          row.append(counts);
          const durations = [values.duration_mean_ms, values.duration_p95_ms, values.duration_max_ms];
          if (durations.some(Number.isFinite)) {
            const times = durations.map((value) => Number.isFinite(value) ? value.toFixed(2) : "—").join(" / ");
            const label = stage === "selection" ? "圧縮前の待ち時間" : run.mode === "delay" ? "滞留" : "処理";
            row.append(create("p", "stage-duration", `${label} 平均 / p95※ / 最大 ${times} ms`));
          }
          if (values.error) row.append(create("p", "preview-error", values.error));
          stages.append(row);
        }
        if (!stages.childElementCount) stages.append(create("span", "help-text", "計測値を待機中…"));
        block.append(stages); metrics.append(block);
      });
      metrics.append(create("p", "metrics-caption", run.mode === "delay"
        ? "滞留時間は遅延ノードの受信から送出まで。SLAMの処理時間は含みません。"
        : run.h264?.decoder === "external"
        ? "配信側の処理時間を表示します。実回線の通信時間や外部での復号時間は含みません。外部デコーダーの件数は診断JSONから取り込むと「処理段階別のフレーム数」で確認できます。"
        : "処理時間は送受信ノードそれぞれの計測値です。撮影からSLAM出力までの遅延ではありません。"));
      metrics.append(create("p", "metrics-caption", "※p95は直近最大2,048件、平均・最大は実験全体の値です。自然終了後にbag予定枚数と入力枚数を比較すると、ノード受信前の欠落も確認できます。"));
    }
  }

  async function importCounters() {
    const picker = $("counter-file");
    const file = picker.files[0];
    picker.value = "";
    if (!file || picker.disabled || !canAttachCounters()) return;
    const report = selectedReport;
    const runId = report.run.run_id;
    countersPending = true;
    updateControls();
    const message = $("counter-message");
    message.className = "help-text";
    showNotice(message.id, "診断JSONを確認しています…");
    try {
      let counters;
      try { counters = JSON.parse(await file.text()); }
      catch { throw new Error("JSON形式のファイルを選択してください。"); }
      if (!counters || typeof counters !== "object" || Array.isArray(counters)) {
        throw new Error("診断項目と件数を含むJSONオブジェクトを指定してください。");
      }
      if (report !== selectedReport || !canAttachCounters()) return;
      const result = await request("/api/run-counters", {
        method: "POST", body: JSON.stringify({ run_id: runId, counters }),
      });
      if (report !== selectedReport || status.run_id !== runId) return;
      status = result;
      report.run = result;
      renderRunResults(result);
      renderMonitor();
      showNotice(message.id, result.result_save_error || `${file.name} の件数を反映しました。`);
    } catch (error) {
      if (report !== selectedReport || status.run_id !== runId) return;
      message.className = "preview-error";
      showNotice(message.id, `取り込みに失敗しました。${errorText(error)}`);
    } finally { countersPending = false; updateControls(); }
  }

  async function fetchPreview(card) {
    if (card.loading || card.removed || !card.stream.preview_available || !connected || document.hidden || $("playback-view").hidden) return;
    if (externalDecoder()) return;
    const signature = `${card.stream.received_frames}:${card.stream.last_received_at || ""}`;
    if (!isBusy() && card.lastSignature === signature) return;
    card.loading = true;
    const controller = new AbortController();
    card.controller = controller;
    const timeout = setTimeout(() => controller.abort(), 5000);
    try {
      const query = new URLSearchParams({ topic: card.stream.target, t: String(Date.now()) });
      const response = await fetch(`/api/preview?${query}`, { signal: controller.signal, cache: "no-store" });
      if (!response.ok) return;
      const blob = await response.blob();
      if (card.removed || disposed) return;
      const url = URL.createObjectURL(blob);
      const previousUrl = card.url;
      card.url = url;
      card.image.src = url;
      card.image.hidden = false;
      card.placeholder.hidden = true;
      card.overlay.hidden = false;
      card.lastSignature = signature;
      if (previousUrl) URL.revokeObjectURL(previousUrl);
    } catch (_) { /* Keep the last received frame while the status API reports connectivity. */ }
    finally {
      clearTimeout(timeout);
      card.loading = false;
      card.controller = null;
    }
  }

  function previewTick() {
    if (disposed) return;
    for (const card of cards.values()) fetchPreview(card);
    previewTimer = setTimeout(previewTick, 250);
  }

  function showConnection(online, address) {
    connected = online;
    if (online) hostIp = address || "";
    const label = online ? hostIp || "IP不明" : hostIp ? hostIp + "（未接続）" : "未接続";
    const text = $("connection-text");
    if (text.textContent === label) return;
    text.textContent = label;
    const indicator = $("connection");
    indicator.className = online ? "connection connected" : "connection disconnected";
    indicator.title = online ? "配信サーバーと通信中" : "配信サーバーとの通信が切れています";
    indicator.setAttribute("aria-label", `ホスト ${hostIp}　${indicator.title}`);
  }

  async function pollStatus() {
    if (disposed) return;
    try {
      const result = await request("/api/status");
      const wasConnected = connected;
      const wasBusy = isBusy();
      status = result;
      showConnection(true, result.host_ip);
      showNotice("connection-error", null);
      if (isBusy() && status.bag_id && (!selectedBag || selectedBag.id !== status.bag_id)) activateBag(status.bag_id);
      syncRunningSettings();
      // 外部から開始した試行の終了時は、次の配信に使うGUIのカメラ順に戻す。
      if (wasBusy && !isBusy() && selectedMode === "h264") renderMode();
      if (!wasConnected && !bags.length && !loadingBags) loadBags();
      if (status.error) showNotice("action-error", status.error);
    } catch (error) {
      showConnection(false);
      showNotice("connection-error", `API に接続できません。Docker コンテナの起動状態を確認してください。${errorText(error)}`);
    } finally {
      renderMonitor();
      updateControls();
      if (!disposed) statusTimer = setTimeout(pollStatus, 1000);
    }
  }

  function buildRequest() {
    if (!selectedBag) return null;
    const rateInput = $("playback-rate");
    if (!rateInput.checkValidity()) { rateInput.reportValidity(); return null; }
    $("jitter-ms").setCustomValidity("");
    $("timing-topic").setCustomValidity("");
    for (const input of document.querySelectorAll(".experiment-settings :is(input, select)")) {
      if (input.disabled) continue;
      if (!input.checkValidity()) { if (input.closest("details")) input.closest("details").open = true; input.reportValidity(); return null; }
    }
    const mappings = mappingSettings.filter(mapping => mapping.enabled)
      .map(mapping => ({ source: mapping.source, target: outputTopic(mapping) }));
    if (!mappings.length) { showNotice("action-error", "配信する画像トピックを1つ以上選択してください。"); return null; }
    const invalid = mappings.find((mapping) => !topicPattern.test(mapping.target));
    if (invalid) {
      showNotice("action-error", `配信先トピック「${invalid.target || "(空欄)"}」が無効です。/ で始まり、各要素を英字または _ から始めてください。`);
      $("mapping-panel").open = true;
      const index = mappingSettings.findIndex((mapping) => mapping.source === invalid.source);
      $(`target-${index}`).focus();
      return null;
    }
    if (new Set(mappings.map((mapping) => mapping.target)).size !== mappings.length) {
      $("mapping-panel").open = true;
      showNotice("action-error", "配信先トピックが重複しています。各画像に異なる宛先を指定してください。");
      return null;
    }
    const settings = currentSettings();
    if (!settings.h264.bandwidth_kbps) settings.h264.queue_policy = "fifo";
    const targets = mappings.map(({ target }) => target);
    const packets = selectedMode === "h264" ? targets.map((topic) => topic + "/ffmpeg") : [];
    if (targets.some((target) => reservedTopics.includes(target) || packets.includes(target))) {
      $("mapping-panel").open = true;
      showNotice("action-error", "ROS標準トピックやH.264の送信先と重ならない配信先にしてください。"); return null;
    }
    if (usesPose(settings)) {
      const topic = settings.timing.topic;
      const input = $("timing-topic");
      let error = "";
      if (!topicPattern.test(topic)) error = "姿勢トピックは / で始め、各要素の先頭を英字か _ にしてください。";
      else if ([...reservedTopics, ...targets, ...packets].includes(topic)) {
        error = "画像配信先、H.264の送信先、ROS標準トピックと異なる姿勢トピックを指定してください。";
      }
      if (error) {
        if (input.disabled) {
          showNotice("action-error", error + "「姿勢ログを保存」をオンにして修正できます。");
        } else {
          input.setCustomValidity(error);
          input.reportValidity();
        }
        return null;
      }
    }
    if (selectedMode !== "raw" && mappingSettings.some((item) => item.enabled && item.type !== "sensor_msgs/msg/Image")) {
      showNotice("action-error", "遅延配信・H.264配信ではraw Imageのトピックを選択してください。"); return null;
    }
    settings.delay.per_topic_delay_ms = Object.fromEntries(mappings.map((mapping) => [mapping.source, Number(perTopicDelays[mapping.source]) || 0]));
    if (selectedMode === "delay" && mappings.some((mapping) => settings.delay.delay_ms + settings.delay.per_topic_delay_ms[mapping.source] < settings.delay.jitter_ms)) {
      const input = $("jitter-ms");
      input.setCustomValidity("揺らぎは各カメラの基本遅延＋追加遅延以下にしてください。"); input.reportValidity(); return null;
    }
    // 入力途中で帯域や品質モードを切り替えた場合、非表示の無効値はAPIの既定値に任せる。
    for (const [id, key] of [["h264-buffer-mb", "max_buffer_mb"], ["h264-qp", "qp"], ["h264-crf", "crf"], ["h264-bitrate", "bitrate_kbps"]]) {
      const field = $(id);
      if (field.disabled && (!field.value || !field.validity.valid)) delete settings.h264[key];
    }
    const timing = usesPose(settings) ? settings.timing : { enabled: false };
    if (!timing.enabled) {
      delete timing.period_ms;
      delete timing.threshold_ms;
      if (!timing.save_poses) delete timing.tail_ms;
    }
    return { bag_id: selectedBag.id, mappings, mode: selectedMode, rate: settings.rate,
      publish_clock: settings.publish_clock, delay: settings.delay, h264: settings.h264, dds: settings.dds,
      initial_pose: settings.initial_pose.mode === "off" ? { mode: "off" } : settings.initial_pose, timing };
  }

  async function prepareReceiver() {
    if (receiverPending || isBusy() || actionPending) return;
    showNotice("action-error", null);
    const body = buildRequest();
    if (!body) return;
    receiverPending = true; updateControls();
    try {
      const response = await request("/api/receiver-config", { method: "POST", body: JSON.stringify(body) });
      receiverCommands = Array.isArray(response.receiver_commands) ? response.receiver_commands : [];
      renderReceiverInstructions();
      $("receiver-instructions").open = true;
      $("receiver-instructions").scrollIntoView({ block: "nearest", behavior: "smooth" });
    } catch (error) { showNotice("action-error", `受信コマンドを取得できませんでした。${errorText(error)}`); }
    finally { receiverPending = false; updateControls(); }
  }

  async function play() {
    if (actionPending || isBusy() || !selectedBag) return;
    showNotice("action-error", null);
    const body = buildRequest();
    if (!body) return;
    actionPending = true;
    persist();
    updateControls();
    try {
      const result = await request("/api/play", { method: "POST", body: JSON.stringify(body), timeoutMs: 60000 });
      for (const card of cards.values()) removeCard(card);
      cards.clear();
      status = result && result.state ? result : { ...status, state: "starting", bag_id: selectedBag.id, streams: [] };
      renderMonitor();
    } catch (error) {
      showNotice("action-error", `配信を開始できませんでした。${errorText(error)}`);
    } finally { actionPending = false; updateControls(); }
  }

  async function stop() {
    if (actionPending || !isBusy()) return;
    actionPending = true;
    showNotice("action-error", null);
    updateControls();
    try {
      const result = await request("/api/stop", { method: "POST", body: "{}", timeoutMs: 60000 });
      status = result && result.state ? result : { ...status, state: "stopped" };
      if (!isBusy() && selectedMode === "h264") renderMode();
      renderMonitor();
    } catch (error) {
      showNotice("action-error", `配信を停止できませんでした。${errorText(error)}`);
    } finally { actionPending = false; updateControls(); }
  }

  $("bag-select").addEventListener("change", () => { showNotice("action-error", null); activateBag($("bag-select").value); });
  $("refresh-bags").addEventListener("click", loadBags);
  $("reset-mappings").addEventListener("click", () => {
    if (!selectedBag || isBusy()) return;
    showNotice("action-error", null);
    mappingSettings = mappingsForBag(selectedBag);
    receiverCommands = [];
    renderMappings(); renderTimingSources(); renderMode(); renderMonitor(); updateControls(); persist();
  });
  for (const mode of modes) {
    const tab = $(`tab-${mode}`);
    tab.addEventListener("click", () => activateMode(mode));
    tab.addEventListener("keydown", (event) => {
      if (isBusy() || actionPending) return;
      let next;
      const index = modes.indexOf(mode);
      if (event.key === "ArrowRight") next = modes[(index + 1) % modes.length];
      if (event.key === "ArrowLeft") next = modes[(index + modes.length - 1) % modes.length];
      if (event.key === "Home") next = modes[0];
      if (event.key === "End") next = modes[modes.length - 1];
      if (next) { event.preventDefault(); activateMode(next); $(`tab-${next}`).focus(); }
    });
  }
  for (const input of document.querySelectorAll(".experiment-settings :is(input, select)")) {
    input.addEventListener("input", () => {
      input.setCustomValidity(""); $("jitter-ms").setCustomValidity("");
      receiverCommands = [];
      renderMode(); updateControls(); persist(); renderMonitor();
    });
  }
  for (const button of document.querySelectorAll("[data-gop]")) {
    button.addEventListener("click", () => {
      $("h264-gop").value = button.dataset.gop;
      $("h264-gop").dispatchEvent(new Event("input", { bubbles: true }));
    });
  }
  $("prepare-receiver").addEventListener("click", prepareReceiver);
  setupPoseTopics(request);
  setupDds();
  setupFilePicker("run", loadReport);
  $("clear-files").addEventListener("click", clearReport);
  $("counter-file").addEventListener("change", importCounters);
  $("play").addEventListener("click", play);
  $("stop").addEventListener("click", stop);
  for (const id of ["playback-rate", "publish-clock"]) $(id).addEventListener("change", () => { persist(); renderMonitor(); });
  window.addEventListener("pagehide", () => {
    disposed = true;
    clearTimeout(statusTimer); clearTimeout(previewTimer);
    for (const card of cards.values()) removeCard(card);
  });
  window.addEventListener("pageshow", (event) => { if (event.persisted) window.location.reload(); });
  renderMode();
  loadBags();
  pollStatus();
  previewTick();
})();
