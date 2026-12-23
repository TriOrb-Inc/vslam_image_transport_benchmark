// ホストの一覧から選んだファイルも、ブラウザで選んだファイルと同じ経路で解析する。
const $ = id => document.getElementById(id);
const dialog = $("host-picker");
const list = $("host-files");
const load = $("host-load");
const reload = $("host-refresh");
const dateFormat = new Intl.DateTimeFormat("ja-JP", { dateStyle: "medium", timeStyle: "medium" });

export function updateClearButton() {
  $("clear-files").disabled = !document.querySelector(".file-list:not(:empty), .trajectory-picker [role=alert]:not([hidden])");
}

async function getFileResponse(path, signal) {
  const response = await fetch(path, { signal, cache: "no-store" });
  if (!response.ok) {
    const body = await response.json().catch(() => null);
    throw new Error(body?.detail || "ホストから読み込めませんでした。");
  }
  return response;
}

function fileOption(file, multiple, linked) {
  const label = document.createElement("label");
  label.className = "host-file";
  const input = document.createElement("input");
  input.type = multiple ? "checkbox" : "radio";
  input.name = "host-file";
  input.value = file.name;
  const name = document.createElement("span");
  name.textContent = file.name;
  const details = document.createElement("small");
  const size = file.size_bytes < 1024 ** 2
    ? Math.ceil(file.size_bytes / 1024) + " KB" : (file.size_bytes / 1024 ** 2).toFixed(1) + " MB";
  details.textContent = "更新 " + dateFormat.format(new Date(file.modified_at)) + " · " + size;
  if (linked) details.append(" · 評価を自動保存");
  name.append(details);
  label.append(input, name);
  return label;
}

function openHostPicker(kind, multiple, select) {
  const path = "/api/evaluation-files/" + kind;
  const message = $("host-status");
  let controller;
  let runIds;
  const checked = () => [...list.querySelectorAll("input:checked")];
  function showSelection() {
    const count = checked().length;
    load.disabled = !count;
    message.classList.remove("preview-error");
    message.textContent = count ? count + " 件選択中" : multiple ? "複数選択できます。" : "ファイルを選択してください。";
  }
  function showError(error) {
    if (error.name === "AbortError") return;
    message.textContent = error.message;
    message.classList.add("preview-error");
  }
  async function refresh() {
    controller?.abort();
    controller = new AbortController();
    const { signal } = controller;
    list.replaceChildren();
    load.disabled = true;
    message.classList.remove("preview-error");
    message.textContent = "ファイルを検索中…";
    try {
      const response = await getFileResponse(path, signal);
      const { directory, files } = await response.json();
      if (signal.aborted) return;
      // 実験との対応はサーバーが確認した推定軌跡だけ。ファイル名からは推測しない。
      if (kind === "estimate") {
        runIds = new Map(files.filter(file => file.run_id).map(file => [file.name, file.run_id]));
      }
      $("host-directory").textContent = directory + "/";
      list.replaceChildren(...files.map(file => fileOption(file, multiple, runIds?.has(file.name))));
      list.scrollTop = 0;
      if (files.length) showSelection();
      else message.textContent = "読み込めるファイルがありません。";
    } catch (error) {
      if (!signal.aborted) showError(error);
    }
  }
  $("host-title").textContent = "ホスト · " + $(kind + "-title").textContent;
  $("host-directory").textContent = "";
  $("host-cancel").onclick = () => dialog.close();
  dialog.onclose = () => controller.abort();
  reload.onclick = refresh;
  list.onchange = showSelection;
  load.onclick = async () => {
    const { signal } = controller;
    const selection = checked();
    message.classList.remove("preview-error");
    message.textContent = "読み込み中…";
    reload.disabled = load.disabled = true;
    list.inert = true;
    try {
      const files = [];
      for (const { value: name } of selection) {
        const response = await getFileResponse(path + "/content?" + new URLSearchParams({ name }), signal);
        files.push(new File([await response.blob()], name));
      }
      if (dialog.open && !signal.aborted) {
        dialog.close();
        select(files, "host", runIds);
      }
    } catch (error) {
      if (!signal.aborted) showError(error);
    } finally {
      if (!signal.aborted) {
        list.inert = false;
        reload.disabled = load.disabled = false;
      }
    }
  };
  reload.disabled = list.inert = false;
  refresh();
  dialog.showModal();
}

export function setupFilePicker(kind, onFiles) {
  const picker = $(kind + "-picker");
  const input = picker.querySelector("input");
  const error = $(kind + "-file-error");
  function resetError() {
    error.textContent = "";
    error.hidden = true;
  }
  async function select(files, source, runIds) {
    if (!files.length) return;
    resetError();
    try {
      if (!input.multiple && files.length > 1) {
        throw new Error($(kind + "-title").textContent + "は1ファイルだけ選択してください。");
      }
      await onFiles(files, source, runIds);
    } catch (e) {
      error.textContent = e.message;
      error.hidden = false;
    }
    updateClearButton();
  }
  $(kind + "-host").onclick = () => openHostPicker(kind, input.multiple, select);
  input.onchange = () => {
    select([...input.files], "client");
    input.value = "";
  };
  picker.ondragover = event => {
    event.preventDefault();
    picker.classList.add("dragging");
  };
  picker.ondragleave = () => picker.classList.remove("dragging");
  picker.ondrop = event => {
    event.preventDefault();
    picker.classList.remove("dragging");
    select([...event.dataTransfer.files], "client");
  };
  $("clear-files").addEventListener("click", resetError);
}
