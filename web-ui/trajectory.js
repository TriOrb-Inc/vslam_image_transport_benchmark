// TUM の時刻は差分を取るまで整数 ns のまま扱う。
const NS_PER_SECOND = 1_000_000_000n;
const DECIMAL = /^[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?$/;

export function parseTum(text, { keyframes = false } = {}) {
  const poses = [];
  poses.duplicates = 0;
  for (const [i, line] of text.split(/\r?\n/).entries()) {
    const row = line.split("#", 1)[0].trim();
    if (!row) continue;
    const fields = row.split(/\s+/);
    const fail = message => { throw new Error(`${i + 1} 行目：${message}`); };
    if (fields.length !== 8) fail("TUM 形式の 8 列（秒 x y z qx qy qz qw）が必要です。");

    const stamp = /^\+?(?=\d|\.\d)(\d*)(?:\.(\d{0,9})0*)?$/.exec(fields[0]);
    if (!stamp) fail("時刻は 0 以上の秒数を小数点以下 9 桁以内で指定してください。");
    const t = BigInt(stamp[1]) * NS_PER_SECOND + BigInt((stamp[2] || "").padEnd(9, "0"));
    // 地図上のキーフレームは時系列と独立した姿勢の集合。同時刻の別の点も残す。
    if (!keyframes && poses.length && t < poses.at(-1).t) fail("時刻が逆行しています。実験ごとにファイルを分けてください。");

    const values = fields.slice(1).map(value => DECIMAL.test(value) ? Number(value) : NaN);
    if (!values.every(Number.isFinite)) fail("位置と姿勢には有限の数値が必要です。");
    const [x, y, z, qx, qy, qz, qw] = values;
    const norm = Math.hypot(qx, qy, qz, qw);
    if (!norm || !Number.isFinite(norm)) fail("クォータニオンを正規化できません。");
    const [a, b, c, d] = [qx, qy, qz, qw].map(v => v / norm);
    const yaw = Math.atan2(2 * (a * b + c * d), 1 - 2 * (b * b + c * c));
    if (!keyframes && poses.length && poses.at(-1).t === t) {
      poses.pop();
      poses.duplicates++;
    }
    poses.push({ t, x, y, z, yaw });
  }
  if (!poses.length) throw new Error("TUM 形式の姿勢データがありません。");
  return poses;
}

export async function evaluate(groundTruth, estimate, settings, signal, link) {
  const response = await fetch("/api/evaluate", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ groundTruth, estimate, settings, ...link }),
    signal,
  });
  if (!response.ok) {
    const error = await response.json().catch(() => null);
    if (typeof error?.detail === "string") throw new Error(error.detail);
    throw new Error(`軌跡を評価できませんでした（HTTP ${response.status}）。入力とサーバーの状態を確認してください。`);
  }
  const result = await response.json();
  for (const point of result.points) point.t = BigInt(point.t);
  return result;
}
