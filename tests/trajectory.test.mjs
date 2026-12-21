// node --test tests/trajectory.test.mjs (Node.js 22.7+)
import assert from "node:assert/strict";
import test from "node:test";
import { parseTum } from "../web-ui/trajectory.js";

const row = (t, x = 0) => [t, x, 0, 0, 0, 0, 0, 1].join(" ");

test("parse decimal seconds exactly, normalize the quaternion, and allow comments", () => {
  const gt = parseTum("\ufeff# test\r\n1700000000.000000001 1e-3 -2 3 0 0 2 2 # a\n" +
                      row("1700000000.000000003", 2));
  assert.equal(gt[0].t, 1700000000000000001n);
  assert.equal(gt[0].x, 0.001);
  assert.equal(gt[0].z, 3);
  assert.ok(Math.abs(gt[0].yaw - Math.PI / 2) < 1e-10);
});

test("reject malformed rows, time rewinds, and empty files", () => {
  for (const bad of ["1 2 3", row("1.0000000001"), row(-1), row(0.5), row(2, "NaN"),
                     row(2, "0x4"), row(2, Infinity), "2 0 0 0 0 0 0 0"]) {
    assert.throws(() => parseTum("#\n" + row(1) + "\n" + bad), /3 行目/);
  }
  assert.throws(() => parseTum("# comment only"), /姿勢データ/);
});

test("last duplicate wins for trajectories but keyframes keep every pose in file order", () => {
  const text = [row(1, 10), row(1, 11), row(2, 12)].join("\n");
  const gt = parseTum(text);
  assert.equal(gt.duplicates, 1);
  assert.deepEqual(gt.map(p => p.x), [11, 12]);
  const keyframes = parseTum(text + "\n" + row(0, 13), { keyframes: true });
  assert.deepEqual(keyframes.map(p => p.x), [10, 11, 12, 13]);
});
