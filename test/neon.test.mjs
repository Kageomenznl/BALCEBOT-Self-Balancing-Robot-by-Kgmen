import test from "node:test";
import assert from "node:assert/strict";
import {
  isAuthorized,
  validateCommandId,
  validatePid,
} from "../lib/neon.js";

test("validates PID values within firmware ranges", () => {
  assert.deepEqual(validatePid({ kp: 100, ki: 50, kd: 0, target: -10 }), {
    kp: 100, ki: 50, kd: 0, target: -10, deadband: 1.2,
  });
  assert.throws(() => validatePid({ kp: 100.1, ki: 2, kd: 1, target: 0 }), /rentang/);
  assert.throws(() => validatePid({ kp: "14", ki: 2, kd: 1, target: 0 }), /rentang/);
});

test("validates adjustable angle deadband and preserves the current default", () => {
  const pid = { kp: 14, ki: 2.5, kd: 1.05, target: 0 };
  assert.equal(validatePid(pid).deadband, 1.2);
  assert.equal(validatePid({ ...pid, deadband: 0.1 }).deadband, 0.1);
  assert.equal(validatePid({ ...pid, deadband: 5 }).deadband, 5);
  assert.throws(() => validatePid({ ...pid, deadband: 0 }), /rentang/);
  assert.throws(() => validatePid({ ...pid, deadband: 5.01 }), /rentang/);
});

test("requires a 64-character token and compares it exactly", () => {
  process.env.CONTROL_TOKEN = "a".repeat(64);
  assert.equal(isAuthorized({ headers: { authorization: `Bearer ${"a".repeat(64)}` } }), true);
  assert.equal(isAuthorized({ headers: { authorization: `Bearer ${"b".repeat(64)}` } }), false);
  assert.equal(isAuthorized({ headers: { authorization: "Bearer short" } }), false);
  delete process.env.CONTROL_TOKEN;
});

test("validates command IDs", () => {
  assert.equal(validateCommandId("123e4567-e89b-12d3-a456-426614174000"), "123e4567-e89b-12d3-a456-426614174000");
  assert.throws(() => validateCommandId("not-a-uuid"), /ID perintah/);
});
