import test from "node:test";
import assert from "node:assert/strict";
import commandHandler from "../api/cloud/command.js";
import statusHandler from "../api/cloud/status.js";
import pollHandler from "../api/device/poll.js";

function createResponse() {
  return {
    headers: {},
    statusCode: 200,
    body: "",
    status(code) {
      this.statusCode = code;
      return this;
    },
    setHeader(name, value) {
      this.headers[name] = value;
      return this;
    },
    end(body = "") {
      this.body = body;
    },
  };
}

test("cloud APIs reject missing credentials before database access", async () => {
  delete process.env.CONTROL_TOKEN;
  for (const [handler, method, body] of [
    [statusHandler, "GET", undefined],
    [commandHandler, "POST", { id: "123e4567-e89b-12d3-a456-426614174000", kp: 14, ki: 2.5, kd: 1.05, target: 0 }],
    [pollHandler, "POST", { kp: 14, ki: 2.5, kd: 1.05, target: 0, ack: "" }],
  ]) {
    const response = createResponse();
    await handler({ method, headers: {}, body }, response);
    assert.equal(response.statusCode, 401);
    assert.match(JSON.parse(response.body).error, /Kunci akses/);
  }
});

test("authenticated API reports missing Neon configuration explicitly", async () => {
  process.env.CONTROL_TOKEN = "c".repeat(64);
  delete process.env.DATABASE_URL;
  const response = createResponse();
  await statusHandler({
    method: "GET",
    headers: { authorization: `Bearer ${"c".repeat(64)}` },
  }, response);
  assert.equal(response.statusCode, 503);
  assert.match(JSON.parse(response.body).error, /DATABASE_URL/);
  delete process.env.CONTROL_TOKEN;
});
