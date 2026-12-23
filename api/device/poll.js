import {
  ensureSchema,
  getDatabase,
  handleApiError,
  requireAuthorization,
  sendJson,
  UUID_PATTERN,
  validatePid,
  ROBOT_ID,
} from "../../lib/neon.js";

export default async function handler(request, response) {
  if (request.method !== "POST") {
    response.setHeader("Allow", "POST");
    sendJson(response, 405, { error: "Metode tidak diizinkan." });
    return;
  }

  try {
    requireAuthorization(request);
    const payload = request.body;
    if (
      !payload
      || typeof payload !== "object"
      || Array.isArray(payload)
      || ["kp", "ki", "kd", "target"].some((field) => payload[field] === undefined || String(payload[field]).trim() === "")
    ) {
      sendJson(response, 400, { error: "Parameter PID perangkat tidak lengkap." });
      return;
    }
    const values = validatePid(payload);
    const acknowledgedId = payload.ack || "";
    if (acknowledgedId && !UUID_PATTERN.test(acknowledgedId)) {
      sendJson(response, 400, { error: "ID konfirmasi tidak valid." });
      return;
    }

    const sql = getDatabase();
    await ensureSchema(sql);
    const [state] = await sql`
      UPDATE balcebot_pid_state
      SET kp = ${values.kp},
          ki = ${values.ki},
          kd = ${values.kd},
          target = ${values.target},
          deadband = ${values.deadband},
          device_seen_at = now(),
          acknowledged_command_id = CASE
            WHEN command_id = ${acknowledgedId} THEN ${acknowledgedId}
            ELSE acknowledged_command_id
          END
      WHERE robot_id = ${ROBOT_ID}
      RETURNING command_id, command_kp, command_ki, command_kd, command_target,
                command_deadband,
                acknowledged_command_id
    `;

    if (!state.command_id || state.command_id === state.acknowledged_command_id) {
      response.status(200).setHeader("Content-Type", "text/plain; charset=utf-8");
      response.setHeader("Cache-Control", "no-store");
      response.end("NONE");
      return;
    }
    response.status(200).setHeader("Content-Type", "text/plain; charset=utf-8");
    response.setHeader("Cache-Control", "no-store");
    response.end(
      `PID|${state.command_id}|${state.command_kp}|${state.command_ki}|${state.command_kd}|${state.command_target}|${state.command_deadband}`,
    );
  } catch (error) {
    handleApiError(response, error);
  }
}
