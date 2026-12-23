import {
  ensureSchema,
  getDatabase,
  handleApiError,
  requireAuthorization,
  sendJson,
  validateCommandId,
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
    const id = validateCommandId(payload?.id);
    const values = validatePid(payload);
    const sql = getDatabase();
    await ensureSchema(sql);
    const [state] = await sql`
      UPDATE balcebot_pid_state
      SET command_id = ${id},
          command_kp = ${values.kp},
          command_ki = ${values.ki},
          command_kd = ${values.kd},
          command_target = ${values.target},
          command_deadband = ${values.deadband},
          updated_at = now()
      WHERE robot_id = ${ROBOT_ID}
        AND device_seen_at > now() - interval '15 seconds'
      RETURNING command_id
    `;

    if (!state) {
      sendJson(response, 409, { error: "ESP32 belum online. Pastikan robot terhubung ke internet." });
      return;
    }
    sendJson(response, 202, { accepted: true, id });
  } catch (error) {
    handleApiError(response, error);
  }
}
