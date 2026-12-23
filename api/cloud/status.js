import {
  ensureSchema,
  getDatabase,
  handleApiError,
  requireAuthorization,
  sendJson,
} from "../../lib/neon.js";

export default async function handler(request, response) {
  if (request.method !== "GET") {
    response.setHeader("Allow", "GET");
    sendJson(response, 405, { error: "Metode tidak diizinkan." });
    return;
  }

  try {
    requireAuthorization(request);
    const sql = getDatabase();
    await ensureSchema(sql);
    const [state] = await sql`
      SELECT kp, ki, kd, target, deadband, command_id, command_kp, command_ki,
             command_kd, command_target, command_deadband, acknowledged_command_id,
             device_seen_at,
             device_seen_at > now() - interval '15 seconds' AS connected
      FROM balcebot_pid_state
      WHERE robot_id = 'balcebot-v3'
    `;
    sendJson(response, 200, {
      connected: Boolean(state.connected),
      pid: {
        kp: state.kp,
        ki: state.ki,
        kd: state.kd,
        target: state.target,
        deadband: state.deadband,
      },
      command: state.command_id
        ? {
            id: state.command_id,
            acknowledged: state.command_id === state.acknowledged_command_id,
            values: {
              kp: state.command_kp,
              ki: state.command_ki,
              kd: state.command_kd,
              target: state.command_target,
              deadband: state.command_deadband,
            },
          }
        : null,
    });
  } catch (error) {
    handleApiError(response, error);
  }
}
