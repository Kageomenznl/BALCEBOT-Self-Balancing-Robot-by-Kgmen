import { timingSafeEqual } from "node:crypto";
import { neon } from "@neondatabase/serverless";

const ROBOT_ID = "balcebot-v3";
const PID_LIMITS = {
  kp: [0, 100],
  ki: [0, 50],
  kd: [0, 50],
  target: [-10, 10],
  deadband: [0.1, 5],
};
const DEFAULT_DEADBAND_DEG = 1.2;
const UUID_PATTERN = /^[a-f0-9]{8}-[a-f0-9]{4}-[a-f0-9]{4}-[a-f0-9]{4}-[a-f0-9]{12}$/i;
let schemaPromise;

export class ApiError extends Error {
  constructor(message, statusCode = 500) {
    super(message);
    this.statusCode = statusCode;
  }
}

export function isAuthorized(request) {
  const expected = process.env.CONTROL_TOKEN;
  const authorization = request.headers.authorization || "";
  const provided = authorization.startsWith("Bearer ")
    ? authorization.slice("Bearer ".length)
    : "";
  if (!/^[a-f0-9]{64}$/.test(expected || "") || !/^[a-f0-9]{64}$/.test(provided)) {
    return false;
  }
  return timingSafeEqual(Buffer.from(provided), Buffer.from(expected));
}

export function requireAuthorization(request) {
  if (!isAuthorized(request)) {
    throw new ApiError("Kunci akses tidak valid.", 401);
  }
}

export function validatePid(payload) {
  if (!payload || typeof payload !== "object" || Array.isArray(payload)) {
    throw new ApiError("Data parameter PID tidak valid.", 400);
  }

  const values = {};
  for (const [field, [minimum, maximum]] of Object.entries(PID_LIMITS)) {
    const value = field === "deadband" && payload[field] === undefined
      ? DEFAULT_DEADBAND_DEG
      : payload[field];
    if (typeof value !== "number" || !Number.isFinite(value) || value < minimum || value > maximum) {
      throw new ApiError(`Nilai ${field} harus berada dalam rentang ${minimum} sampai ${maximum}.`, 400);
    }
    values[field] = value;
  }
  return values;
}

export function validateCommandId(value) {
  if (typeof value !== "string" || !UUID_PATTERN.test(value)) {
    throw new ApiError("ID perintah tidak valid.", 400);
  }
  return value;
}

export function getDatabase() {
  if (!process.env.DATABASE_URL) {
    throw new ApiError("DATABASE_URL belum diatur di Vercel.", 503);
  }
  return neon(process.env.DATABASE_URL);
}

export async function ensureSchema(sql) {
  if (!schemaPromise) {
    schemaPromise = (async () => {
      await sql`
        CREATE TABLE IF NOT EXISTS balcebot_pid_state (
          robot_id text PRIMARY KEY,
          kp double precision NOT NULL DEFAULT 14,
          ki double precision NOT NULL DEFAULT 2.5,
          kd double precision NOT NULL DEFAULT 1.05,
          target double precision NOT NULL DEFAULT 0,
          deadband double precision NOT NULL DEFAULT 1.2,
          command_id text,
          command_kp double precision,
          command_ki double precision,
          command_kd double precision,
          command_target double precision,
          command_deadband double precision DEFAULT 1.2,
          acknowledged_command_id text,
          device_seen_at timestamptz,
          updated_at timestamptz NOT NULL DEFAULT now()
        )
      `;
      await sql`
        ALTER TABLE balcebot_pid_state
        ADD COLUMN IF NOT EXISTS deadband double precision NOT NULL DEFAULT 1.2
      `;
      await sql`
        ALTER TABLE balcebot_pid_state
        ADD COLUMN IF NOT EXISTS command_deadband double precision DEFAULT 1.2
      `;
      await sql`
        INSERT INTO balcebot_pid_state (robot_id)
        VALUES (${ROBOT_ID})
        ON CONFLICT (robot_id) DO NOTHING
      `;
    })();
  }

  try {
    await schemaPromise;
  } catch (error) {
    schemaPromise = undefined;
    throw error;
  }
}

export function sendJson(response, statusCode, payload) {
  response.status(statusCode).setHeader("Content-Type", "application/json; charset=utf-8");
  response.setHeader("Cache-Control", "no-store");
  response.end(JSON.stringify(payload));
}

export function handleApiError(response, error) {
  const statusCode = error instanceof ApiError ? error.statusCode : 500;
  if (statusCode === 500) console.error("Neon API request failed:", error);
  sendJson(response, statusCode, {
    error: statusCode === 500 ? "Layanan database sedang bermasalah." : error.message,
  });
}

export { ROBOT_ID, UUID_PATTERN };
