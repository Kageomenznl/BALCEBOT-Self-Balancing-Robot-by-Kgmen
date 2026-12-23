from __future__ import annotations

import ipaddress
import json
import math
import re
from http.client import HTTPConnection, HTTPException
from pathlib import Path
from threading import Lock
from typing import Any

from flask import Flask, jsonify, request, send_from_directory

BASE_DIR = Path(__file__).resolve().parent
HOSTNAME_PATTERN = re.compile(r"^[A-Za-z0-9](?:[A-Za-z0-9-]*[A-Za-z0-9])?\.local$")

app = Flask(__name__)


class RobotBridgeError(Exception):
    def __init__(self, message: str, status_code: int = 502) -> None:
        super().__init__(message)
        self.status_code = status_code


class WifiBridge:
    def __init__(self) -> None:
        self._host: str | None = None
        self._lock = Lock()

    @staticmethod
    def validate_host(host: Any) -> str:
        if not isinstance(host, str):
            raise RobotBridgeError("Masukkan alamat IP robot atau balcebot.local.", 400)
        host = host.strip()
        try:
            address = ipaddress.ip_address(host)
        except ValueError:
            if not HOSTNAME_PATTERN.fullmatch(host):
                raise RobotBridgeError(
                    "Alamat harus berupa IP lokal atau hostname berakhiran .local.",
                    400,
                )
            return host
        if not isinstance(address, ipaddress.IPv4Address) or not address.is_private:
            raise RobotBridgeError("Gunakan alamat IPv4 lokal robot.", 400)
        return host

    @staticmethod
    def _request(host: str, path: str, method: str = "GET", values: dict[str, float] | None = None) -> dict[str, Any]:
        connection = HTTPConnection(host, 80, timeout=2.5)
        body = None
        headers: dict[str, str] = {}
        if values is not None:
            body = "&".join(f"{key}={value:.4f}" for key, value in values.items())
            headers["Content-Type"] = "application/x-www-form-urlencoded"
        try:
            connection.request(method, path, body=body, headers=headers)
            response = connection.getresponse()
            raw = response.read(4096)
            try:
                data = json.loads(raw.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError) as exc:
                raise RobotBridgeError("Robot mengirim respons yang tidak valid.") from exc
            if response.status >= 400:
                message = data.get("error", "Permintaan ditolak oleh robot.")
                raise RobotBridgeError(str(message), response.status)
            if not isinstance(data, dict):
                raise RobotBridgeError("Format respons robot tidak valid.")
            return data
        except (OSError, HTTPException) as exc:
            raise RobotBridgeError(
                f"Tidak dapat menghubungi robot di {host}. Periksa Wi-Fi dan alamat IP."
            ) from exc
        finally:
            connection.close()

    def connect(self, host: Any) -> dict[str, Any]:
        robot_host = self.validate_host(host)
        status = self._request(robot_host, "/api/status")
        if not isinstance(status.get("pid"), dict):
            raise RobotBridgeError("Endpoint PID robot tidak dikenali.")
        with self._lock:
            self._host = robot_host
        return {"connected": True, "host": robot_host, "pid": status["pid"]}

    def disconnect(self) -> None:
        with self._lock:
            self._host = None

    def status(self) -> dict[str, Any]:
        with self._lock:
            host = self._host
        if host is None:
            return {"connected": False, "host": None, "pid": None}
        try:
            result = self._request(host, "/api/status")
        except RobotBridgeError as exc:
            if exc.status_code == 502:
                return {"connected": False, "host": host, "pid": None, "error": str(exc)}
            raise
        return {"connected": True, "host": host, "pid": result.get("pid")}

    def send_pid(self, values: dict[str, float]) -> dict[str, Any]:
        with self._lock:
            host = self._host
        if host is None:
            raise RobotBridgeError("Hubungkan ke robot melalui Wi-Fi terlebih dahulu.", 409)
        return self._request(host, "/api/pid", "POST", values)


bridge = WifiBridge()


def json_error(message: str, status_code: int):
    return jsonify({"error": message}), status_code


@app.get("/")
def index():
    return send_from_directory(BASE_DIR, "BALCEBOTV3.html")


@app.get("/style.css")
def stylesheet():
    return send_from_directory(BASE_DIR, "style.css")


@app.post("/api/connect")
def api_connect():
    payload = request.get_json(silent=True)
    if not isinstance(payload, dict):
        return json_error("Alamat Wi-Fi robot tidak valid.", 400)
    try:
        return jsonify(bridge.connect(payload.get("host")))
    except RobotBridgeError as exc:
        return json_error(str(exc), exc.status_code)


@app.post("/api/disconnect")
def api_disconnect():
    bridge.disconnect()
    return jsonify(bridge.status())


@app.get("/api/status")
def api_status():
    try:
        return jsonify(bridge.status())
    except RobotBridgeError as exc:
        return json_error(str(exc), exc.status_code)


@app.post("/api/pid")
def api_pid():
    payload = request.get_json(silent=True)
    if not isinstance(payload, dict):
        return json_error("Data parameter PID tidak valid.", 400)

    limits = {
        "kp": (0.0, 100.0),
        "ki": (0.0, 50.0),
        "kd": (0.0, 50.0),
        "target": (-10.0, 10.0),
        "deadband": (0.1, 5.0),
    }
    values: dict[str, float] = {}
    for field, (minimum, maximum) in limits.items():
        if field == "deadband" and field not in payload:
            continue
        value = payload.get(field)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return json_error(f"Nilai {field} harus berupa angka.", 400)
        number = float(value)
        if not math.isfinite(number) or not minimum <= number <= maximum:
            return json_error(
                f"Nilai {field} harus berada dalam rentang {minimum:g} sampai {maximum:g}.",
                400,
            )
        values[field] = number

    try:
        bridge.send_pid(values)
    except RobotBridgeError as exc:
        return json_error(str(exc), exc.status_code)
    return jsonify({"sent": True, "values": values})


if __name__ == "__main__":
    app.run(host="127.0.0.1", port=5000, debug=False, threaded=True)
