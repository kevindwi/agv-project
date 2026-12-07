"""FastAPI Thin Gateway untuk AGV IoT Dashboard (WebSocket <-> ROS 2 agv_supervisor_node)."""

from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
import json
from pathlib import Path
import time

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse
from fastapi.staticfiles import StaticFiles

from ros_gateway import RosGatewayManager
from simulator import OfflineSimulator
from ws_hub import WebSocketHub, get_rpi_stats, make_log

BASE_DIR = Path(__file__).resolve().parent
STATIC_DIR = BASE_DIR / "static"

hub = WebSocketHub()
ros_gw = RosGatewayManager()
sim = OfflineSimulator()

telemetry_hz = 10
_last_web_cmd = (0.0, 0.0)


async def _telemetry_loop() -> None:
    prev_tick = time.monotonic()
    while True:
        interval = 1.0 / max(1, min(telemetry_hz, 20))
        now = time.monotonic()
        dt = min(0.25, max(0.01, now - prev_tick))
        prev_tick = now

        for evt in ros_gw.drain_events():
            await hub.broadcast(evt)

        snap = ros_gw.get_snapshot()
        if snap is None:
            snap = sim.step(dt)

        if hub.has_clients:
            payload = {
                "type": "telemetry",
                "ts": time.time(),
                "mode": snap["mode"],
                "manual_source": snap["manual_source"],
                "joy_connected": snap["joy_connected"],
                "estop": snap["estop"],
                "ros_active": snap["ros_active"],
                "mission_state": snap["mission_state"],
                "failsafe_triggered": snap["failsafe_triggered"],
                "speed": {
                    "linear": snap["linear"],
                    "angular": snap["angular"],
                    "rpm_left": snap["rpm_left"],
                    "rpm_right": snap["rpm_right"],
                },
                "pose": {
                    "x": snap["x"],
                    "y": snap["y"],
                    "heading": snap["heading"],
                    "active_waypoint": snap["active_waypoint"],
                },
                "rpi": get_rpi_stats(),
                "config": {
                    "max_speed": snap["max_speed"],
                    "failsafe_timeout_ms": snap["failsafe_timeout_ms"],
                    "telemetry_hz": telemetry_hz,
                },
            }
            await hub.broadcast(payload)

        await asyncio.sleep(interval)


@asynccontextmanager
async def lifespan(_app: FastAPI):
    ros_gw.start()
    task = asyncio.create_task(_telemetry_loop())
    try:
        yield
    finally:
        task.cancel()
        ros_gw.stop()


app = FastAPI(title="AGV IoT Dashboard Gateway v2", lifespan=lifespan)


@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket) -> None:
    global telemetry_hz, _last_web_cmd
    await hub.connect(ws)
    bridge_mode = (
        "ROS 2 Gateway aktif"
        if ros_gw.running
        else "Mode simulasi offline (rclpy tidak terdeteksi)"
    )
    await hub.send_one(ws, make_log("INFO", f"Dashboard terhubung ({bridge_mode})."))

    try:
        while True:
            msg = json.loads(await ws.receive_text())
            msg_type = msg.get("type")

            if msg_type == "ping":
                await hub.send_one(ws, {"type": "pong", "client_ts": msg.get("client_ts")})

            elif msg_type == "estop":
                active = bool(msg.get("active", True))
                _last_web_cmd = (0.0, 0.0)
                if ros_gw.running:
                    ros_gw.set_estop(active)
                else:
                    sim.set_estop(active)
                level = "ERROR" if active else "INFO"
                text = (
                    "EMERGENCY STOP DIAKTIFKAN! Semua motor dihentikan."
                    if active
                    else "Emergency Stop dilepas. Siap dioperasikan."
                )
                await hub.broadcast(make_log(level, text))

            elif msg_type == "set_mode":
                new_mode = str(msg.get("mode", "IDLE")).upper()
                if new_mode in {"IDLE", "MANUAL", "AUTO"}:
                    _last_web_cmd = (0.0, 0.0)
                    if ros_gw.running:
                        ros_gw.set_mode(new_mode)
                    else:
                        sim.set_mode(new_mode)
                    await hub.broadcast(make_log("INFO", f"Mode operasi diubah ke {new_mode}."))

            elif msg_type == "set_manual_source":
                new_src = str(msg.get("source", "JOYSTICK")).upper()
                if new_src in {"JOYSTICK", "WEB"}:
                    _last_web_cmd = (0.0, 0.0)
                    if ros_gw.running:
                        ros_gw.set_manual_source(new_src)
                    else:
                        sim.set_manual_source(new_src)
                    await hub.broadcast(
                        make_log("INFO", f"Sumber kontrol manual diubah ke {new_src}.")
                    )

            elif msg_type == "cmd_vel":
                lin = float(msg.get("linear", 0.0))
                ang = float(msg.get("angular", 0.0))
                _last_web_cmd = (lin, ang)
                if ros_gw.running:
                    ros_gw.send_web_cmd_vel(lin, ang)
                else:
                    sim.set_cmd_vel(lin, ang)

            elif msg_type == "heartbeat":
                if ros_gw.running:
                    ros_gw.send_web_cmd_vel(_last_web_cmd[0], _last_web_cmd[1])
                else:
                    sim.heartbeat()

            elif msg_type == "set_waypoint":
                wp_id = str(msg.get("waypoint_id", "")).strip()
                if wp_id:
                    if ros_gw.running:
                        sent_id = ros_gw.send_mission_goal(wp_id)
                        await hub.broadcast(
                            make_log("INFO", f"Target /mission/goal dikirim: {wp_id} (ID {sent_id}).")
                        )
                    else:
                        sim.set_waypoint(wp_id)
                        await hub.broadcast(make_log("INFO", f"Target waypoint simulasi: {wp_id}."))

            elif msg_type == "update_config":
                max_spd = max(0.05, min(3.0, float(msg.get("max_speed", 0.30))))
                timeout_ms = max(100, min(5000, int(msg.get("failsafe_timeout_ms", 800))))
                telemetry_hz = max(1, min(20, int(msg.get("telemetry_hz", telemetry_hz))))
                if ros_gw.running:
                    ros_gw.update_limits(max_spd, timeout_ms)
                else:
                    sim.update_limits(max_spd, timeout_ms)
                await hub.broadcast(
                    make_log(
                        "INFO",
                        f"Konfigurasi diperbarui: max={max_spd} m/s, failsafe={timeout_ms}ms, {telemetry_hz}Hz.",
                    )
                )

    except (WebSocketDisconnect, Exception):
        hub.disconnect(ws)


if STATIC_DIR.exists() and (STATIC_DIR / "index.html").exists():
    app.mount("/", StaticFiles(directory=str(STATIC_DIR), html=True), name="static")
else:

    @app.get("/")
    async def missing_build() -> HTMLResponse:
        return HTMLResponse(
            "<html><body><h2>Frontend belum di-build</h2>"
            "<p>Jalankan <code>npm install && npm run build</code> di <code>dashboard/frontend</code>.</p>"
            "</body></html>"
        )
