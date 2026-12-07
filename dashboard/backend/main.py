from __future__ import annotations

import asyncio
import json
import math
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import psutil
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse
from fastapi.staticfiles import StaticFiles
from ros_bridge import ID_TO_WAYPOINT, RosBridgeManager

app = FastAPI(title="AGV IoT Dashboard")

BASE_DIR = Path(__file__).resolve().parent
STATIC_DIR = BASE_DIR / "static"


@dataclass
class RobotState:
    mode: str = "IDLE"  # IDLE | MANUAL | AUTO
    manual_source: str = "JOYSTICK"  # JOYSTICK | WEB (default: JOYSTICK)
    joy_connected: bool = False
    mux_active: bool = False
    teleop_joy_active: bool = False
    estop: bool = False
    linear_vel: float = 0.0
    angular_vel: float = 0.0
    target_linear_vel: float = 0.0
    target_angular_vel: float = 0.0
    motor_rpm_left: float = 0.0
    motor_rpm_right: float = 0.0
    pos_x: float = 2.2
    pos_y: float = 5.0
    heading_deg: float = 270.0
    active_waypoint: str = "CP2"
    mission_state: str = "IDLE"
    ros_active: bool = False
    failsafe_triggered: bool = False
    last_cmd_time: float = field(default_factory=time.monotonic)

    # Konfigurasi dasar
    max_speed: float = 0.3  # m/s
    failsafe_timeout_ms: int = 800
    telemetry_hz: int = 10


def _ramp(current: float, target: float, max_step: float) -> float:
    """Membatasi laju perubahan kecepatan per siklus (slew-rate limiter) agar gerak manual halus."""
    diff = target - current
    if abs(diff) <= max_step:
        return target
    return current + math.copysign(max_step, diff)


state = RobotState()
ros_bridge = RosBridgeManager()
connected_clients: set[WebSocket] = set()


def compute_control_mode() -> str:
    """Menentukan mode gerbang `/agv/control_mode` dengan prioritas keselamatan tertinggi.

    Urutan prioritas: `ESTOP` (selalu menang bila `state.estop=True`) > `AUTO` >
    `MANUAL_JOY` / `MANUAL_WEB` > `IDLE`.
    """
    if state.estop:
        return "ESTOP"
    if state.mode == "AUTO":
        return "AUTO"
    if state.mode == "MANUAL":
        return "MANUAL_JOY" if state.manual_source == "JOYSTICK" else "MANUAL_WEB"
    return "IDLE"


def sync_control_mode() -> None:
    """Menyinkronkan mode aktif, batas `max_speed` [m/s], dan timeout failsafe [ms] ke mux ROS 2."""
    ros_bridge.send_control_mode(compute_control_mode())
    ros_bridge.send_limits(state.max_speed, state.failsafe_timeout_ms)


def make_log(level: str, message: str) -> dict[str, Any]:
    return {
        "type": "log",
        "ts": time.time(),
        "level": level,  # INFO | WARN | ERROR
        "message": message,
    }


async def broadcast(payload: dict[str, Any]) -> None:
    if not connected_clients:
        return
    data = json.dumps(payload)
    stale: list[WebSocket] = []
    for client in list(connected_clients):
        try:
            await client.send_text(data)
        except Exception:
            stale.append(client)
    for client in stale:
        connected_clients.discard(client)


def get_rpi_stats() -> dict[str, float]:
    cpu_pct = psutil.cpu_percent(interval=None)
    temp_c = 0.0
    try:
        temps = psutil.sensors_temperatures()
        if "cpu_thermal" in temps and temps["cpu_thermal"]:
            temp_c = temps["cpu_thermal"][0].current
        elif temps:
            first_key = next(iter(temps))
            if temps[first_key]:
                temp_c = temps[first_key][0].current
    except Exception:
        temp_c = 48.5  # Fallback untuk lingkungan non-RPi / dev
    return {"cpu": round(cpu_pct, 1), "temp": round(temp_c, 1)}


async def telemetry_loop() -> None:
    """Loop kontrol manual, fail-safe watchdog, sinkronisasi mode, dan telemetri WebSocket.

    Perilaku keselamatan & fisik utama:
    - Membatasi interval `<= 100 ms` saat mode `MANUAL` aktif agar `serial_bridge_node`
      tidak menganggap aliran `/cmd_vel` idle (`> 250 ms`).
    - Menyinkronkan `/agv/control_mode` & batas kecepatan ke `cmd_vel_mux_node` tiap `1 s`.
    - Memproses event gamepad: `estop_on` langsung memutus kecepatan + `ABORT` + `send_estop_stop()`;
      deadman mengubah mode ke `MANUAL` (`ABORT` misi) dengan skala `65%` normal / `100%` turbo.
    - **Watchdog Manual:** jika selisih sejak perintah/heartbeat terakhir melebihi
      `failsafe_timeout_ms` (default 800 ms), langsung menolkan kecepatan dan mengirim stop.
    - **Ramping Asimetris:** pengereman lebih cepat (`0.60 m/s^2`, `2.50 rad/s^2`) daripada
      akselerasi (`0.25 m/s^2`, `1.20 rad/s^2`) untuk mencegah roda selip.
    """
    t0 = time.monotonic()
    prev_tick = t0
    last_mode_sync = 0.0
    while True:
        interval = 1.0 / max(1, min(state.telemetry_hz, 20))
        if (
            state.mode == "MANUAL"
            and not state.estop
            and (state.manual_source == "WEB" or not state.teleop_joy_active)
        ):
            # Pastikan /cmd_vel dikirim <= 100ms agar serial_bridge_node tidak timeout (>250ms)
            interval = min(interval, 0.1)
        now = time.monotonic()
        dt = min(0.25, max(0.01, now - prev_tick))
        prev_tick = now
        elapsed = now - t0

        if now - last_mode_sync >= 1.0:
            sync_control_mode()
            last_mode_sync = now

        # Teruskan event/log dari ROS 2 ke WebSocket
        for evt in ros_bridge.drain_events():
            evt_type = evt.get("type")
            if evt_type == "log":
                await broadcast(evt)
            elif evt_type == "gamepad_action":
                act = evt.get("action")
                if act == "estop_on":
                    state.estop = True
                    state.target_linear_vel = 0.0
                    state.target_angular_vel = 0.0
                    state.linear_vel = 0.0
                    state.angular_vel = 0.0
                    sync_control_mode()
                    ros_bridge.send_mission_control("ABORT")
                    ros_bridge.send_estop_stop()
                    await broadcast(
                        make_log("ERROR", "[Gamepad] EMERGENCY STOP DIAKTIFKAN!")
                    )
                elif act == "estop_off":
                    state.estop = False
                    sync_control_mode()
                    await broadcast(
                        make_log("INFO", "[Gamepad] Emergency Stop dilepas.")
                    )
                elif (
                    act in {"mode_manual", "mode_idle", "mode_auto"} and not state.estop
                ):
                    new_mode = act.replace("mode_", "").upper()
                    state.mode = new_mode
                    state.failsafe_triggered = False
                    state.last_cmd_time = now
                    if new_mode in {"IDLE", "MANUAL"}:
                        state.target_linear_vel = 0.0
                        state.target_angular_vel = 0.0
                        state.linear_vel = 0.0
                        state.angular_vel = 0.0
                        ros_bridge.send_mission_control("ABORT")
                        ros_bridge.send_cmd_vel(0.0, 0.0)
                    sync_control_mode()
                    await broadcast(
                        make_log(
                            "INFO", f"[Gamepad] Mode operasi diubah ke {new_mode}."
                        )
                    )
            elif evt_type == "gamepad_vel":
                if state.manual_source == "JOYSTICK":
                    if evt.get("active") and not state.estop:
                        if state.mode != "MANUAL":
                            state.mode = "MANUAL"
                            ros_bridge.send_mission_control("ABORT")
                            sync_control_mode()
                            await broadcast(
                                make_log(
                                    "INFO",
                                    "[Gamepad] Deadman ditekan -> Mode diubah ke MANUAL.",
                                )
                            )
                        if not state.teleop_joy_active:
                            scale = 1.0 if evt.get("turbo") else 0.65
                            lin = float(evt.get("lin_norm", 0.0)) * state.max_speed * scale
                            ang = float(evt.get("ang_norm", 0.0)) * 1.2 * scale
                            state.target_linear_vel = max(
                                -state.max_speed, min(state.max_speed, lin)
                            )
                            state.target_angular_vel = max(-1.5, min(1.5, ang))
                        state.last_cmd_time = now
                        state.failsafe_triggered = False
                    elif not state.teleop_joy_active:
                        state.target_linear_vel = 0.0
                        state.target_angular_vel = 0.0
                        state.last_cmd_time = now

        # Fail-safe Watchdog & velocity ramping pada mode MANUAL
        # (Aktif untuk WEB, atau untuk JOYSTICK bila teleop_twist_joy_node tidak berjalan)
        if state.mode == "MANUAL" and (
            state.manual_source == "WEB" or not state.teleop_joy_active
        ):
            publish_manual = (
                ros_bridge.send_cmd_vel
                if state.manual_source == "WEB"
                else ros_bridge.send_joy_cmd_vel
            )
            if state.estop:
                state.target_linear_vel = 0.0
                state.target_angular_vel = 0.0
                state.linear_vel = 0.0
                state.angular_vel = 0.0
            else:
                since_cmd_ms = (now - state.last_cmd_time) * 1000.0
                if since_cmd_ms > state.failsafe_timeout_ms and (
                    state.target_linear_vel != 0.0
                    or state.target_angular_vel != 0.0
                    or state.linear_vel != 0.0
                    or state.angular_vel != 0.0
                ):
                    state.target_linear_vel = 0.0
                    state.target_angular_vel = 0.0
                    state.linear_vel = 0.0
                    state.angular_vel = 0.0
                    publish_manual(0.0, 0.0)
                    if not state.failsafe_triggered:
                        state.failsafe_triggered = True
                        await broadcast(
                            make_log(
                                "WARN",
                                f"Fail-safe aktif: tidak ada perintah > {state.failsafe_timeout_ms}ms",
                            )
                        )
                else:
                    lin_rate = 0.60 if state.target_linear_vel == 0.0 else 0.25
                    ang_rate = 2.50 if state.target_angular_vel == 0.0 else 1.20
                    state.linear_vel = round(
                        _ramp(state.linear_vel, state.target_linear_vel, lin_rate * dt),
                        4,
                    )
                    state.angular_vel = round(
                        _ramp(
                            state.angular_vel, state.target_angular_vel, ang_rate * dt
                        ),
                        4,
                    )
                    publish_manual(state.linear_vel, state.angular_vel)

        ros_snap = ros_bridge.get_snapshot()
        if ros_snap is not None:
            state.ros_active = True
            state.joy_connected = bool(ros_snap.get("joy_connected", False))
            state.mux_active = bool(ros_snap.get("mux_active", False))
            state.teleop_joy_active = bool(ros_snap.get("teleop_joy_active", False))
            state.motor_rpm_left = ros_snap["rpm_left"]
            state.motor_rpm_right = ros_snap["rpm_right"]
            state.mission_state = ros_snap["mission_state"]
            if ros_snap["mission_waypoint_id"] > 0:
                state.active_waypoint = ID_TO_WAYPOINT.get(
                    ros_snap["mission_waypoint_id"],
                    f"CP{ros_snap['mission_waypoint_id']}",
                )
            if ros_snap["odom_received"]:
                state.pos_x = ros_snap["x"]
                state.pos_y = ros_snap["y"]
                state.heading_deg = ros_snap["heading"]
                if state.mode != "MANUAL" or (
                    state.manual_source == "JOYSTICK" and state.teleop_joy_active
                ):
                    state.linear_vel = ros_snap["linear"]
                    state.angular_vel = ros_snap["angular"]
        else:
            state.ros_active = False
            # Fallback simulasi jika ROS 2 (rclpy) tidak aktif
            if state.estop:
                state.linear_vel = 0.0
                state.angular_vel = 0.0
                state.mission_state = "ESTOP"
            elif state.mode == "AUTO":
                state.mission_state = "NAVIGATING"
                state.linear_vel = round(0.65 + 0.15 * math.sin(elapsed * 0.8), 2)
                state.angular_vel = round(0.2 * math.cos(elapsed * 0.5), 2)
                state.heading_deg = (
                    state.heading_deg + state.angular_vel * 8.0
                ) % 360.0
                rad = math.radians(state.heading_deg)
                state.pos_x = max(
                    0.5,
                    min(9.5, state.pos_x + math.cos(rad) * state.linear_vel * interval),
                )
                state.pos_y = max(
                    0.5,
                    min(5.5, state.pos_y + math.sin(rad) * state.linear_vel * interval),
                )
            elif state.mode == "IDLE":
                state.mission_state = "IDLE"
                state.linear_vel = 0.0
                state.angular_vel = 0.0
            elif state.mode == "MANUAL":
                state.mission_state = "MANUAL"
                rad = math.radians(state.heading_deg)
                state.heading_deg = (
                    state.heading_deg + state.angular_vel * 25.0 * interval
                ) % 360.0
                state.pos_x = max(
                    0.5,
                    min(9.5, state.pos_x + math.cos(rad) * state.linear_vel * interval),
                )
                state.pos_y = max(
                    0.5,
                    min(5.5, state.pos_y + math.sin(rad) * state.linear_vel * interval),
                )

            # Konversi kecepatan linear/angular -> estimasi RPM motor kiri & kanan
            base_rpm = state.linear_vel * 120.0
            diff_rpm = state.angular_vel * 35.0
            state.motor_rpm_left = round(base_rpm - diff_rpm, 1)
            state.motor_rpm_right = round(base_rpm + diff_rpm, 1)

        if connected_clients:
            payload = {
                "type": "telemetry",
                "ts": time.time(),
                "mode": state.mode,
                "manual_source": state.manual_source,
                "joy_connected": state.joy_connected,
                "estop": state.estop,
                "ros_active": state.ros_active,
                "mission_state": state.mission_state,
                "failsafe_triggered": state.failsafe_triggered,
                "speed": {
                    "linear": round(state.linear_vel, 2),
                    "angular": round(state.angular_vel, 2),
                    "rpm_left": state.motor_rpm_left,
                    "rpm_right": state.motor_rpm_right,
                },
                "pose": {
                    "x": round(state.pos_x, 2),
                    "y": round(state.pos_y, 2),
                    "heading": round(state.heading_deg, 1),
                    "active_waypoint": state.active_waypoint,
                },
                "rpi": get_rpi_stats(),
                "config": {
                    "max_speed": state.max_speed,
                    "failsafe_timeout_ms": state.failsafe_timeout_ms,
                    "telemetry_hz": state.telemetry_hz,
                },
            }
            await broadcast(payload)

        await asyncio.sleep(interval)


@app.on_event("startup")
async def on_startup() -> None:
    ros_bridge.start()
    asyncio.create_task(telemetry_loop())


@app.on_event("shutdown")
async def on_shutdown() -> None:
    ros_bridge.stop()


@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket) -> None:
    """Endpoint WebSocket dua arah untuk kontrol operator dengan interlock keselamatan.

    Aturan gating perintah fisik:
    - `estop`: mengunci/melepas `state.estop`; saat aktif langsung menolkan kecepatan,
      mengirim `ABORT` misi, dan menerbitkan stop ke `/cmd_vel` + `/cmd_vel_web`.
    - `set_mode` / `set_manual_source`: selalu menghentikan kecepatan & membatalkan misi
      (`ABORT`) saat pindah ke `IDLE`/`MANUAL` atau ganti sumber `JOYSTICK <-> WEB`.
    - `cmd_vel`: hanya diproses saat `mode == "MANUAL"`, `manual_source == "WEB"`, dan
      `not estop`, dengan clamping `[-max_speed, +max_speed]` [m/s] dan `[-1.5, +1.5]` [rad/s].
    - `heartbeat`: me-refresh `last_cmd_time` agar watchdog manual tidak memutus gerak.
    - `set_waypoint`: hanya dikirim ke `/mission/goal` saat `mode == "AUTO"` dan `not estop`.
    """
    await ws.accept()
    connected_clients.add(ws)
    bridge_mode = (
        "ROS 2 Bridge aktif"
        if ros_bridge.running
        else "Mode simulasi aktif (rclpy tidak terdeteksi)"
    )
    await ws.send_text(
        json.dumps(
            make_log("INFO", f"Dashboard terhubung ke Raspberry Pi 5 ({bridge_mode}).")
        )
    )

    try:
        while True:
            raw = await ws.receive_text()
            msg = json.loads(raw)
            msg_type = msg.get("type")

            if msg_type == "ping":
                await ws.send_text(
                    json.dumps({"type": "pong", "client_ts": msg.get("client_ts")})
                )

            elif msg_type == "estop":
                active = bool(msg.get("active", True))
                state.estop = active
                sync_control_mode()
                if active:
                    state.target_linear_vel = 0.0
                    state.target_angular_vel = 0.0
                    state.linear_vel = 0.0
                    state.angular_vel = 0.0
                    ros_bridge.send_mission_control("ABORT")
                    ros_bridge.send_estop_stop()
                    await broadcast(
                        make_log(
                            "ERROR",
                            "EMERGENCY STOP DIAKTIFKAN! Semua motor dihentikan.",
                        )
                    )
                else:
                    await broadcast(
                        make_log("INFO", "Emergency Stop dilepas. Siap dioperasikan.")
                    )

            elif msg_type == "set_mode":
                new_mode = str(msg.get("mode", "IDLE")).upper()
                if new_mode in {"IDLE", "MANUAL", "AUTO"}:
                    state.mode = new_mode
                    state.failsafe_triggered = False
                    state.last_cmd_time = time.monotonic()
                    if new_mode in {"IDLE", "MANUAL"}:
                        state.target_linear_vel = 0.0
                        state.target_angular_vel = 0.0
                        state.linear_vel = 0.0
                        state.angular_vel = 0.0
                        ros_bridge.send_mission_control("ABORT")
                        ros_bridge.send_cmd_vel(0.0, 0.0)
                    sync_control_mode()
                    if new_mode == "MANUAL":
                        src_label = (
                            "Joystick Rexus"
                            if state.manual_source == "JOYSTICK"
                            else "Tombol Web"
                        )
                        await broadcast(
                            make_log(
                                "INFO", f"Mode operasi diubah ke MANUAL ({src_label})."
                            )
                        )
                    else:
                        await broadcast(
                            make_log("INFO", f"Mode operasi diubah ke {new_mode}.")
                        )

            elif msg_type == "set_manual_source":
                new_source = str(msg.get("source", "JOYSTICK")).upper()
                if new_source in {"JOYSTICK", "WEB"}:
                    state.manual_source = new_source
                    state.failsafe_triggered = False
                    state.last_cmd_time = time.monotonic()
                    state.target_linear_vel = 0.0
                    state.target_angular_vel = 0.0
                    state.linear_vel = 0.0
                    state.angular_vel = 0.0
                    ros_bridge.send_cmd_vel(0.0, 0.0)
                    sync_control_mode()
                    src_label = (
                        "Joystick (Rexus Asta GX150 V2)"
                        if new_source == "JOYSTICK"
                        else "Tombol Web / Keyboard"
                    )
                    await broadcast(
                        make_log(
                            "INFO", f"Sumber kontrol manual diubah ke {src_label}."
                        )
                    )

            elif msg_type == "cmd_vel":
                state.last_cmd_time = time.monotonic()
                state.failsafe_triggered = False
                if (
                    state.mode == "MANUAL"
                    and state.manual_source == "WEB"
                    and not state.estop
                ):
                    lin = max(
                        -state.max_speed,
                        min(state.max_speed, float(msg.get("linear", 0.0))),
                    )
                    ang = max(-1.5, min(1.5, float(msg.get("angular", 0.0))))
                    state.target_linear_vel = lin
                    state.target_angular_vel = ang

            elif msg_type == "heartbeat":
                state.last_cmd_time = time.monotonic()

            elif msg_type == "set_waypoint":
                wp_id = str(msg.get("waypoint_id", "")).strip()
                if wp_id and state.mode == "AUTO" and not state.estop:
                    state.active_waypoint = wp_id
                    sent_id = ros_bridge.send_mission_goal(wp_id)
                    if sent_id is not None:
                        await broadcast(
                            make_log(
                                "INFO",
                                f"Target misi /mission/goal dikirim: {wp_id} (ID {sent_id}).",
                            )
                        )
                    else:
                        await broadcast(
                            make_log("INFO", f"Target waypoint diubah ke {wp_id}.")
                        )

            elif msg_type == "update_config":
                state.max_speed = max(
                    0.1, min(3.0, float(msg.get("max_speed", state.max_speed)))
                )
                state.failsafe_timeout_ms = max(
                    100,
                    min(
                        5000,
                        int(msg.get("failsafe_timeout_ms", state.failsafe_timeout_ms)),
                    ),
                )
                state.telemetry_hz = max(
                    1, min(20, int(msg.get("telemetry_hz", state.telemetry_hz)))
                )
                ros_bridge.send_limits(state.max_speed, state.failsafe_timeout_ms)
                await broadcast(
                    make_log(
                        "INFO",
                        f"Konfigurasi diperbarui: max={state.max_speed} m/s, failsafe={state.failsafe_timeout_ms}ms, {state.telemetry_hz}Hz.",
                    )
                )

    except WebSocketDisconnect:
        connected_clients.discard(ws)
    except Exception:
        connected_clients.discard(ws)


# Sajikan hasil build Svelte secara langsung dari FastAPI
if STATIC_DIR.exists() and (STATIC_DIR / "index.html").exists():
    app.mount("/", StaticFiles(directory=str(STATIC_DIR), html=True), name="static")
else:

    @app.get("/")
    async def missing_build() -> HTMLResponse:
        return HTMLResponse(
            """
            <html>
              <body style="font-family: sans-serif; background: #0f172a; color: #e2e8f0; padding: 2rem;">
                <h2>Frontend belum di-build</h2>
                <p>Jalankan perintah berikut di folder <code>frontend/</code>:</p>
                <pre style="background:#1e293b; padding:1rem; border-radius:8px;">npm install && npm run build</pre>
                <p>Setelah itu refresh halaman ini.</p>
              </body>
            </html>
            """
        )
