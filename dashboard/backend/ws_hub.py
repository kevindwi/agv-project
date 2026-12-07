"""Manajemen klien WebSocket, helper log, dan telemetri sistem Raspberry Pi 5."""

from __future__ import annotations

import json
import time
from typing import Any

from fastapi import WebSocket
import psutil


def make_log(level: str, message: str) -> dict[str, Any]:
    return {
        "type": "log",
        "ts": time.time(),
        "level": level,
        "message": message,
    }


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
        temp_c = 48.5
    return {"cpu": round(cpu_pct, 1), "temp": round(temp_c, 1)}


class WebSocketHub:
    """Mengelola daftar klien WebSocket aktif dan broadcast payload JSON."""

    def __init__(self) -> None:
        self._clients: set[WebSocket] = set()

    @property
    def has_clients(self) -> bool:
        return bool(self._clients)

    async def connect(self, ws: WebSocket) -> None:
        await ws.accept()
        self._clients.add(ws)

    def disconnect(self, ws: WebSocket) -> None:
        self._clients.discard(ws)

    async def send_one(self, ws: WebSocket, payload: dict[str, Any]) -> None:
        await ws.send_text(json.dumps(payload))

    async def broadcast(self, payload: dict[str, Any]) -> None:
        if not self._clients:
            return
        data = json.dumps(payload)
        stale: list[WebSocket] = []
        for client in list(self._clients):
            try:
                await client.send_text(data)
            except Exception:
                stale.append(client)
        for client in stale:
            self._clients.discard(client)
