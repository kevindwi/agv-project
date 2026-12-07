# AGV IoT Dashboard v2 (FastAPI Thin Gateway + Svelte 5)

Dashboard monitoring dan kendali jarak jauh berbasis web untuk AGV v2. Backend bertindak sebagai **Thin Gateway** antara WebSocket (`/ws`) dan **100% Typed Topics ROS 2**, dengan fallback otomatis ke **Offline Simulator** jika `rclpy` tidak aktif.

## Struktur Modular

```text
dashboard/
├── backend/
│   ├── main.py            # FastAPI app, endpoint /ws, loop broadcast telemetri (1..20 Hz)
│   ├── ros_gateway.py     # Bridge ROS 2 (publish /agv/set_mode, /agv/set_estop, /agv/update_limits, /cmd_vel_web, /mission/goal)
│   ├── ws_hub.py          # Manajemen koneksi WebSocket & metrik CPU/RAM/suhu RPi 5
│   ├── simulator.py       # Simulator kinematika offline (aktif otomatis tanpa ROS 2)
│   └── static/            # Output build frontend Svelte 5
└── frontend/
    └── src/
        ├── App.svelte     # Shell utama (~109 baris)
        ├── lib/ws.js      # Client WebSocket dengan auto-reconnect & heartbeat
        ├── stores/agv.svelte.js   # State reaktif tunggal (Svelte 5 runes)
        └── components/    # HeaderBar, TelemetryPanel, ControlDeck, WaypointPanel, TrackMap, LogConsole, ConfigModal
```

## 1. Build Frontend

```bash
cd dashboard/frontend
npm install
npm run build
```

Output build otomatis ditempatkan di `dashboard/backend/static/`.

## 2. Jalankan Backend (Mode ROS 2 Produksi)

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash

cd dashboard/backend
uvicorn main:app --host 0.0.0.0 --port 8000 --workers 1
```

Akses melalui browser di jaringan yang sama: `http://<IP-RASPBERRY-PI>:8000`.

## 3. Mode Simulasi Offline & Development (Di Laptop)

Jika dijalankan tanpa `source` ROS 2, backend otomatis masuk ke mode simulasi:

```bash
# Terminal 1 — Backend (simulasi offline)
cd dashboard/backend
uvicorn main:app --host 0.0.0.0 --port 8000 --reload

# Terminal 2 — Frontend (hot-reload Vite, proxy /ws -> port 8000)
cd dashboard/frontend
npm run dev
```

Referensi protokol JSON `/ws`: [04. Kontrak Antarmuka](../docs/04-interfaces.md#5-protokol-websocket-dashboard-ws) | Panduan operasi & `systemd`: [05. Panduan Operasional](../docs/05-operations.md).
