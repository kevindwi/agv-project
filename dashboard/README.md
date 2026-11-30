# AGV IoT Dashboard (Raspberry Pi 5 + ROS 2 Jazzy)

Stack:
- **Backend**: Python + FastAPI + Uvicorn + `rclpy` ROS 2 Bridge (otomatis fallback ke mode simulasi jika ROS 2 tidak di-source)
- **Frontend**: Svelte + Tailwind CSS

## 1. Build Frontend (sekali saja, bisa di laptop atau RPi 5)

```bash
cd frontend
pnpm install
pnpm run build
```

Output build otomatis masuk ke `backend/static/`.

## 2. Jalankan Backend dengan ROS 2 Bridge

Agar `rclpy` dan `agv_interfaces` terbaca oleh Python backend:

```bash
source /opt/ros/jazzy/setup.bash
source ~/dev/agv-project/ros2_ws/install/setup.bash

cd ~/dev/agv-project/dashboard/backend
python3 -m venv .venv --system-site-packages
source .venv/bin/activate
pip install -r requirements.txt

uvicorn main:app --host 0.0.0.0 --port 8000 --workers 1
```

Buka browser dari laptop di jaringan yang sama:
`http://<IP-RASPBERRY-PI>:8000`

> **Catatan:** Jika dijalankan tanpa `source` ROS 2, backend tetap berjalan otomatis dalam **mode simulasi (`SIM`)** untuk menguji tampilan UI.

## 3. Mode Development (Opsional di Laptop)

Jalankan backend (`uvicorn main:app --reload`) dan frontend (`pnpm dev`) secara bersamaan. Vite otomatis meneruskan koneksi `/ws` ke port `8000`.
