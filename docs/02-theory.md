# 02 — Landasan Teori & Pemodelan Matematis

Dokumen ini merangkum seluruh teori rekayasa, persamaan matematis, dan algoritma yang digunakan dalam proyek AGV v2. Setiap sub-bab dilengkapi **contoh perhitungan numerik nyata** memakai parameter fisik robot ini ($D = 0{,}15\text{ m}$, $b = 0{,}48\text{ m}$, $\text{CPR} = 900$, $\theta_{\text{pitch}} = 65^\circ$, $d_{\text{offset}} = 0{,}45\text{ m}$) serta tautan langsung ke implementasi kodenya.

---

## 1. Kinematika Differential Drive Mobile Robot (DDMR)

Robot menggunakan konfigurasi **Differential Drive** dengan dua roda penggerak independen (kiri dan kanan) pada satu poros serta roda bebas (*caster*) sebagai penyeimbang. Sistem mengikuti konvensi koordinat **ROS REP-103**:
- $+X$: maju ke depan robot,
- $+Y$: ke sisi kiri robot,
- $+\theta$ / $+\omega$: rotasi berlawanan arah jarum jam (*Counter-Clockwise* / belok kiri).

### 1.1 Kinematika Maju (*Forward Kinematics*)
Dari kecepatan tangensial roda kiri $v_L$ dan roda kanan $v_R$ ($\text{m/s}$) dengan jarak antar-pusat roda (*wheel track*) $b$:

$$v = \frac{v_R + v_L}{2}, \qquad \omega = \frac{v_R - v_L}{b}$$

### 1.2 Kinematika Balik (*Inverse Kinematics*)
Untuk mencapai target kecepatan linier $v$ ($\text{m/s}$) dan kecepatan sudut $\omega$ ($\text{rad/s}$), kecepatan masing-masing roda adalah:

$$v_L = v - \frac{\omega \cdot b}{2}, \qquad v_R = v + \frac{\omega \cdot b}{2}$$

Di Arduino Mega ([`kinematics.h`](../firmware/lib/kinematics/kinematics.h)), kecepatan roda diubah menjadi **target pulsa encoder per siklus kontrol** $\Delta t = 0{,}1\text{ s}$:

$$s_{\text{tick}} = \frac{\pi D}{\text{CPR}}, \qquad T_L = \frac{v_L \cdot \Delta t}{s_{\text{tick}}}, \qquad T_R = \frac{v_R \cdot \Delta t}{s_{\text{tick}}}$$

### Contoh Numerik (Robot Aktual)
Diketahui $D = 0{,}15\text{ m}$, $b = 0{,}48\text{ m}$, $\text{CPR} = 30 \times 30 = 900\text{ pulsa/rev}$, dan $\Delta t = 0{,}1\text{ s}$:
1. Jarak per pulsa:
   $$s_{\text{tick}} = \frac{\pi \times 0{,}15}{900} \approx 5{,}236 \times 10^{-4}\text{ m/tick}\;(0{,}5236\text{ mm/tick})$$
2. Perintah maju sambil belok kiri ($v = 0{,}20\text{ m/s}$, $\omega = +0{,}50\text{ rad/s}$):
   $$v_L = 0{,}20 - \frac{0{,}50 \times 0{,}48}{2} = 0{,}08\text{ m/s} \implies T_L = \frac{0{,}08 \times 0{,}1}{5{,}236 \times 10^{-4}} \approx 15{,}28\text{ ticks/100ms}$$
   $$v_R = 0{,}20 + \frac{0{,}50 \times 0{,}48}{2} = 0{,}32\text{ m/s} \implies T_R = \frac{0{,}32 \times 0{,}1}{5{,}236 \times 10^{-4}} \approx 61{,}12\text{ ticks/100ms}$$

---

## 2. Odometri & Fusi Sensor (Encoder + IMU BNO055)

Implementasi berada di [`diff_drive_odom.py`](../ros2_ws/src/agv_hardware/agv_hardware/core/diff_drive_odom.py) dan driver BNO055 di [`bno055.cpp`](../firmware_imu/src/bno055.cpp).

### 2.1 Integrasi Midpoint (Runge-Kutta Orde-2)
Jika dalam satu interval roda kiri menghasilkan $\Delta n_L$ tick dan roda kanan $\Delta n_R$ tick:

$$\Delta d_L = \Delta n_L \cdot s_{\text{tick}}, \qquad \Delta d_R = \Delta n_R \cdot s_{\text{tick}}, \qquad \Delta s = \frac{\Delta d_L + \Delta d_R}{2}$$

Untuk mengurangi kesalahan diskretisasi saat robot bergerak melengkung, proyeksi ke bidang global $(x, y)$ memakai sudut titik tengah $\theta_{\text{mid}}$:

$$x_{k+1} = x_k + \Delta s \cos(\theta_{\text{mid}}), \qquad y_{k+1} = y_k + \Delta s \sin(\theta_{\text{mid}})$$

### 2.2 Fusi Orientasi IMU BNO055 (`IMUPLUS` 6-DOF)
Sensor Bosch BNO055 pada ESP32-S3 dijalankan dalam mode **`IMUPLUS` (`0x08`)**, yaitu fusi hardware **6-DOF (Gyroscope + Accelerometer) tanpa Magnetometer**. Magnetometer sengaja dinonaktifkan karena medan magnet motor DC dan sasis logam AGV menyebabkan distorsi *hard-iron/soft-iron* yang besar pada arah kompas.

BNO055 mengirim quaternion mentah $q_{\text{raw}} = \text{int16} / 2^{14}$ (`16384.0`) yang dinormalisasi ($q = q_{\text{raw}} / \|q_{\text{raw}}\|$ dengan syarat $\|q_{\text{raw}}\| \ge 10^{-4}$). Ekstraksi sudut yaw $\psi_{\text{raw}}$ dilakukan melalui:

$$\psi_{\text{raw}} = \operatorname{atan2}\!\left(2(q_w q_z + q_x q_y),\; 1 - 2(q_y^2 + q_z^2)\right)$$

Agar pose tidak melompat saat startup maupun saat kabel IMU tersambung kembali (*reconnect*), diterapkan **Auto-Zero Heading Offset**:

$$\psi_{\text{offset}} = \operatorname{wrap}\!\left(\psi_{\text{raw}} - s \cdot \theta_{\text{terakhir}}\right), \qquad \theta_k = \operatorname{wrap}\!\left(s \cdot \operatorname{wrap}(\psi_{\text{raw}} - \psi_{\text{offset}})\right)$$

dengan fungsi pembungkus sudut ke $[-\pi, \pi]$: $\operatorname{wrap}(\alpha) = \operatorname{atan2}(\sin\alpha, \cos\alpha)$, dan $s \in \{+1, -1\}$ adalah faktor `invert_imu_yaw`.

- **Saat IMU aktif ($\Delta t_{\text{imu}} \le 0{,}5\text{ s}$):** $\theta_{\text{mid}} = \theta_k - \frac{1}{2}\omega_z \min(\Delta t, 0{,}15)$.
- **Fallback otomatis (saat IMU timeout):** $\Delta\theta = \frac{\Delta d_R - \Delta d_L}{b}$, $\theta_{\text{mid}} = \theta_k + \frac{\Delta\theta}{2}$, dan $\theta_{k+1} = \operatorname{wrap}(\theta_k + \Delta\theta)$.

### Contoh Numerik (Kalibrasi 2 Meter & 360°)
- **Jalan lurus $2{,}0\text{ m}$:** $\Delta n_L = \Delta n_R = \frac{2{,}0}{5{,}236 \times 10^{-4}} \approx 3820\text{ ticks}$.
- **Putar $360^\circ$ ($2\pi\text{ rad}$) di tempat (mode fallback encoder):**
  $$\Delta d_R - \Delta d_L = 2\pi \cdot b = 2\pi \times 0{,}48 \approx 3{,}016\text{ m} \implies \Delta n_R = -\Delta n_L \approx \frac{1{,}508}{5{,}236 \times 10^{-4}} \approx 2880\text{ ticks}$$

---

## 3. Computer Vision — Deteksi Garis Pemandu

Implementasi berada di [`line_extractor.py`](../ros2_ws/src/agv_perception/agv_perception/core/line_extractor.py).

### 3.1 Pipeline Pemrosesan Citra
1. **Region of Interest (ROI):** Memotong area lantai bagian bawah frame $320 \times 240$ agar pantulan lampu plafon diabaikan:
   - ROI normal: vertikal $70\%\text{–}90\%$ ($y \in [168, 216]$), horizontal $20\%\text{–}80\%$ ($x \in [64, 256]$, lebar $W_{\text{ROI}} = 192\text{ px}$).
   - *Wide ROI* (aktif otomatis saat `SEEKING_LINE`): horizontal diperlebar ke $5\%\text{–}95\%$ ($x \in [16, 304]$, $W_{\text{ROI}} = 288\text{ px}$).
2. **Gaussian Blur ($5 \times 5$):** Meredam derau frekuensi tinggi (tekstur lantai/speckle) sebelum thresholding.
3. **Otsu's Adaptive Thresholding (`THRESH_BINARY_INV + THRESH_OTSU`):** Memilih nilai ambang optimal $t^*$ secara otomatis berdasarkan histogram ROI dengan memaksimalkan varians antar-kelas (*between-class variance*):
   $$\sigma_B^2(t) = w_0(t)\,w_1(t)\,\big(\mu_0(t) - \mu_1(t)\big)^2, \qquad t^* = \arg\max_{t} \sigma_B^2(t)$$
   Inversi biner (`BINARY_INV`) mengubah lakban hitam (intensitas rendah) menjadi piksel putih ($255$) pada citra biner $B(x,y)$.
4. **Image Moments & Error Ternormalisasi:**
   $$M_{00} = \sum_x \sum_y B(x,y), \qquad M_{10} = \sum_x \sum_y x \cdot B(x,y), \qquad c_x = \frac{M_{10}}{M_{00}}$$
   Garis dianggap valid bila $M_{00} > 100$. Galat posisi garis dinormalisasi ke rentang $[-1{,}0,\; +1{,}0]$:
   $$e = \frac{c_x - W_{\text{ROI}}/2}{W_{\text{ROI}}/2}$$

### Contoh Numerik
Pada ROI normal ($W_{\text{ROI}} = 192\text{ px}$, pusat $= 96\text{ px}$), jika centroid garis berada di $c_x = 120\text{ px}$ (bergeser ke kanan):
$$e = \frac{120 - 96}{96} = +0{,}25$$
Dengan PID kemudi (`kp = 0.4`, `kd = 0.06`), perintah sudut proporsional adalah $\omega = -K_p \cdot e = -0{,}4 \times 0{,}25 = -0{,}10\text{ rad/s}$ (berputar ke kanan / CW agar bodi robot kembali ke tengah garis).

---

## 4. Computer Vision — Pose Estimation ArUco & Dynamic Creep

Implementasi berada di [`aruco_estimator.py`](../ros2_ws/src/agv_perception/agv_perception/core/aruco_estimator.py) dan [`mission_fsm.py`](../ros2_ws/src/agv_mission/agv_mission/core/mission_fsm.py).

### 4.1 Model Kamera Pinhole & Perspective-n-Point (PnP)
Titik 3D sudut marker $\mathbf{P}_c = [X, Y, Z]^T$ pada koordinat kamera diproyeksikan ke piksel gambar $(u, v)$ melalui matriks intrinsik kamera $K$:

$$s \begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} X \\ Y \\ Z \end{bmatrix}$$

Untuk kamera `320×240` pada [`control.yaml`](../ros2_ws/src/agv_bringup/config/control.yaml), parameter intrinsik hasil kalibrasi papan catur (diskalakan $0{,}5\times$ dari `640×480`) adalah $f_x \approx 395{,}82\text{ px}$, $f_y \approx 396{,}71\text{ px}$, $c_x \approx 149{,}20\text{ px}$, $c_y \approx 106{,}59\text{ px}$, ditambah 5 koefisien distorsi lensa $(k_1, k_2, p_1, p_2, k_3)$.

Dengan ukuran sisi fisik marker `DICT_4X4_50` sebesar $L = 0{,}10\text{ m}$, `cv2.aruco.estimatePoseSingleMarkers` menyelesaikan masalah **PnP** untuk menghasilkan vektor translasi $\mathbf{t} = [t_x, t_y, t_z]^T$:
- `distance_m` $= t_z$ (jarak sepanjang sumbu optik kamera dalam meter),
- `lateral_offset_m` $= t_x$ (pergeseran lateral kiri/kanan terhadap sumbu kamera, dipakai untuk memeriksa `center_tolerance_m = 0.05 m`).

### 4.2 Geometri *Dynamic Creep* ke Pusat Persimpangan
Kamera terpasang di depan poros roda sejauh $d_{\text{offset}} = 0{,}45\text{ m}$ dan dimiringkan menghadap lantai sebesar $\theta_{\text{pitch}} = 65^\circ$. Ketika marker persimpangan terpicu pada jarak optik $Z$, poros roda robot masih tertinggal di belakang persimpangan. Jarak maju (*creep*) yang harus ditempuh robot dihitung secara trigonometri:

$$d_{\text{creep}} = \max\!\left(0,\; Z \cdot \cos(\theta_{\text{pitch}}) + d_{\text{offset}}\right)$$

### Contoh Numerik
Saat marker CP2 terpicu pada $Z = 0{,}65\text{ m}$ dengan $\theta_{\text{pitch}} = 65^\circ$ dan $d_{\text{offset}} = 0{,}45\text{ m}$:
$$d_{\text{creep}} = 0{,}65 \times \cos(65^\circ) + 0{,}45 \approx 0{,}65 \times 0{,}4226 + 0{,}45 \approx 0{,}725\text{ m}$$
`mission_node` mengirim `MotionCommand(CMD_CREEP_LINE, target_distance_m=0.725)` sehingga [`CreepLineBehavior`](../ros2_ws/src/agv_control/agv_control/core/behaviors/creep_line.py) memandu robot maju di atas garis hingga jarak Euclidean odometri $\sqrt{(x-x_0)^2 + (y-y_0)^2} \ge 0{,}725\text{ m}$, menempatkan poros roda tepat di tengah persimpangan sebelum berbelok.

---

## 5. Teori Kontrol Gerak (Cascade PID, Slew Limiter, & LCTT)

Sistem menerapkan **kontrol bertingkat (*cascaded control*)** dengan dua loop terpisah:

```mermaid
flowchart LR
    ERR["Error Garis e [-1..1]"] --> OUTER["Outer Loop: PID Kemudi\n(ROS 2, 20 Hz, Kp=0.4 Kd=0.06)"]
    OUTER -->|"omega [rad/s]"| MUX["CmdVelMux + Clamping"]
    MUX -->|"C,v,w (UART)"| KIN["Inverse Kinematics\n(Mega 2560)"]
    KIN -->|"Target Ticks"| INNER["Inner Loop: PID Roda L/R\n(Mega, 10 Hz, Kp=0.2 Kf=0.0)"]
    INNER -->|"PWM [-255..255]"| MOT["Motor DC + Roda"]
    MOT -->|"Encoder Ticks"| INNER
```

### 5.1 PID Diskrit dengan Anti-Windup & Slot Feedforward
Pada kedua loop ([`pid.py`](../ros2_ws/src/agv_control/agv_control/core/pid.py) dan [`pid_controller.cpp`](../firmware/lib/pid/pid_controller.cpp)):

$$I_k = \operatorname{clamp}\!\left(I_{k-1} + e_k\,\Delta t,\; -I_{\max},\; +I_{\max}\right), \qquad D_k = \frac{e_k - e_{k-1}}{\Delta t}$$

$$u_k = K_f \cdot r_k + K_p\,e_k + K_i\,I_k + K_d\,D_k$$

- *Anti-windup clamping* mencegah akumulasi integral berlebihan saat motor tersaturasi.
- Pada firmware Mega, $K_f$ tersedia sebagai parameter opsional dengan nilai default `0.0` agar kalibrasi lantai tetap konsisten.

### 5.2 *Asymmetric Slew-Rate Limiter*
Untuk mencegah roda karet selip (*wheel slip*) saat akselerasi mendadak, [`AsymmetricSlewLimiter`](../ros2_ws/src/agv_control/agv_control/core/slew_limiter.py) membatasi perubahan kecepatan per langkah $\Delta t$ secara asimetris (pengereman lebih cepat dari akselerasi):

$$v_k = v_{k-1} + \operatorname{sign}(v_{\text{target}} - v_{k-1}) \cdot \min\!\big(|v_{\text{target}} - v_{k-1}|,\; a_{\text{aktif}}\,\Delta t\big)$$

Di [`control.yaml`](../ros2_ws/src/agv_bringup/config/control.yaml), mode manual memakai $a_{\text{accel}} = 0{,}25\text{ m/s}^2$ dan $a_{\text{decel}} = 0{,}60\text{ m/s}^2$ (angular $1{,}20$ vs $2{,}50\text{ rad/s}^2$).

### 5.3 Manuver Belok Inkremental & LCTT (*Line-Centering Turn Termination*)
Pada [`turn_maneuver.py`](../ros2_ws/src/agv_control/agv_control/core/behaviors/turn_maneuver.py), belok $90^\circ$ (`1.55 rad`) maupun putar balik $180^\circ$ (`3.10 rad`) dibagi menjadi dua fase:
1. **Fase Coarse Turn (`TURN`):** Mengakumulasi selisih sudut inkremental $\Theta_k = \Theta_{k-1} + d \cdot \operatorname{wrap}(\theta_k - \theta_{k-1})$ ($d \in \{+1, -1\}$) sehingga **kebal terhadap diskontinuitas $\pm\pi$**. Kecepatan putar melambat proporsional terhadap sisa sudut: $\omega = d \cdot \operatorname{clamp}(K_{\text{yaw}}(\Theta_{\text{target}} - \Theta_k),\; \omega_{\min},\; \omega_{\max})$.
2. **Fase Visual Lock (`SEEK_LINE` / LCTT):** Mengaktifkan *wide ROI* lalu:
   - Jika garis belum terlihat: melakukan **bidirectional sweep** (Fase 0 searah belok hingga $\ge 0{,}45\text{ rad}$, lalu Fase 1 berbalik arah hingga $+0{,}60\text{ rad}$ untuk menangkap kasus *overshoot*).
   - Jika garis terlihat: kontrol PD visual (`seek_kp = 0.45`, `seek_kd = 0.06`) dengan **active deadband braking** ($\omega = 0$) begitu $|e| \le 0{,}25$ selama `reacquire_frames = 2` frame berturut-turut.

### 5.4 Navigasi Planar Point-to-Point (Modul Opsional)
Pada [`goal_controller.py`](../ros2_ws/src/agv_control/agv_control/optional/goal_controller.py), posisi tujuan $(x_g, y_g, \theta_g)$ diubah ke koordinat polar:

$$\rho = \sqrt{(x_g - x)^2 + (y_g - y)^2}, \qquad \tilde{\psi} = \operatorname{wrap}\!\big(\operatorname{atan2}(y_g - y, x_g - x) - \theta\big)$$

Kecepatan maju dikalikan faktor $\max(0, \cos\tilde{\psi})$ agar robot otomatis melambat saat arah hadap menyimpang dari garis lurus menuju target.

---

## 6. Perencanaan Rute — Graf Topologi & Heading-Aware Dijkstra

Implementasi berada di [`graph_planner.py`](../ros2_ws/src/agv_mission/agv_mission/core/graph_planner.py) dengan peta [`track_graph.yaml`](../ros2_ws/src/agv_bringup/config/track_graph.yaml):

```mermaid
graph TB
    CP1((CP1<br/>Start)) <-->|"1.5 m (S/N)"| CP2((CP2<br/>T-Kiri))
    CP2 <-->|"2.0 m (E/W)"| CP3((CP3<br/>T-Kanan))
    CP3 <-->|"1.5 m (N/S)"| CP4((CP4<br/>Atas Kanan))
    CP2 <-->|"1.5 m (S/N)"| CP5((CP5<br/>Bawah Kiri))
    CP5 <-->|"2.0 m (E/W)"| CP6((CP6<br/>Bawah Kanan))
    CP6 <-->|"1.5 m (N/S)"| CP3
```

### 6.1 Ruang State Diperluas & Fungsi Biaya
Karena AGV tidak holonomik (arah hadap menentukan apakah suatu belokan butuh lurus, belok $90^\circ$, atau *u-turn* $180^\circ$), pencarian rute dilakukan pada ruang state $S = V \times \{N, E, S, W\}$ menggunakan **Dijkstra berbasis priority queue (`heapq`)**:

$$\Delta h = (\text{idx}(h_{\text{out}}) - \text{idx}(h_{\text{in}})) \bmod 4 \implies \begin{cases} 0 & \text{straight } (P = 0{,}0) \\ 1 & \text{right } (P = 0{,}3) \\ 2 & \text{u\_turn } (P = 2{,}0) \\ 3 & \text{left } (P = 0{,}3) \end{cases}$$

$$C_{\text{edge}} = d(u, v) + P_{\text{turn}}(\Delta h)$$

### Contoh Numerik (`CP1` menghadap `S` $\to$ `CP4`)
- Jalur `CP1 -> CP2 (S, 1.5 + 0.0) -> CP3 (E, 2.0 + 0.3) -> CP4 (N, 1.5 + 0.3)` memiliki total biaya $5{,}6$, menghasilkan:
  - `departure_action = "straight"`
  - `route_ids = [2, 3, 4]`
  - `route_actions = ["left", "left", "stop"]`

### 6.2 Debouncing Temporal & State Latching
Pada [`route_manager.py`](../ros2_ws/src/agv_mission/agv_mission/core/route_manager.py), marker hanya memicu aksi setelah terkonfirmasi minimal `confirm_frames = 3` kali dalam jendela `detection_timeout_sec = 1.5 s`, berada dalam `center_tolerance_m = 0.05 m`, dan `distance_m <= 0.70 m`. Setelah terpicu, ID dimasukkan ke `visited_ids` (*latch*) agar tidak memicu ulang (*anti-double-trigger*).

---

## 7. Rekayasa Keselamatan (*Safety Engineering*)

1. **Level-Triggered vs Edge-Triggered E-Stop:** Pada [`safety_fsm.cpp`](../firmware/src/app/safety_fsm.cpp), E-Stop fisik diperiksa berdasarkan *level* tegangan pin (`isActive()`), bukan sekadar transisi klik. Selama saklar darurat masih tertekan, reset perangkat lunak maupun tombol `RESET` fisik ditolak secara deterministik.
2. **Deadman Switch:** Pada [`gamepad_mapper.py`](../ros2_ws/src/agv_control/agv_control/core/gamepad_mapper.py), analog joystick hanya menghasilkan kecepatan bila operator secara aktif menahan tombol `LB` (normal $65\%$) atau `RB` (turbo $100\%$). Melepas tombol langsung menolkan perintah kecepatan.
3. **Defense-in-Depth Watchdog:** Timeout berlapis (`500 ms` di Mega, `800 ms` di `cmd_vel_mux_node`, `3.0 s` di `agv_supervisor_node`, dan `window.blur` di browser Svelte) memastikan kegagalan pada satu komponen selalu bermuara pada kondisi aman (*fail-safe zero velocity*).
