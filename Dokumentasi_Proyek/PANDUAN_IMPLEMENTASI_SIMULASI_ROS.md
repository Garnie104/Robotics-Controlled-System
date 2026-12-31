# Panduan Teknis Simulasi ROS 2 (Untuk Rekan Tim)

Panduan ini disusun sebagai acuan praktis untuk rekan tim yang baru melakukan `git pull` guna menjalankan *build*, uji cepat, dan simulasi 3D **Dual-Arm Mobile Robot** (`dual_arm_orchard`) pada **ROS 2 Humble + Gazebo 11 + RViz2**.

> **Baca juga konteks keputusan proyek:** [RINGKASAN_TRANSISI_DAN_HANDOFF.md](RINGKASAN_TRANSISI_DAN_HANDOFF.md) dan spesifikasi angka lengkap di [SPESIFIKASI_DAN_PERHITUNGAN_SIMULASI.md](SPESIFIKASI_DAN_PERHITUNGAN_SIMULASI.md).
> **Prinsip desain:** Tetap ringan & fokus pada *path planning* serta *dual-arm IK* (**tanpa** kamera/OpenCV/ArUco/SLAM, **tanpa** simulasi fluida air fisik). Persepsi rintangan dinamis menggunakan **LiDAR 2D (`/scan`)**.

---

## 1. Status Implementasi & Lingkungan

Seluruh kode simulasi, dunia 3D, skenario uji, dan data hasil fisika penuh **Gazebo 11** (`RTF = 1,00×`) **sudah selesai diimplementasikan dan tervalidasi**.

* **OS:** Ubuntu 22.04 LTS (Native / WSL2 dengan ruang kosong minimal 15–20 GB).
* **ROS:** **ROS 2 Humble Hawksbill** (`ros-humble-desktop`).
* **Simulator 3D:** **Gazebo 11** (`gazebo_ros_pkgs`, `real_time_update_rate = 500`, `max_step_size = 0,002 s` → `RTF = 1,00×`) dan **RViz2** (`use_sim_time: True`).
* **Bahasa & Library Python:** Python 3 (`rclpy`, `numpy`, `matplotlib`, `pyyaml`, `csv`, `unittest`).

---

## 2. Struktur Paket `dual_arm_orchard`

```text
Tubes Robot/ros2_ws/src/dual_arm_orchard/
├── urdf/          # dual_arm_robot.urdf (differential drive + 6 sendi: bahu, siku, leveling wrist + lidar_link)
├── worlds/        # orchard_3corridors.world (3 koridor, 12 pohon) & orchard_5corridors.world (5 koridor, 20 pohon, 4 dinding keliling)
├── config/        # 4 YAML skenario (3row, 5row_full, 5row_selective, 5row_dynamic) & dual_arm_orchard.rviz
├── materials/     # Tekstur & material papan label pohon (termasuk Label_T01_5ROW..T20_5ROW)
├── meshes/        # Aset visual 3D STL robot & komponen
├── scripts/
│   ├── orchard_core.py               # VRI neraca air tanah, IK/FK 2-DoF, C-space, is_on_detectable_road, A*/Dijkstra, DP/greedy
│   ├── astar_nav.py                  # Navigasi ortogonal sim-clock, filter /scan, rem darurat RECOVER_BACK, live replanning
│   ├── dual_arm_ik.py                # Kendali 6 sendi (termasuk leveling wrist), delta timing Gazebo, sinkronisasi /joint_states
│   ├── dynamic_obstacle_manager.py   # Memunculkan peti rintangan dinamis via /spawn_entity & penanda RViz2
│   ├── sim_kinematic_bridge.py       # Jembatan kinematik 50 Hz (6 sendi) + raycast sintetis 2D /scan (10 Hz)
│   ├── fsm_logger.py                 # FSM sim-clock, startup handshake WAIT_READY, katup 20 Hz, auto_exit, CSV/JSON/PNG
│   └── generate_5corridors_assets.py # Generator ulang YAML/world/label 5 koridor
├── test/
│   └── test_orchard_core.py          # 13 uji unit & integritas aset otomatis (unittest / pytest)
├── launch/        # orchard_gazebo.launch.py & orchard_rviz.launch.py
└── results/       # Output telemetry CSV, summary_metrics.json, dan 4 grafik Matplotlib per skenario
```

---

## 3. Spesifikasi Teknis Utama

1. **Robot URDF (6-Sendi + LiDAR 2D):**
   * Sasis *differential drive* `0,72 × 0,50 m` (jarak roda `0,54 m`, diameter roda `0,22 m`), tangki virtual `60 L`.
   * Dual-Arm 2-DoF ($L_1 = L_2 = 0{,}45\text{ m}$, tinggi bahu `0,56 m`) ditambah sendi pergelangan *revolute* `left/right_nozzle_joint` agar *nozzle* selalu tegak lurus `-Z` (**0,00°**).
   * Posisi lipat (*non-crossing stow*): $\theta_1 = 1{,}50\text{ rad}$, $\theta_2 = 2{,}78\text{ rad}$ (celah antar-ujung `18,65 cm`, `5 cm` di atas tangki).
   * Sensor `lidar_link` di depan sasis (`xyz = [0,34; 0; 0,17] m`), `121` sinar, `±120°`, `0,22–4,50 m`, `10 Hz`.
2. **Navigasi, Live Replanning, & Rem Darurat:**
   * Toleransi berhenti akhir rapat (`< 1,5 cm` atau `< 3,5 cm` *along-track*, yaw `< 0,012 rad`).
   * Deteksi `/scan` menggunakan `is_on_detectable_road(static_margin=0.14)` agar peti di tepi jalan tetap terdeteksi tanpa *false positive* dinding statis, dengan perlindungan sel robot (`protect_cell`).
   * Rem darurat aktif bila ada objek di sektor depan `< 0,65 m` → mundur `RECOVER_BACK` (`0,40 m`) → panggil ulang A\*.
3. **FSM & Dosis Virtual VRI:**
   * Berbasis **ROS 2 Simulation Clock** (`/clock`), dilengkapi *startup handshake* `WAIT_READY` dan `auto_exit` bersih.
   * Integrator katup solenoid virtual `20 Hz` (*ramp-up* `0,08 s`, *shutoff lag* `0,05 s`) dengan margin keamanan tangki `+0,35 L`.

---

## 4. Perintah Build, Uji Cepat, dan Menjalankan Simulasi (WSL2)

### A. Build Workspace

```bash
source /opt/ros/humble/setup.bash
cd "/mnt/c/Users/daffa/Documents/TUBES robot/Tubes Robot/ros2_ws"
colcon build --packages-select dual_arm_orchard
source install/setup.bash
```

### B. Jalankan Uji Unit Otomatis (~1 detik)

```bash
python3 -m unittest discover -s "/mnt/c/Users/daffa/Documents/TUBES robot/Tubes Robot/ros2_ws/src/dual_arm_orchard/test" -v
```

*(Bisa juga dijalankan memakai `pytest` jika terpasang.)*

### C. Jalankan 4 Skenario di Gazebo 11 / RViz2

```bash
# 1) Arena 5 koridor + rintangan dinamis (Gazebo 11 + RViz2 berdampingan)
ros2 launch dual_arm_orchard orchard_gazebo.launch.py scenario:=5row_dynamic rviz:=true

# 2) Mode otomatis berhenti & menyimpan hasil (mis. 3row / 5row_full / 5row_selective / 5row_dynamic)
ros2 launch dual_arm_orchard orchard_gazebo.launch.py scenario:=3row gui:=false rviz:=false auto_exit:=true

# 3) Mode ringan RViz2 (kinematik bridge 50 Hz + LiDAR sintetis 10 Hz)
ros2 launch dual_arm_orchard orchard_rviz.launch.py scenario:=5row_selective
```

> **Catatan WSL2 dengan spasi pada path:** Gazebo 11 memuat file STL robot dengan normal melalui `model://`, tetapi **RViz2** dapat menampilkan pesan gagal muat *mesh* jika path folder mengandung spasi (`.../TUBES robot/...`). Jika ingin visualisasi *mesh* RViz2 bebas pesan tersebut, buat *symlink* tanpa spasi (mis. `ln -s "/mnt/c/Users/daffa/Documents/TUBES robot" ~/tubes_robot`).

---

## 5. Skenario Uji & Berkas Hasil Resmi

Seluruh hasil uji *end-to-end* **Gazebo 11** (`avg_rtf = 0,997×–0,998×`, `0` tabrakan, `exit code = 0`) tersimpan di `Tubes Robot/ros2_ws/src/dual_arm_orchard/results/scenarios/`:

| Skenario           |  Koridor / Pohon  | Waktu (s/Pohon) |               Hemat vs Naive |  A\* vs Dij. Node |   Replan   | IK Maks (cm) | Wrist (°) |
| :----------------- | :----------------: | --------------: | ---------------------------: | ----------------: | :---------: | -----------: | ---------: |
| `3row`           |       3 / 12       |           20,28 | 36,07% (`-9,26%` vs local) |           -49,65% |      0      |         0,84 |     0,00° |
| `5row_full`      |       5 / 20       |           20,24 |                       38,23% |           -59,74% |      0      |         0,89 |     0,00° |
| `5row_selective` | 5 / 12 dry, 8 skip |           22,95 |             **42,98%** | **-62,96%** |      0      |         0,75 |     0,00° |
| `5row_dynamic`   | 5 / 12 dry, 2 peti |  26,09 (detour) |                       32,66% | **-62,96%** | 4 (0,48 ms) |         0,75 |     0,00° |

---

## 6. Sisa Pekerjaan Tim (Menjelang Presentasi)

1. Merekam video demo cadangan (30–60 detik) skenario `5row_dynamic` di Gazebo 11 + RViz2.
2. Menyusun **slide PPT presentasi** ringkas berdasarkan `Tubes Robot/Laporan_Akhir_Paper_Tubes.pdf` (jangan menampilkan dokumen paper penuh terus-menerus saat presentasi).
