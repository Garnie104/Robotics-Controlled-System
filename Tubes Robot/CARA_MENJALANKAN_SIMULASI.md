# Panduan Cepat Menjalankan Simulasi ROS 2 & Gazebo 11

Cheat-sheet singkat untuk menjalankan simulasi **Dual-Arm Mobile Robot (`dual_arm_orchard`)** di Windows melalui **WSL2 Ubuntu 22.04**.

---

## 1. Perintah Utama (Copy–Paste di PowerShell)

### Demo Lengkap (Rekomendasi Presentasi — `5row_dynamic`)

Membuka **Gazebo 11** + **RViz2** + **pita jalur *real-time* hijau/merah & *beacon* target**:

```powershell
wsl -d Ubuntu-22.04 -- bash -lc "source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash && ros2 launch dual_arm_orchard orchard_gazebo.launch.py scenario:=5row_dynamic rviz:=true show_paths:=true"
```

### Pilihan Skenario Lain

Ganti nilai `scenario:=` sesuai kebutuhan:

* `3row` — *baseline* 3 koridor (12 pohon, 2× *refill*).
* `5row_full` — 5 koridor + *cross-aisle* tengah (20 pohon kering, 4× *refill*).
* `5row_selective` — 5 koridor, 12 pohon kering + 8 pohon lembap (`SKIP`, 2× *refill*).
* `5row_dynamic` — sama seperti `5row_selective` + **2 peti dinamis mendadak** (LiDAR `/scan` + *live replanning*).

```powershell
wsl -d Ubuntu-22.04 -- bash -lc "source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash && ros2 launch dual_arm_orchard orchard_gazebo.launch.py scenario:=5row_selective rviz:=true show_paths:=true"
```

### Mode Ringan (RViz2 Saja, Tanpa Gazebo Physics)

```powershell
wsl -d Ubuntu-22.04 -- bash -lc "source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash && ros2 launch dual_arm_orchard orchard_rviz.launch.py scenario:=5row_dynamic"
```

### Opsi Tambahan

* Sembunyikan pita jalur visual di Gazebo: tambahkan `show_paths:=false`.
* Tanpa jendela RViz2 (Gazebo saja): ganti `rviz:=false`.
* Tutup otomatis saat misi selesai: tambahkan `auto_exit:=true`.
* **Mode terus-menerus (*standby*) + penguapan tanah otomatis:** tambahkan `continuous:=true evaporation_rate:=0.08`. Default keduanya mati (`false` dan `0.0`), sehingga perintah standar di atas tetap berhenti normal dan otomatis menyimpan CSV, `summary_metrics.json`, serta grafik.

### Mode Demo Interaktif Penuh (Berjalan Terus + Penguapan Otomatis)

```powershell
wsl -d Ubuntu-22.04 -- bash -lc "source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash && ros2 launch dual_arm_orchard orchard_gazebo.launch.py scenario:=5row_dynamic rviz:=true show_paths:=true continuous:=true evaporation_rate:=0.08"
```

---

## 2. Arti Warna & Indikator di Gazebo 11 & RViz2

* **Pita Hijau solid** → satu-satunya jalur aktif pilihan **A\*** yang akan dilalui robot.
* **Pita Merah putus-putus** → rute lama yang batal saat LiDAR mendeteksi peti dinamis (*live replanning*).
* **Cincin & Pin Biru-Cyan** → lokasi target (`STOP_x` atau `REFILL_STATION`) yang sedang dituju.
* **Kipas Biru di depan robot** → sinar sensor **LiDAR 2D (`/scan`)**.
* **Cincin Hijau-Aqua + Bola Hijau di atas tajuk pohon** → pohon yang **sudah selesai disiram** (di RViz2 disertai label `OK <ID> (<volume> L)`). Otomatis hilang jika pohon dibuat kering lagi atau menguap.
* **Batang Indikator 3D di atas robot (`viz_tank_bar`)** → **sisa air tangki 60 L** *real-time* (memiliki 3 garis skala `25%`, `50%`, `75%`):
  * **Biru-cyan** → air `> 50%`
  * **Kuning** → air `25–50%`
  * **Merah** → air `< 25%` (segera mengisi ulang ke silo biru)
* **Teks HUD di RViz2** → status FSM (`NAV_TO_TREE`, `SPRAY_VIRTUAL`, `REFILLING`, `STANDBY`), sisa air dalam liter & persen, jumlah pohon tersiram, dan jumlah *replan*.

---

## 3. Trik Demo Interaktif (Saat Presentasi 6 Jan 2027)

### A. Rintangan Dinamis, *Defer & Retry*, dan *LiDAR Ray-Clearing*

* **Geser peti magenta saat simulasi berjalan:** tekan tombol **`T`** (*Translation Mode*) di Gazebo → klik kotak magenta → tarik ke jalan lain. Jika peti digeser menjauh dari jalan, sinar LiDAR (`5` scan berturut-turut) otomatis menghapus jejak rintangan tersebut (*ray-clearing*).
* **Tambah rintangan baru:** klik ikon **Kotak (`Box`)** di toolbar atas Gazebo → taruh di atas jalan raya (tinggi minimal `0,25 m`).
* **Jika satu target diblokir total:** setelah `3× [REPLAN FAILED]`, robot otomatis **menunda (*defer*) target itu ke ujung antrean**, menyiram pohon lain yang terjangkau dulu, lalu **kembali mencoba** target yang tertunda (maksimal `3×` percobaan ulang; jika tetap buntu dicatat `[BLOCKED PERMANENTLY]`).

### B. Mengubah Status Kelembapan Pohon Saat Simulasi Berjalan

Buka **jendela terminal kedua**, masuk ke WSL2 dan *source* ROS 2 dulu (cukup sekali):

```powershell
wsl -d Ubuntu-22.04
source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
```

Setelah itu, kirim perintah yang diinginkan (ambang target kelembapan standar: **`32.0%`**; `< 32.0%` = kering/disiram, `>= 32.0%` = lembap/dilewati):

* **Keringkan satu pohon** (jika sebelumnya sudah hijau tersiram, penanda hijaunya hilang dan robot akan menjadwalkannya lagi):

```bash
ros2 topic pub --once /set_tree_moisture std_msgs/msg/String "{data: '{\"id\": \"T03\", \"moisture_pct\": 28.8}'}"
```

* **Basahkan satu pohon** (jika sedang dituju dan tidak ada pohon kering lain di titik itu, robot langsung **berhenti & membatalkan rute di tengah jalan** lalu lanjut ke target lain):

```bash
ros2 topic pub --once /set_tree_moisture std_msgs/msg/String "{data: '{\"id\": \"T01\", \"moisture_pct\": 34.0}'}"
```

* **Ubah beberapa pohon sekaligus (batch):**

```bash
ros2 topic pub --once /set_tree_moisture std_msgs/msg/String "{data: '{\"trees\": [{\"id\": \"T03\", \"moisture_pct\": 28.8}, {\"id\": \"T04\", \"moisture_pct\": 29.0}]}'}"
```

* **Nyalakan / matikan penguapan otomatis secara langsung** (contoh `0.08` %/detik; `0.0` = mati; pohon dijadwalkan ulang saat turun `>= 0.5%` di bawah target):

```bash
ros2 topic pub --once /set_tree_moisture std_msgs/msg/String "{data: '{\"evaporation_rate\": 0.08}'}"
```

* **Akhiri mode `continuous:=true` secara rapi** (tetap menyimpan CSV, `summary_metrics.json`, dan grafik):

```bash
ros2 topic pub --once /set_tree_moisture std_msgs/msg/String "{data: '{\"action\": \"STOP_MISSION\"}'}"
```

* **Pantau status sisa air & pohon tersiram secara *real-time*:**

```bash
ros2 topic echo /mission_viz_state
```

---

## 4. Berhenti, Reset, & Bersihkan Proses Macet

* **Berhenti normal:** tekan `Ctrl + C` di jendela PowerShell.
* **Reset simulasi:** hentikan dulu, lalu jalankan ulang perintah di Bagian 1.
* **Jika ada proses Gazebo/ROS nyangkut di latar belakang:**

```powershell
wsl -d Ubuntu-22.04 -- bash -lc "pkill -9 -f 'gzserver|gzclient|dual_arm_orchard|astar_nav|fsm_logger|dual_arm_ik|dynamic_obstacle_manager|path_visualizer|robot_state_publisher|spawn_entity' || true"
```

---

## 5. Sinkron & Rebuild Setelah `git pull`

Jika ada perubahan kode (`scripts/`, `launch/`, `config/`, `urdf/`, `worlds/`) dari GitHub:

```powershell
wsl -d Ubuntu-22.04 -- bash -lc "set -e; SRC='/mnt/c/Users/LENOVO/Documents/Robotic & Controlled System/Tubes Robot/ros2_ws/src/dual_arm_orchard'; DST=\"\$HOME/ros2_ws/src/dual_arm_orchard\"; rm -rf \"\$DST\" && cp -r \"\$SRC\" \"\$DST\" && find \"\$DST/scripts\" -name '*.py' -exec chmod +x {} + && cd ~/ros2_ws && source /opt/ros/humble/setup.bash && rm -rf build install log && colcon build --symlink-install"
```

### Jalankan 15 Uji Unit Otomatis (~1–2 detik)

```powershell
python -m unittest discover -s "Tubes Robot/ros2_ws/src/dual_arm_orchard/test" -v
```
