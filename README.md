# Robotics & Controlled System (CEH4C3)

Repositori ini berisi seluruh materi perkuliahan, penugasan, telaah literatur ilmiah, dokumen Capstone Design pendukung, serta proyek tugas besar (Tubes) untuk mata kuliah **Robotics and Intelligent System (CEH4C3)** - Program Studi S1 Teknik Komputer, Fakultas Teknik Elektro, Universitas Telkom.

---

## 📁 Struktur Direktori

```text
Robotic & Controlled System/
├── Assesment 1/              # Telaah paper dan FGD Perakitan Robotik (Robotic Assembly)
├── Assesment 2/              # Telaah komprehensif strategi kontrol manipulator robot
├── Dokumen Capstone Design/  # Dokumen CD-1 & CD-2 pendukung awal
├── Dokumentasi_Proyek/       # Panduan ROS 2, ringkasan handoff & spesifikasi perhitungan matematis
├── Materi/                   # Bahan ajar kuliah (Lecture 1a s/d Lecture 9 + transkrip Minggu 10 & diskusi dosen)
├── Referensi/                # Kumpulan PDF jurnal acuan paper akhir
├── Tubes Robot/              # Tugas Besar: Dual-Arm Mobile Robot (ROS 2 Humble + Gazebo 11 + RViz2)
│   └── ros2_ws/src/dual_arm_orchard/  # Paket simulasi ROS 2 (URDF, STL, world, nodes, results)
├── .gitattributes            # Aturan line-ending LF untuk seluruh skrip & konfigurasi ROS 2
└── README.md
```

---

## 📝 Catatan Perubahan & Perbaikan Terbaru (Changelog untuk Tim)

> **Tanggal Pembaruan:** 29 Desember 2026 — Hasil **audit menyeluruh** kode ROS 2, URDF, *world*, metrik, diagram, dan paper (belum termasuk slide PPT sesuai arahan). Seluruh 4 skenario kini **lulus uji fisika penuh di Gazebo 11 (`RTF = 1,00×`)**.

### Ringkasan Perbaikan Bug & Peningkatan Teknis
1. **Perbaikan Blocker WSL2 & Build (`CRLF` → `LF`, `.gitattributes`, `package.xml`):**
   - Mengonversi seluruh skrip Python, YAML, URDF, `.world`, dan `.material` dari CRLF (`\r\n`) ke LF (`\n`) agar tidak lagi *crash* `/usr/bin/env: 'python3\r': No such file or directory`.
   - Menambahkan `.gitattributes` di root repo agar line-ending selalu LF saat di-*pull* di Windows maupun Linux.
   - Melengkapi `<exec_depend>` di `package.xml` (`gazebo_msgs`, `tf2_ros`, `builtin_interfaces`).
2. **Sinkronisasi Jam Simulasi (`ROS 2 Sim-Clock`) & `RTF = 1,00×`:**
   - Memperbaiki `real_time_update_rate` dari `1000` → `500` di kedua file `.world` sehingga Gazebo 11 berjalan akurat `1,00×` (sebelumnya `2,00×` sehingga laporan waktu terpotong separuh).
   - Mengganti seluruh `time.monotonic()` di `fsm_logger.py` dan `astar_nav.py` ke **ROS Clock (`self.get_clock().now()`)** sehingga durasi misi dan integrator katup solenoid 20 Hz akurat dan tidak bergantung kecepatan CPU/RTF.
3. **Perbaikan Lengan Dual-Arm & Nozzle (`dual_arm_robot.urdf`, `dual_arm_ik.py`, `sim_kinematic_bridge.py`):**
   - Menambahkan sendi pergelangan *leveling* (`left_nozzle_joint`, `right_nozzle_joint`, total **6 sendi**) agar *nozzle* selalu mengarah lurus ke bawah ($-Z$, deviasi **`0,00°`**) — sebelumnya *fixed* dan menyemprot horizontal saat $H = 1{,}2\text{ m}$.
   - Memperbaiki pose *stow* agar **tidak saling silang "X"** (celah antar-ujung **`18,65 cm`**, `5 cm` di atas tangki).
   - Memperbaiki bug durasi kumulatif `gazebo_ros_joint_pose_trajectory` (`4 × 0,20 s = 0,80 s`) dan **menunggu umpan balik `/joint_states` aktual** sebelum menyemprot (`SPRAYING`) dan melipat (`STOWED`). **Lag lengan saat mulai menyiram turun dari `~85 cm` menjadi `0,00–0,01 cm`**, dan galat aktual *nozzle* menjadi **`≤ 0,89 cm`** (target `≤ 3,0 cm`).
4. **Perbaikan LiDAR `/scan`, Rem Darurat, & Anti-Macet (`astar_nav.py`, `orchard_core.py`):**
   - Menambahkan `is_on_detectable_road(static_margin=0.14)` agar **peti dinamis di tepi jalan** ikut terdeteksi (sebelumnya *blind-spot* pinggir jalan) tanpa memicu *false positive* dinding statis.
   - Menurunkan filter *self-hit* dari `0,72 m` → `0,46 m` dengan proteksi sel robot (`protect_cell`) dan menambahkan **rem darurat (`< 0,65 m`) + fase mundur `RECOVER_BACK` ($0{,}40\text{ m}$)** sebelum *live replanning* A\*.
   - Memperbaiki *stale `active_goal`* dan membatasi `[REPLAN FAILED]` (maks 3× lalu `FAILED` bersih dan lanjut ke titik berikutnya).
   - Memperketat toleransi henti (`dist < 1,5 cm`, `yaw < 0,012 rad`) dan menaikkan kecepatan jelajah (`0,85 m/s`).
5. **Perbaikan Stabilitas FSM, Edge-Case & Akurasi Metrik (`fsm_logger.py`, `orchard_core.py`):**
   - Memperbaiki *deadlock* permanen pada `auto_exit:=true` (menggunakan flag `exit_requested` + loop `spin_once()`, kini seluruh skenario keluar bersih **`exit code = 0`**).
   - Menambahkan *startup handshake* menunggu subscriber `/nav_goal` dan `/arm_command` aktif sebelum memulai misi.
   - Menangani *edge-case*: peta `0` pohon kering (tidak lagi `ValueError`), *refill* awal saat tangki `< stop pertama` (`k = 0` di DP), validasi `stop > tank_cap`, grid terblokir total, serta *runtime tank safety check* (`+0,35 L`).
   - Menghapus faktor pengali ajaib `* 1,08` pada *baseline* `Naive Fixed Sweep`, memisahkan perhitungan *apples-to-apples* DP vs *Local Fixed*, dan menambahkan pencatatan node hasil *replan* (`replan_nodes_expanded_total`).
6. **Perbaikan Aset World, Dosis, Launch & Grafik (`generate_5corridors_assets.py`, `.world`, `.launch.py`, `.rviz`):**
   - Menambahkan **4 dinding keliling** (`wall_south/north/west/east`) pada kedua `.world` agar 1:1 dengan YAML.
   - Membuat papan koordinat khusus 5-koridor **`Label_T01_5ROW..T20_5ROW`** (memperbaiki 7/12 papan koordinat yang sebelumnya salah menampilkan koordinat 3-koridor).
   - Menyesuaikan kelembapan `T03, T06, T15, T19` menjadi `28,9%` agar seluruh kebutuhan air VRI 5-koridor berada di **`10–15 L`** (aktual maks **`14,49 L`**).
   - Menambahkan `use_sim_time: True` pada `rviz2`, `-Y syaw` pada `spawn_entity.py`, `ParameterValue` pada `auto_exit`, serta memperbarui pusat grid/kamera `.rviz` untuk peta 5 koridor.
   - Memperbaiki tampilan `fig_2` (stack waktu *replan* + kotak batas `< 50 ms`), `fig_3` (legenda tinggi pohon tidak menutupi batang), dan `fig_4` (garis batas `15 L` + label status detour).
7. **Pembaruan Diagram, Paper & Dokumentasi:**
   - Memperbarui **`Gambar_1_Arsitektur_Sistem`** (`.drawio` & `.png`), **`Gambar_2_Flowchart_Sistem`** (`.drawio` & `.png`), dan **`Gambar_3_Simulasi_Gazebo_3D.png`** (tangkapan layar terbaru arena 5 koridor + 4 dinding keliling + peti dinamis + robot 6-sendi di Gazebo 11).
   - Menambahkan skrip uji unit & integritas aset otomatis **`test/test_orchard_core.py`** (13 pengujian `unittest`/`pytest` tanpa dependensi tambahan).
   - Memperbarui **`Laporan_Akhir_Paper_Tubes`** (`.md`, `.docx`, `.pdf`) dan menyelaraskan **`PANDUAN_IMPLEMENTASI_SIMULASI_ROS.md`** serta **`RINGKASAN_TRANSISI_DAN_HANDOFF.md`** dengan kondisi terbaru.

### Cara Menjalankan Setelah `git pull` (Untuk Rekan Tim)
```bash
git pull origin main
cd "Tubes Robot/ros2_ws"
rm -rf build install log
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash

# Jalankan uji unit & integritas aset otomatis (~0.5 detik):
python3 -m unittest discover -s src/dual_arm_orchard/test -v

# Contoh menjalankan 4 skenario di Gazebo 11 + RViz2:
ros2 launch dual_arm_orchard orchard_gazebo.launch.py scenario:=3row rviz:=true
ros2 launch dual_arm_orchard orchard_gazebo.launch.py scenario:=5row_full rviz:=true
ros2 launch dual_arm_orchard orchard_gazebo.launch.py scenario:=5row_selective rviz:=true
ros2 launch dual_arm_orchard orchard_gazebo.launch.py scenario:=5row_dynamic rviz:=true

# Atau mode ringan RViz2 tanpa Gazebo physics:
ros2 launch dual_arm_orchard orchard_rviz.launch.py scenario:=5row_dynamic
```

> **Catatan Path WSL2:** Jika *workspace* berada di path yang mengandung spasi (seperti `TUBES robot`), **Gazebo 11** memuat semua mesh STL dengan normal (`model://`), namun plugin *resource retriever* RViz2 bisa menampilkan pesan gagal muat mesh (`file:///...`). Jika ingin seluruh mesh STL tampil sempurna di RViz2 juga, simpan/symlink *workspace* di path tanpa spasi (mis. `~/tubes_ws`).

---

## 📑 Rincian Konten Repositori

### 1. `Assesment 1`
* **Paper Rujukan:** *Recent progress and challenges of key technologies in robotic assembly* (Longhui Qin, *Chinese Journal of Mechanical Engineering*, 2026).
* **Dokumen Laporan:** [Assesment Robotika dan sistem cerdas.pdf](Assesment%201/Assesment%20Robotika%20dan%20sistem%20cerdas.pdf)

### 2. `Assesment 2`
* **Paper Rujukan:** *In-Depth Review of Advanced Control Strategies and Cutting-Edge Trends in Robot Manipulators* (Sherif I. Abdelmaksoud, dkk. - *IEEE Access*, 2024).
* **Dokumen Laporan:** [Assesment Robotika 2.pdf](Assesment%202/Assesment%20Robotika%202.pdf)

### 3. `Dokumen Capstone Design`
* [CD 1 - Analisis Permasalahan](Dokumen%20Capstone%20Design/CD%201%20-%20ANALISIS%20PERMASALAHAN%20PENYIRAMAN%20MANUAL%20PADA%20KEBUN%20JERUK%20LIMAU%20DI%20CIBERES%20SUBANG.pdf) & [CD 2 - Spesifikasi & Batasan Desain](Dokumen%20Capstone%20Design/CD%202%20-%20ANALISIS%20PERMASALAHAN%20PENYIRAMAN%20MANUAL%20PADA%20KEBUN%20JERUK%20LIMAU%20DI%20CIBERES%20SUBANG.pdf).

### 4. `Materi`
* Seluruh slide presentasi dosen (Lecture `1a` s/d Lecture `9`, 15 file `.ppsx`).
* Transkrip lengkap pertemuan Minggu 10 ([transkrip_lengkap_mata_kuliah_robotika.md](Materi/transkrip_lengkap_mata_kuliah_robotika.md)) dan transkrip diskusi bimbingan Pak Agung ([transkrip_diskusi_path_planning_pak_agung.md](Materi/transkrip_diskusi_path_planning_pak_agung.md)).

### 5. `Tubes Robot` & `Dokumentasi_Proyek`
* **Topik Resmi:** *Shortest Path Implementation on Robotic*
* **Judul Proyek:** Perancangan dan Simulasi 3D *Dual-Arm Mobile Robot* Berbasis ROS 2 untuk Navigasi A\* Adaptif dan Penyiraman Presisi pada Perkebunan Jeruk Limau
* **Dokumen Utama:**
  * [Laporan_Akhir_Paper_Tubes_v2.md](Tubes%20Robot/Laporan_Akhir_Paper_Tubes_v2.md) ([.docx](Tubes%20Robot/Laporan_Akhir_Paper_Tubes_v2.docx) | [.pdf](Tubes%20Robot/Laporan_Akhir_Paper_Tubes_v2.pdf)) — **versi lengkap terbaru (7 halaman IEEE lega, template mengikuti v1)** dengan Abstrak ID+EN, Rumusan Masalah, Tinjauan Pustaka, 16 persamaan matematis OMML bernomor `(1)–(16)`, 8 tabel *booktabs* (`TABEL I–VIII`), 11 gambar (termasuk 4 peta lintasan, skema kinematika engsel & respons `/joint_states`; tanpa `fig_2_routing_benchmark.png`), statistik agregat `n = 56`, uji stres/edge-case, dan `15/15` uji unit.
  * [Laporan_Akhir_Paper_Tubes.md](Tubes%20Robot/Laporan_Akhir_Paper_Tubes.md) ([.docx](Tubes%20Robot/Laporan_Akhir_Paper_Tubes.docx) | [.pdf](Tubes%20Robot/Laporan_Akhir_Paper_Tubes.pdf)) — *versi sebelumnya tetap disimpan utuh*.
  * [Gambar_1_Arsitektur_Sistem.png](Tubes%20Robot/Gambar_1_Arsitektur_Sistem.png) ([.drawio](Tubes%20Robot/Gambar_1_Arsitektur_Sistem.drawio)), [Gambar_2_Flowchart_Sistem.png](Tubes%20Robot/Gambar_2_Flowchart_Sistem.png) ([.drawio](Tubes%20Robot/Gambar_2_Flowchart_Sistem.drawio)), [Gambar_3_Simulasi_Gazebo_3D.png](Tubes%20Robot/Gambar_3_Simulasi_Gazebo_3D.png)
  * [Gambar_Geometri_DualArm_2DoF.png](Tubes%20Robot/Gambar_Geometri_DualArm_2DoF.png) & [Gambar_Respons_Sendi_DualArm.png](Tubes%20Robot/Gambar_Respons_Sendi_DualArm.png) *(gaya LaTeX TikZ/PGFPlots, 400 DPI)*
  * [SPESIFIKASI_DAN_PERHITUNGAN_SIMULASI.md](Dokumentasi_Proyek/SPESIFIKASI_DAN_PERHITUNGAN_SIMULASI.md), [PANDUAN_IMPLEMENTASI_SIMULASI_ROS.md](Dokumentasi_Proyek/PANDUAN_IMPLEMENTASI_SIMULASI_ROS.md), [RINGKASAN_TRANSISI_DAN_HANDOFF.md](Dokumentasi_Proyek/RINGKASAN_TRANSISI_DAN_HANDOFF.md)

#### Ringkasan Hasil Uji Terverifikasi di Gazebo 11 Physics (`RTF = 1,00×`)

| Skenario | Pohon Aktif / Skip | Waktu Sim (s) | Laju (s/pohon) | Jarak Trail (m) | Hemat vs Naive | Node A\* vs Dijkstra | Galat IK Maks (cm) | Replan | Tabrakan |
| :--- | :---: | ---: | ---: | ---: | ---: | ---: | ---: | :---: | :---: |
| **`3row`** | 12 / 0 | 243,30 | 20,28 | 81,96 | 36,07% | 1.088 vs 2.161 (−49,65%) | **0,84** | 0 | **0** |
| **`5row_full`** | 20 / 0 | 404,70 | 20,24 | 157,26 | 38,23% | 3.233 vs 8.031 (−59,74%) | **0,89** | 0 | **0** |
| **`5row_selective`** | 12 / 8 | 275,40 | 22,95 | 100,46 | **42,98%** | 1.965 vs 5.305 (−62,96%) | **0,75** | 0 | **0** |
| **`5row_dynamic`** | 12 / 8 | 313,10 | 26,09* | 118,65 | 32,66% | 1.965 vs 5.305 (−62,96%) | **0,75** | **4** (`0,48 ms`) | **0** |

*\*Termasuk 2 detour penuh menghindari peti dinamis `dyn_obs_1` dan `dyn_obs_2` via LiDAR 2D `/scan`. Seluruh 4 skenario juga terverifikasi `max_wrist_tilt_deg = 0,00°`, `min_trunk_dry_clearance ≥ 34,8 cm`, `max_dose_error_pct ≤ 3,16%`, `max_astar_leg_compute_ms ≤ 1,92 ms`, dan `exit_code = 0` (`auto_exit:=true`).*
