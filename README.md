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
├── Materi/                   # Bahan ajar kuliah (Lecture 1a s/d Lecture 9 + transkrip Minggu 10)
├── Referensi/                # Kumpulan PDF jurnal acuan paper akhir
├── Tubes Robot/              # Tugas Besar: Dual-Arm Mobile Robot (ROS 2 Humble + Gazebo 3D)
│   └── ros2_ws/src/dual_arm_orchard/  # Paket simulasi ROS 2 (URDF, STL, world, nodes, results)
└── README.md
```

---

## 📑 Rincian Konten

### 1. `Assesment 1`
* **Paper Rujukan:** *Recent progress and challenges of key technologies in robotic assembly* (Longhui Qin, *Chinese Journal of Mechanical Engineering*, 2026).
* **Dokumen Laporan:** [Assesment Robotika dan sistem cerdas.pdf](Assesment%201/Assesment%20Robotika%20dan%20sistem%20cerdas.pdf)
* **Fokus:** Persepsi sensor (visual 2D/3D, F/T, taktil, fusi multimodal), jenis *end-effector*, strategi kontrol kontak, pembelajaran robot (*LfD, LfI/RL, Sim2Real*), metrik evaluasi, serta hasil Focus Group Discussion (FGD).

### 2. `Assesment 2`
* **Paper Rujukan:** *In-Depth Review of Advanced Control Strategies and Cutting-Edge Trends in Robot Manipulators* (Sherif I. Abdelmaksoud, dkk. - *IEEE Access*, 2024).
* **Dokumen Laporan:** [Assesment Robotika 2.pdf](Assesment%202/Assesment%20Robotika%202.pdf)
* **Fokus:** Pemodelan dinamika tautan (*rigid, flexible, rigid-flexible, multi-link*), 7 kerumitan matematis manipulator, metode kontrol modern (*SMC, LQR, ZNN, Observer-based, RL*), tren riset, serta identifikasi *research gap*.

### 3. `Dokumen Capstone Design`
* **Dokumen:**
  * [CD 1 - Analisis Permasalahan](Dokumen%20Capstone%20Design/CD%201%20-%20ANALISIS%20PERMASALAHAN%20PENYIRAMAN%20MANUAL%20PADA%20KEBUN%20JERUK%20LIMAU%20DI%20CIBERES%20SUBANG.pdf)
  * [CD 2 - Spesifikasi & Batasan Desain](Dokumen%20Capstone%20Design/CD%202%20-%20ANALISIS%20PERMASALAHAN%20PENYIRAMAN%20MANUAL%20PADA%20KEBUN%20JERUK%20LIMAU%20DI%20CIBERES%20SUBANG.pdf)
* **Fokus:** Analisis permasalahan penyiraman manual pada kebun jeruk limau (*Citrus amblycarpa*) di Desa Ciberes, Subang (~3.000 m², 500–600 pohon) serta penetapan batasan rekayasa (`C-01`–`C-05`) dan spesifikasi kuantitatif sistem irigasi (`S-01`–`S-14`).

### 4. `Materi`
* Seluruh slide presentasi interaktif dosen dari pertemuan awal hingga akhir (15 file `.ppsx`):
  * Lecture 1 (`1a`–`1d_2`): *Introduction to Robotics, Position & Orientation, Manipulator & Mobile Robot*
  * Lecture 2: *Basic Translation and Rotation Dynamics*
  * Lecture 3: *Kinematics (Links & Joints, D-H, Forward & Inverse)*
  * Lecture 4: *Path and Trajectory Planning*
  * Lecture 5 (`5a`–`5c`): *Robot Autonomy (Differential Drive, Perception & Vision, Paradigms)*
  * Lecture 6: *Robot Navigation (Topological, Bug, Grid-based A\*)*
  * Lecture 7: *Localization and Mapping (Kalman/Particle Filters, Occupancy Grid, SLAM)*
  * Lecture 8: *Multi Robot System & Swarm Robotics*
  * Lecture 9: *Start a Robotic Project / ROS*

### 5. `Tubes Robot` & `Dokumentasi_Proyek`
* **Topik Resmi:** *Shortest Path Implementation on Robotic*
* **Judul Proyek:** Perancangan dan Simulasi 3D *Dual-Arm Mobile Robot* Berbasis ROS untuk Navigasi Jalur Terpendek A* dan Penyiraman Presisi pada Perkebunan Jeruk Limau
* **Dokumen:**
  * [Laporan_Akhir_Paper_Tubes.md](Tubes%20Robot/Laporan_Akhir_Paper_Tubes.md) ([.docx](Tubes%20Robot/Laporan_Akhir_Paper_Tubes.docx) | [.pdf](Tubes%20Robot/Laporan_Akhir_Paper_Tubes.pdf))
  * [Laporan_Tahap_1_Perencanaan_Sistem.docx](Tubes%20Robot/Laporan_Tahap_1_Perencanaan_Sistem.docx) ([.pdf](Tubes%20Robot/Laporan_Tahap_1_Perencanaan_Sistem.pdf) | [.md](Tubes%20Robot/Laporan_Tahap_1_Perencanaan_Sistem.md))
  * [SPESIFIKASI_DAN_PERHITUNGAN_SIMULASI.md](Dokumentasi_Proyek/SPESIFIKASI_DAN_PERHITUNGAN_SIMULASI.md) — Spesifikasi fisik, rumus kebutuhan air per pohon, IK 2-DoF, dan hasil uji Gazebo 3D
  * [PANDUAN_IMPLEMENTASI_SIMULASI_ROS.md](Dokumentasi_Proyek/PANDUAN_IMPLEMENTASI_SIMULASI_ROS.md) & [RINGKASAN_TRANSISI_DAN_HANDOFF.md](Dokumentasi_Proyek/RINGKASAN_TRANSISI_DAN_HANDOFF.md)
  * [Resume_Diskusi_Tubes_Robotika.docx](Tubes%20Robot/Resume_Diskusi_Tubes_Robotika.docx) ([.pdf](Tubes%20Robot/Resume_Diskusi_Tubes_Robotika.pdf))

#### Simulasi 3D ROS 2 Humble (`Tubes Robot/ros2_ws/src/dual_arm_orchard/`)
* **Environment:** Ubuntu 22.04 LTS (Native / WSL2), **ROS 2 Humble**, Gazebo 11, RViz2, Python 3 (`rclpy`, `numpy`, `matplotlib`, `pyyaml`).
* **Fitur Utama:**
  * **Model 3D Detail (`meshes/`, `materials/`, `urdf/`, `worlds/`):** 11 mesh STL prosedural (UGV *differential drive*, tangki 60 L `tank_link`, lengan 2-DoF, nozzle *flat-fan* $60^\circ$, 12 pohon jeruk limau, *refill silo*, halangan statis), papan koordinat di tiap pohon (`T01`–`T12` + `REFILL`), serta jalur khusus $1{,}26\text{ m}$ dengan garis tengah kuning.
  * **Dosis Air Agronomis & Katup *Closed-Loop* 20 Hz (`scripts/orchard_core.py`, `fsm_logger.py`):** Perhitungan kebutuhan air per pohon berbasis keseimbangan air tanah zona akar ($10{,}165\text{--}14{,}917\text{ L}$).
  * **IK 2-DoF *Elbow-Up* (`scripts/dual_arm_ik.py`):** Penempatan nozzle di bawah tajuk langsung ke pita akar ($L_1=L_2=0{,}45\text{ m}$).
  * **Global Capacitated A\* & *Zero-Spin Road-Following* (`scripts/astar_nav.py`):** Optimasi urutan kunjungan 9 titik henti + 2 kali *refill* pada grid $C$-space $0{,}25\text{ m}$.
* **Hasil Uji Terverifikasi di Gazebo 3D (`results/`):**
  * Total lintasan **`83,333 m`** (hemat **`36,07%`** vs *Naive Fixed Sweep* `130,36 m` dan **`9,26%`** vs *Local Fixed A\** `91,838 m`), waktu hitung A\* maks **`1,504 ms`** (`< 50 ms`).
  * Galat posisi nozzle maks **`2,493 cm`** (`≤ 3,0 cm`), jarak kering ke batang min **`34,8 cm`**, galat dosis maks **`1,31%`** (`±5%`), laju kerja rata-rata **`11,69 s/pohon`** (`≤ 24 s/pohon`).
* **Cara Menjalankan (Ubuntu 22.04 / WSL2):**
  ```bash
  cd "Tubes Robot/ros2_ws"
  colcon build
  source install/setup.bash
  # Mode Gazebo 3D penuh:
  ros2 launch dual_arm_orchard orchard_gazebo.launch.py results_dir:="$(pwd)/src/dual_arm_orchard/results"
  # Atau mode RViz2 ringan:
  ros2 launch dual_arm_orchard orchard_rviz.launch.py results_dir:="$(pwd)/src/dual_arm_orchard/results"
  ```
