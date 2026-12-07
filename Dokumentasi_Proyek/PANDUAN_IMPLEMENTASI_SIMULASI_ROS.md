# Panduan Teknis Implementasi Simulasi ROS (Untuk Rekan Tim)

Panduan ini disusun khusus untuk rekan tim yang bertugas menyiapkan *environment* **ROS**, membangun simulasi 3D, dan mengambil data uji untuk **Section III & IV** pada `Tubes Robot/Laporan_Akhir_Paper_Tubes.md`.

> **Baca lebih dulu jika butuh konteks keputusan:** `Dokumentasi_Proyek/RINGKASAN_TRANSISI_DAN_HANDOFF.md`.  
> **Prinsip utama:** Jaga sistem tetap ringan (pakai *known map* 2D + pose simulator, **tanpa** kamera/OpenCV/ArUco/SLAM, **tanpa** simulasi fluida air fisik).

---

## 1. Spesifikasi *Environment* yang Disarankan

Agar seragam dan minim masalah kompatibilitas:
* **OS:** Ubuntu 22.04 LTS (Native / Dual Boot / VM / WSL2 dengan ruang kosong minimal **15–20 GB**).
* **ROS:** **ROS 2 Humble Hawksbill** (`ros-humble-desktop`).
* **Simulator 3D:** **Gazebo** (atau **RViz2** jika ingin paling ringan untuk visualisasi URDF + jalur).
* **Bahasa & Library Python:** Python 3 (`rclpy`, `numpy`, `matplotlib`, `csv`).

---

## 2. Struktur Folder Kerja yang Disarankan

Simpan seluruh kode simulasi di dalam `Tubes Robot/ros2_ws/` agar rapi saat di-*push*:

```text
Tubes Robot/ros2_ws/src/dual_arm_orchard/
├── urdf/          # Model robot (differential drive + 2 lengan planar 2-DoF)
├── worlds/        # 1 arena statis 3 koridor (9–12 pohon, halangan, refill station)
├── config/        # Peta grid 2D (known map) & koordinat/tinggi pohon (0.8, 1.0, 1.2 m)
├── scripts/       # Node Python: astar_nav.py, dual_arm_ik.py, fsm_logger.py
├── launch/        # File launch untuk menjalankan arena + semua node sekaligus
└── results/       # Output CSV hasil uji & grafik Matplotlib untuk Section III paper
```

---

## 3. Urutan Pengerjaan (5 Langkah Praktis)

### Langkah 1 — Setup & Tes Awal ROS 2
1. Pasang `ROS 2 Humble` dan paket pendukung (`gazebo_ros_pkgs`, `robot_state_publisher`, `joint_state_publisher`).
2. Pastikan ROS berjalan normal dengan tes bawaan (`talker` & `listener`), lalu buat *workspace* `colcon build`.

### Langkah 2 — Buat Model Robot (URDF) & Arena 3 Koridor Statis
1. **URDF Robot:**
   * *Mobile base:* Roda kiri & kanan (*differential drive* plugin `/cmd_vel` & `/odom`) + roda penyeimbang (*caster*).
   * *Dual-Arm (kiri & kanan):* Masing-masing **2 sendi putar (*revolute*)** — bahu dan siku — dengan panjang tautan **$L_1 = 0{,}45\text{ m}$** dan **$L_2 = 0{,}45\text{ m}$** (total $0{,}90\text{ m}$), massa link dibuat ringan agar robot tidak terguling.
   * *Nozzle:* Tambahkan objek kerucut/silinder kecil di ujung lengan yang warnanya/visibilitasnya berubah saat status **SIRAM = ON** (pengganti simulasi fluida air).
2. **Arena 3D Statis (`.world`):**
   * Buat **3 koridor lurus** + penghubung ujung (*headland*), **9–12 pohon sederhana** (silinder batang + tajuk variasi tinggi `0,8 m`, `1,0 m`, `1,2 m`), beberapa kotak **rintangan statis**, dan **1 titik *refill station***.

### Langkah 3 — Peta Grid 2D & Node Navigasi A* (`astar_nav.py`)
1. Definisikan matriks peta grid 2D (*known map*, `Lecture 6 Slide 23`) yang koordinatnya cocok 1:1 dengan posisi pohon & rintangan di file `.world`.
2. Implementasikan algoritma **A\*** untuk mencari rute terpendek dari posisi robot ke titik berhenti di samping pohon target.
3. Tambahkan logika tangki virtual: jika sisa air `< kebutuhan pohon berikutnya`, set target A\* ke koordinat ***refill station*** terlebih dahulu sebelum lanjut menyiram.
4. Gerakkan robot mengikuti *waypoint* A\* menggunakan gerak sederhana *Turn–Move–Turn* (`Lecture 6 Slide 15`) melalui topic `/cmd_vel` dengan membaca posisi `/odom`.

### Langkah 4 — Node Dual-Arm 2-DoF IK (`dual_arm_ik.py`) & FSM (`fsm_logger.py`)
1. Saat robot tiba di titik henti pohon, baca koordinat akar (`radius 0,5–0,8 m`) dan tinggi pohon (`0,8–1,2 m`) dari file peta/konfigurasi (*Task Space* $\rightarrow$ *Joint Space*, `Lecture 3 Slide 41` & `Lecture 4`).
2. Hitung sudut sendi bahu ($\theta_1$) dan siku ($\theta_2$) menggunakan rumus **Inverse Kinematics 2-Link** tanpa menyentuh pusat batang utama.
3. Jalankan kedua lengan kiri dan kanan secara **goal-coordinated** (bersamaan jika kiri-kanan ada pohon target, atau satu sisi sesuai baris), aktifkan indikator semprot virtual sesuai durasi dosis **`10–15 L/pohon`**, lalu kembalikan sudut lengan ke posisi lipat (*stowed*) sesuai alur FSM di `Gambar_2_Flowchart_Sistem.png`.

### Langkah 5 — Uji 3 Skenario & Simpan Data untuk Section III Paper
Jalankan simulasi dan pastikan `fsm_logger.py` menyimpan hasil uji ke folder `results/` (`.csv` + grafik `.png` via Matplotlib) untuk **3 skenario wajib** beserta target yang harus dibuktikan:

| Skenario Uji | Data & Target yang Harus Tercatat di CSV/Grafik |
| :--- | :--- |
| **1. Variasi Tinggi Pohon (`0,8 m`, `1,0 m`, `1,2 m`)** | Galat posisi ujung lengan (*nozzle*) terhadap target zona akar (**target $\le 3\text{ cm}$**) & bebas tabrakan batang. |
| **2. Navigasi Multi-Koridor A* (9–12 pohon + halangan)** | Panjang lintasan A\* vs rute tanpa optimasi, waktu komputasi A\* (**target $< 50\text{ ms}$**), dan proyeksi matematis ke kebun `100 m`. |
| **3. Penjadwalan *Refill* & Dosis Virtual** | Akurasi takaran virtual (**target `10–15 L ± 5%`**), laju operasi rata-rata (**target $\le 24\text{ detik/pohon}$**), dan log perjalanan balik ke *refill station*. |

---

## 4. Output yang Dikembalikan Setelah Selesai
1. Kode simulasi ROS di `Tubes Robot/ros2_ws/`.
2. File hasil uji `.csv` dan grafik `.png` di `results/`.
3. Video rekaman demo simulasi ROS untuk presentasi **Minggu 15–16**.
4. Data angka & grafik tersebut nantinya akan dipakai untuk melengkapi **Section III (Hasil Simulasi & Pembahasan)** dan **Section IV (Kesimpulan)** pada `Tubes Robot/Laporan_Akhir_Paper_Tubes.md`.
