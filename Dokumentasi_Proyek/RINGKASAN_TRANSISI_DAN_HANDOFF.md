# Ringkasan Transisi Rencana & Panduan Handoff Proyek Tubes Robotika

Dokumen ini merangkum seluruh perjalanan perubahan rencana, keputusan teknis final, status berkas terkini, dan langkah kerja tersisa untuk **Tugas Besar *Robotics and Intelligent System* (CEH4C3)** — **Dual-Arm Mobile Robot**.

> **Tujuan dokumen ini:** Memastikan setiap anggota kelompok dan *AI agent* yang melakukan `git pull` langsung memahami **konteks final** proyek ini, menghindari pengulangan ide lama yang sudah ditinggalkan, dan langsung mengetahui status implementasi terbaru.

---

## 1. Sumber Kebenaran Aktif (*Active Source of Truth*)

Jika ada perbedaan antara berkas lama dan berkas terbaru di repositori ini, **gunakan berkas berikut sebagai acuan resmi saat ini**:

| Keperluan | File Acuan Utama | Status |
| :--- | :--- | :--- |
| **Laporan Akhir (Format Paper IEEE)** | `Tubes Robot/Laporan_Akhir_Paper_Tubes.md` (`.docx` / `.pdf`) | **Selesai** (5 halaman IEEE, 2 kolom, data fisika penuh Gazebo 11 `RTF = 1,00×`, sitasi `[1]–[12]`) |
| **Paket Simulasi ROS 2 Humble** | `Tubes Robot/ros2_ws/src/dual_arm_orchard/` | **Selesai & tervalidasi** (URDF 6-sendi, 4 skenario Gazebo 11, 13 uji unit `test/test_orchard_core.py`) |
| **Diagram Arsitektur, Flowchart, & 3D** | `Tubes Robot/Gambar_1_Arsitektur_Sistem.png`, `Gambar_2_Flowchart_Sistem.png`, `Gambar_3_Simulasi_Gazebo_3D.png` | **Selesai & diperbarui** (sinkron dengan kode terbaru & arena Gazebo 11) |
| **Panduan Teknis & Spesifikasi** | `Dokumentasi_Proyek/PANDUAN_IMPLEMENTASI_SIMULASI_ROS.md` & `SPESIFIKASI_DAN_PERHITUNGAN_SIMULASI.md` | **Selesai & tersinkron** |
| **Masukan Bimbingan Path Planning (Pak Agung)** | `Materi/transkrip_diskusi_path_planning_pak_agung.md` | **Selesai** (seluruh masukan utama sudah diterapkan) |
| **Arahan Dosen Pertemuan Minggu 10** | `Materi/transkrip_lengkap_mata_kuliah_robotika.md` | **Selesai** (durasi asli `00:42:55` dengan timestamp) |
| **Kumpulan PDF Jurnal Terpakai** | `Referensi/` (7 PDF jurnal terpakai + `[4]` & `[5]` di `Assesment 1/` & `Assesment 2/`) | **Sudah dibersihkan** |
| **Proposal & Arsip Diskusi Awal** | `Tubes Robot/Laporan_Tahap_1_*`, `Progress_Tubes_*`, `Resume_Diskusi_*` | *Arsip sejarah* — jangan dipakai sebagai acuan angka/tools terbaru |

---

## 2. Kronologi Transisi: Dari Rencana Awal ke Implementasi Final

### Fase 1 — Ide Awal (Pasca-Diskusi Tatap Muka Pertama)
* **Platform awal:** Simulator 2D sederhana berbasis Python (`Matplotlib` / `Pygame`), bukan ROS/3D.
* **Persepsi awal:** Sempat merencanakan sensor kamera stereo / RGB-D (*OAK-D* / *RealSense*) dan mikrokontroler fisik ESP32 sebagai konsep.
* **Latar belakang awal:** Terikat erat dengan studi kasus spesifik **Capstone Design** (`CD 1` & `CD 2`, kebun jeruk limau di Desa Ciberes, Subang, luas ~3.000 m², 4 buruh, biaya Rp48,7 juta/tahun, jamur *Phytophthora nicotianae*).
* **Peran tim awal:** Sempat mencantumkan istilah *"Logistik Refill"* yang terkesan seperti pekerjaan fisik di kebun, bukan simulasi perangkat lunak.

### Fase 2 — Penyesuaian Arahan Dosen (Minggu ke-10)
Berdasarkan rekaman kuliah Minggu ke-10 (`Materi/transkrip_lengkap_mata_kuliah_robotika.md`):
1. **Keputusan *Tools* Simulasi (`Python 2D` → `Webots` → `ROS 2`):** Pak Agung mendorong penggunaan **ROS** (*Robot Operating System*), sehingga dipilih **ROS 2 Humble + Gazebo 11 / RViz2 + Python**.
2. **Penyederhanaan Ruang Lingkup:** Tanpa kamera/OpenCV/*ArUco marker*/SLAM/simulasi fluida air fisik. Menggunakan *known map* 2D + odometri simulator + timer katup virtual (`10–15 L/pohon`).
3. **Target Uji:** Efisiensi jalur A\*, waktu hitung `< 50 ms`, galat posisi *nozzle* `≤ 3 cm`, jarak kering batang `≥ 30 cm`, galat dosis `≤ ±5%`, dan laju kerja statis `≤ 24 detik/pohon`.

### Fase 3 — Format Paper IEEE & Generalisasi Latar Belakang
1. Format laporan akhir mengikuti gaya *IEEE Access* (2 kolom, hitam-putih, Bahasa Indonesia akademik).
2. Seluruh detail studi kasus lapangan **Capstone Design** (nama desa, luas lahan, populasi, buruh, biaya, *Phytophthora nicotianae*, sitasi CD-1/CD-2) **sengaja dihapus** dan digeneralisasi ke permasalahan presisi pertanian kebun buah berjalur lurus panjang.
3. Folder `Referensi/` dibersihkan sehingga hanya menyimpan 7 PDF jurnal yang benar-benar disitasi.

### Fase 4 — Perluasan 5 Koridor, Persepsi LiDAR 2D, & Audit Fisika Penuh Gazebo 11 (Selesai)
Berdasarkan bimbingan lanjutan Pak Agung (`Materi/transkrip_diskusi_path_planning_pak_agung.md`):
1. **Perluasan Arena & Skenario Uji:** Menambah arena **5 koridor + *cross-aisle* tengah** (`orchard_5corridors.world`, 20 pohon, 4 dinding keliling, label `Label_T01_5ROW..T20_5ROW`) sehingga terdapat **4 skenario progresif**: `3row`, `5row_full`, `5row_selective`, dan `5row_dynamic`.
2. **Persepsi LiDAR 2D & Rem Darurat:** Menambahkan `lidar_link` (`/scan`, `121` sinar, `±120°`) untuk mendeteksi peti rintangan dinamis murni dari sensor (termasuk tepi jalan via `is_on_detectable_road` + perlindungan sel robot `protect_cell`), rem darurat `< 0,65 m` (`RECOVER_BACK`), dan *live replanning* A\*.
3. **URDF 6-Sendi (*Leveling Wrist*) & Sinkronisasi `/joint_states`:** Menambahkan sendi pergelangan *revolute* (`left/right_nozzle_joint`) sehingga *nozzle* selalu tegak lurus `-Z` (**0,00°**), memperbaiki *delta timing* Gazebo (`4 × 0,20 s = 0,80 s`), *non-crossing stow* (celah `18,65 cm`), dan menunggu `/joint_states` aktual sebelum menyemprot.
4. **Audit Jam Simulasi, *Auto-Exit*, & Pengujian Penuh Gazebo 11:** Seluruh timer FSM/navigasi berpindah ke **ROS Simulation Clock** (`/clock`), `real_time_update_rate = 500` (`avg_rtf = 0,997×–0,998×`), *startup handshake* `WAIT_READY`, dan keempat skenario tuntas `exit code = 0` tanpa tabrakan:
   * Penghematan jarak vs *naive fixed sweep*: **32,66%–42,98%** (DP vs *local fixed*: **-9,26%** pada `3row`).
   * Pengurangan node ekspansi A\* vs Dijkstra: **49,65%–62,96%**.
   * *Live replanning* (`5row_dynamic`): **4× replan**, rata-rata **0,48 ms** (maks `0,92 ms`), `0` tabrakan.
   * Galat IK aktual (`/joint_states`): rata-rata **0,36–0,54 cm**, maks **0,75–0,89 cm** (target `≤ 3 cm`); kemiringan *wrist* **0,00°**.
   * Jarak kering batang min: **34,8 cm** (`3row`) / **36,8 cm** (`5row_*`).
   * Galat dosis VRI maks: **2,91%–3,16%** (target `≤ ±5%`); laju kerja statis: **20,24–22,95 detik/pohon** (`5row_dynamic`: `26,09 s/pohon` karena *detour*).

---

## 3. Pemetaan Fitur Simulasi ke Materi Kuliah (`Materi/`)

| Fitur / Modul Robot di Simulasi | Materi Kuliah yang Diimplementasikan |
| :--- | :--- |
| **Konfigurasi *Differential Drive* + Lengan** | **Lecture 1 (`1c` & `1d_1`):** *Wheeled Mobile Robot* & *Manipulator Joints/Links*. |
| **Kendali Sudut Lengan *Dual-Arm* 2-DoF + Wrist** | **Lecture 3 (Slide 41):** *Inverse Kinematics of a Two-Link Manipulator* ($L_1, L_2 \rightarrow \theta_1, \theta_2, \theta_w$). |
| **Penyesuaian Posisi Akar & Tinggi Tajuk** | **Lecture 4:** Pemetaan *Task Space* $(r, z)$ ke *Joint Space* $(\theta_1, \theta_2, \theta_w)$. |
| **Alur Kerja Robot & Kontrol Lengan Kiri-Kanan** | **Lecture 5 (`5a–5c`) & Minggu 10:** *Sense–Plan–Act*, *Finite State Machine (FSM)*, & *Parallel Behavior*. |
| **Navigasi A\*, LiDAR 2D, & *Live Replanning*** | **Lecture 6 (Slide 15 & 23):** *Metric Path Planning* **A\*** vs Dijkstra, *Turn–Move–Turn*, & *replanning* dinamis. |
| **Komunikasi Modular Simulator** | **Lecture 9:** Arsitektur **ROS 2** (*Node*, *Topic*, *Service*, *Message*). |

---

## 4. Checklist Status & Sisa Pekerjaan

### Sudah Selesai
- [x] Perencanaan sistem & pembagian peran berbasis simulasi (`Laporan_Tahap_1_Perencanaan_Sistem.*`)
- [x] Transkrip lengkap pertemuan Minggu ke-10 & diskusi Pak Agung (`Materi/*.md`)
- [x] Setup **ROS 2 Humble + Gazebo 11 + RViz2** di WSL2
- [x] **Tahap 2 — Implementasi Kode & Model URDF 6-Sendi:** arena 3 & 5 koridor berdinding keliling, LiDAR 2D `/scan`, `astar_nav.py`, `dual_arm_ik.py`, `dynamic_obstacle_manager.py`, `sim_kinematic_bridge.py`, `fsm_logger.py`, dan `test/test_orchard_core.py`
- [x] **Tahap 3 — Pengujian Fisika Penuh Gazebo 11 (`RTF = 1,00×`):** keempat skenario selesai (`exit 0`, `0` tabrakan) lengkap dengan CSV, JSON, dan 4 grafik Matplotlib
- [x] Pembaruan diagram (`Gambar_1`, `Gambar_2`, `Gambar_3`) & **Finalisasi Paper IEEE 5 Halaman** (`Laporan_Akhir_Paper_Tubes.{md,docx,pdf}`)
- [x] Pembaruan `README.md`, `PANDUAN_IMPLEMENTASI_SIMULASI_ROS.md`, dan `SPESIFIKASI_DAN_PERHITUNGAN_SIMULASI.md`

### Sisa Pekerjaan Menjelang Presentasi
- [ ] Rekam video demo cadangan (30–60 detik) skenario `5row_dynamic` di Gazebo 11 + RViz2.
- [ ] Buat **slide PPT presentasi** ringkas berdasarkan `Laporan_Akhir_Paper_Tubes.pdf` (jangan menampilkan dokumen paper penuh terus-menerus saat presentasi).

### Catatan Aturan untuk AI Agent Rekan Tim
1. **Jangan menambahkan fitur berat yang sudah ditolak** (kamera OpenCV, *ArUco marker*, *3D SLAM*, atau simulasi partikel fluida air).
2. **Jangan mengembalikan detail studi kasus Capstone Design** (nama desa, luas lahan, populasi, jumlah buruh, biaya, *Phytophthora nicotianae*, atau sitasi CD-1/CD-2) ke dalam `Laporan_Akhir_Paper_Tubes`.
3. **Pertahankan seluruh sitasi `[1]–[12]`** dan jalankan `python3 -m unittest discover -s ".../dual_arm_orchard/test" -v` setelah mengubah kode inti.
