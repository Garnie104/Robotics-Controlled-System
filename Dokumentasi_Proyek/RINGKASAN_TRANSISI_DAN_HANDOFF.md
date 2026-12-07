# Ringkasan Transisi Rencana & Panduan Handoff Proyek Tubes Robotika

Dokumen ini merangkum seluruh perjalanan perubahan rencana, keputusan teknis final, status berkas terkini, dan langkah kerja selanjutnya untuk **Tugas Besar *Robotics and Intelligent System* (CEH4C3)** — **Dual-Arm Mobile Robot**.

> **Tujuan dokumen ini:** Memastikan setiap anggota kelompok dan *AI agent* yang melakukan `git pull` langsung memahami **konteks final** proyek ini, menghindari pengulangan ide lama yang sudah ditinggalkan, dan bisa langsung melanjutkan ke tahap implementasi simulasi **ROS**.

---

## 1. Sumber Kebenaran Aktif (*Active Source of Truth*)

Jika ada perbedaan antara berkas lama dan berkas terbaru di repositori ini, **gunakan berkas berikut sebagai acuan resmi saat ini**:

| Keperluan | File Acuan Utama | Status |
| :--- | :--- | :--- |
| **Laporan Akhir (Format Paper IEEE — Acuan Utama)** | `Tubes Robot/Laporan_Akhir_Paper_Tubes.md` (`.docx` / `.pdf`) | **Draft Section I & II selesai** (3 halaman, 2 kolom IEEE, hitam-putih, sitasi `[1]–[12]`) |
| **Proposal Singkat Tahap 1** | `Tubes Robot/Laporan_Tahap_1_Perencanaan_Sistem.md` (`.docx` / `.pdf`) | **Selesai** (4 halaman, hitam-putih, berbasis ROS) |
| **Diagram Arsitektur & Flowchart** | `Tubes Robot/Gambar_1_Arsitektur_Sistem.png` & `Gambar_2_Flowchart_Sistem.png` | **Selesai** (300 DPI, hitam-putih penuh, sudah disesuaikan ke ROS) |
| **Arahan Dosen Pertemuan Minggu 10** | `Materi/transkrip_lengkap_mata_kuliah_robotika.md` (sumber: `Robot pertemuan minggu 10.mp3`) | **Selesai** (durasi asli `00:42:55` dengan timestamp akurat) |
| **Kumpulan PDF Jurnal Terpakai** | `Referensi/` (7 PDF jurnal terpakai + `[4]` & `[5]` tetap di `Assesment 1/` & `Assesment 2/`) | **Sudah dibersihkan** |
| **Catatan Diskusi Awal (Arsip Sejarah)** | `Tubes Robot/Resume_Diskusi_Tubes_Robotika.docx` / `.pdf` | *Arsip awal* — jangan dipakai sebagai acuan *tools* maupun pembagian tugas terbaru |

---

## 2. Kronologi Transisi: Dari Rencana Awal ke Rencana Final

### Fase 1 — Ide Awal (Pasca-Diskusi Tatap Muka Pertama)
* **Platform awal:** Simulator 2D sederhana berbasis Python (`Matplotlib` / `Pygame`), bukan ROS/3D.
* **Persepsi awal:** Sempat merencanakan sensor kamera stereo / RGB-D (*OAK-D* / *RealSense*) dan mikrokontroler fisik ESP32 sebagai konsep.
* **Latar belakang awal:** Terikat sangat erat dengan studi kasus spesifik **Capstone Design** (`CD 1` & `CD 2`, kebun jeruk limau di Desa Ciberes, Subang, luas ~3.000 m², 4 buruh, biaya Rp48,7 juta/tahun, jamur *Phytophthora nicotianae*).
* **Peran tim awal:** Sempat mencantumkan istilah *"Logistik Refill"* yang terkesan seperti pekerjaan fisik di kebun, bukan simulasi perangkat lunak.

### Fase 2 — Penyesuaian Arahan Dosen (Minggu ke-10) & Target "Usaha Minimal, Nilai Maksimal"
Berdasarkan rekaman kuliah Minggu ke-10 (`Materi/transkrip_lengkap_mata_kuliah_robotika.md`):
1. **Format & Tenggat:**
   * Pertemuan terekam adalah **Minggu ke-10**; presentasi Tubes dilakukan pada **Minggu ke-15 & 16** (sisa waktu efektif ~4 minggu).
   * Minggu ke-11 dosen tidak masuk (ada tugas lomba); kelompok diminta mengirim proposal singkat via **grup WA** (2–6 halaman) dan langsung mulai membangun sistem.
2. **Keputusan *Tools* Simulasi (`Python 2D` $\rightarrow$ `Webots` $\rightarrow$ `ROS`):**
   * Sempat direncanakan berpindah ke `Webots + Python`, lalu berdasarkan jawaban Pak Agung di kelas (`[38:25]`) bahwa beliau **mendorong (*encourage*) penggunaan ROS (*Robot Operating System*)** dan melarang penggunaan bot/API *cloud* instan tanpa memahami alur prosesnya, diputuskan platform simulasi final menggunakan **ROS + simulator 3D (Gazebo/RViz) + Python**.
   * **Catatan penting kondisi laptop pengusul awal:** Laptop penulis awal memiliki sisa ruang Drive `C:` hanya `~6,42 GB` (`D:` `~24,9 GB`) tanpa WSL/Ubuntu terpasang. Oleh karena itu, rekan kelompok yang memiliki ruang disk lega/Linux/WSL2 disarankan memimpin *setup* environment ROS.
3. **Penyederhanaan Teknis (Menghilangkan Beban Tidak Perlu):**
   * **Tanpa Kamera / OpenCV / *ArUco Marker* / SLAM:** Menggunakan **peta grid statis 2D (*known map*)** + *pose*/odometri dari simulator ROS (`Lecture 6`: *fully known environment*). Koordinat dan tinggi pohon dibaca langsung dari peta untuk menghitung sudut **Inverse Kinematics 2-DoF**.
   * **Tanpa Skrip Generator `.wbt`/`.world` Otomatis:** Cukup membuat **1 arena 3D statis** berisi **3 koridor, petak uji 9–12 pohon** (bukan 500–600 pohon sungguhan), sedangkan proyeksi skala kebun 100 m dihitung matematis di Python.
   * **Tanpa Simulasi Fluida Air Fisik:** Penyiraman menggunakan **timer durasi virtual + indikator semprot visual** (`10–15 L/pohon`).
   * **Peran Tim Murni Simulasi:** Istilah fisik *"Logistik Refill"* dihapus dan diganti menjadi peran berbasis simulasi (*Aturan Dosis Air Virtual, Skenario Uji & Laporan*, *Node Python ROS*, *Model Robot URDF/ROS*, dll.).

### Fase 3 — Transisi ke Format Laporan Akhir Paper IEEE & Generalisasi Latar Belakang
1. **Format Laporan Akhir (`Laporan_Akhir_Paper_Tubes.*`):**
   * Mengikuti arahan dosen agar laporan akhir berbentuk paper ilmiah seperti acuan *Assesment 2* (*IEEE Access* — 2 kolom, hitam-putih, Bahasa Indonesia akademik yang ringkas dan *to the point*).
   * Saat ini sudah diselesaikan **Abstrak**, **Section I (Pendahuluan)**, **Section II (Arsitektur Sistem dan Metodologi)**, dan **Daftar Referensi (`[1]–[12]`)**.
2. **Penghapusan Detail Studi Kasus Lapangan (Capstone Design):**
   * Seluruh detail observasi lapangan spesifik (*Desa Ciberes, Subang*, luas `3.000 m²`, `500–600 pohon`, `4 pekerja`, `ember`, `Rp400.000`, `Rp48,7 juta/tahun`, nama penyakit *Phytophthora nicotianae*, serta sitasi dokumen Capstone Design CD-1/CD-2) **sengaja dihapus** dari `Laporan_Akhir_Paper_Tubes`.
   * Diganti dengan **permasalahan umum pertanian presisi** pada kebun buah berjalur lurus panjang (menggunakan jeruk limau sebagai komoditas acuan): ketidakkonsistenan volume penyiraman manual, penurunan tekanan air (*pressure drop*) pada pipa/selang/*sprinkler* jalur panjang, pemborosan air di luar zona akar, serta risiko selang panjang tersangkut di koridor.
3. **Pembersihan Folder `Referensi/`:**
   * Puluhan berkas agronomi/irigasi tetes (`pustaka_cd1/`, `pustaka_cd3/` zona irigasi, dll.) telah dihapus dari `Referensi/` agar folder hanya menyimpan **7 PDF jurnal terpakai** (`[06]`–`[12]` penamaan lama, setara sitasi `[5]–[9]` & `[11]` pada paper terbaru).
   * Catatan ketersediaan PDF dari 3 jurnal tambahan terakhir:
     * **Jo et al. (2025), *IEEE Access*** (`[11]` di paper akhir) $\rightarrow$ **PDF sudah diunduh** (`Referensi/[12] Jo et al (2025)...pdf`).
     * **Oberti et al. (2016), *Biosystems Engineering*** (`[10]` di paper akhir) & **Abbas et al. (2024), *IEEE IECON*** (`[12]` di paper akhir) $\rightarrow$ berstatus *paywalled/non-open-access* (belum ada PDF lokal, bisa diunduh manual via akses kampus Tel-U jika diperlukan).

---

## 3. Spesifikasi Teknis Final untuk Tahap Implementasi (Tahap 2 & 3)

Berikut rancangan final yang **sudah dikunci** di `Laporan_Akhir_Paper_Tubes.md` (`Section II`) dan harus dibangun oleh tim:

1. **Lingkungan & Model Robot (ROS):**
   * **Arena 3D (Gazebo/RViz) + URDF:** *Differential drive mobile base* + 2 lengan planar **2-DoF** (*rigid two-link*, masing-masing $L_1 = 0{,}45\text{ m}$ dan $L_2 = 0{,}45\text{ m}$, total jangkauan $0{,}90\text{ m}$), 3 koridor tanaman (9–12 pohon uji dengan variasi tinggi `0,8 m`, `1,0 m`, dan `1,2 m`), *headland*, rintangan statis, dan 1 *refill station*.
   * **Peta 2D (*Known Map*):** *Weighted grid graph* yang menyimpan koordinat pohon, tinggi tajuk, rintangan, dan lokasi *refill*.
2. **Arsitektur Node Python ROS:**
   * **Node Navigasi A\*:** Menghitung rute terpendek antar-pohon & rute otomatis ke *refill station* saat tangki virtual menipis, lalu mengirim perintah kecepatan roda (*differential drive*).
   * **Node Dual-Arm 2-DoF (IK):** Memetakan target zona akar (`radius 0,5–0,8 m`) dan tinggi tajuk (`0,8–1,2 m`) dari *Task Space* ke sudut bahu ($\theta_1$) & siku ($\theta_2$) (*Joint Space*), bekerja *goal-coordinated* kiri-kanan tanpa mengenai batang, lalu *stowed*.
   * **Node Dosis Virtual & Logger:** Mengatur alur **Finite State Machine (FSM)** (lihat `Gambar_2_Flowchart_Sistem.png`), durasi/indikator semprot virtual `10–15 L/pohon`, dan merekam hasil ke **CSV + grafik Matplotlib**.
3. **Target Keberhasilan Pengujian (untuk Section III nanti):**
   * Efisiensi jalur A\*: lintasan terpendek antar-koridor bebas tabrakan.
   * Waktu komputasi A\*: **$< 50\text{ ms}$**.
   * Ketepatan ujung lengan (*nozzle*): galat posisi **$\le 3\text{ cm}$** dari target zona akar dan bebas tabrakan batang.
   * Takaran & laju kerja: volume virtual **$10\text{--}15\text{ L} \pm 5\%$** dengan waktu kerja rata-rata **$\le 24\text{ detik/pohon}$**.

### Pemetaan Fitur Simulasi ke Materi Kuliah (`Materi/`)

Agar implementasi kode ROS benar-benar menerapkan teori yang diajarkan di kelas (dan tidak keluar topik), berikut acuan modul kuliah CEH4C3 yang dipakai:

| Fitur / Modul Robot di Simulasi | Materi Kuliah yang Diimplementasikan |
| :--- | :--- |
| **Konfigurasi *Differential Drive* + Lengan** | **Lecture 1 (`1c` & `1d_1`):** *Wheeled Mobile Robot* & *Manipulator Joints/Links*. |
| **Kendali Sudut Lengan *Dual-Arm* 2-DoF** | **Lecture 3 (Slide 41):** *Inverse Kinematics of a Two-Link Manipulator* ($L_1, L_2 \rightarrow \theta_1, \theta_2$). |
| **Penyesuaian Posisi Akar & Tinggi Tajuk** | **Lecture 4:** Pemetaan *Task Space* $(r, z)$ ke *Joint Space* $(\theta_1, \theta_2)$. |
| **Alur Kerja Robot & Kontrol Lengan Kiri-Kanan** | **Lecture 5 (`5a–5c`) & Minggu 10:** *Sense–Plan–Act*, *Finite State Machine (FSM)*, & *Parallel Behavior*. |
| **Navigasi Jalur Terpendek & Peta Grid 2D** | **Lecture 6 (Slide 15 & 23):** *Metric Path Planning* dengan **Algoritma A\*** pada *weighted graph / known map*, serta gerak *non-holonomic (Turn-Move-Turn)*. |
| **Komunikasi Modular Simulator** | **Lecture 9:** Arsitektur **ROS** (*Node*, *Topic*, *Message*). |

> **Catatan ruang lingkup:** Materi di luar topik (seperti *Underwater Robots* `Lecture 1d_2`, *SLAM* `Lecture 7`, dan *Multi-Robot* `Lecture 8`) **tidak perlu dipaksakan** ke dalam simulasi agar proyek tetap fokus pada topik *Shortest Path* dan selesai tepat waktu.

---

## 4. Progress Saat Ini & Langkah Selanjutnya (Panduan untuk Tim & AI Agent)

### Sudah Selesai
- [x] Perencanaan sistem & pembagian peran tim berbasis simulasi (`Laporan_Tahap_1_Perencanaan_Sistem.*`)
- [x] Transkrip lengkap pertemuan Minggu ke-10 (`Materi/transkrip_lengkap_mata_kuliah_robotika.md`)
- [x] Diagram blok arsitektur & flowchart hitam-putih (`Gambar_1_Arsitektur_Sistem.png`, `Gambar_2_Flowchart_Sistem.png`)
- [x] Pembersihan folder `Referensi/` & pengunduhan PDF jurnal *open-access* (`Gu et al. 2026`, `Jo et al. 2025`)
- [x] Draft Laporan Akhir Paper IEEE — **Abstrak, Section I, Section II, & Referensi `[1]–[12]`** (`Laporan_Akhir_Paper_Tubes.*`)

### Belum Selesai (Target Berikutnya)
- [ ] **Setup Environment ROS** (ROS 2 Humble/Jazzy + Gazebo/RViz di Linux/WSL2 pada laptop tim yang ruang penyimpanannya cukup).
- [ ] **Tahap 2 — Implementasi Kode & Model URDF:**
  - Buat model URDF *Dual-Arm Mobile Robot* + *world* 3 koridor (9–12 pohon + rintangan statis + *refill station*).
  - Implementasi *node* Python ROS: algoritma A\*, *Inverse Kinematics* 2-DoF, FSM dosis virtual, dan CSV telemetry logger.
- [ ] **Tahap 3 — Pengujian 3 Skenario & Pengambilan Data:**
  - Jalankan uji variasi tinggi pohon (`0,8 m`, `1,0 m`, `1,2 m`), uji rute multi-koridor A\* + proyeksi 100 m, dan uji penjadwalan *refill* + jarak aman batang.
  - Simpan grafik performa (`Matplotlib`) dan rekaman video simulasi ROS untuk demo Minggu 15–16.
- [ ] **Finalisasi Paper (`Laporan_Akhir_Paper_Tubes`):**
  - Tambahkan **Section III (Hasil Simulasi dan Pembahasan)** dan **Section IV (Kesimpulan)** menggunakan data nyata hasil uji ROS (jangan mengarang angka fiktif sebelum simulasi berjalan).

### Catatan Aturan untuk AI Agent Rekan Tim
1. **Jangan menambahkan fitur berat yang sudah ditolak** (seperti kamera OpenCV, *ArUco marker*, *3D SLAM*, skrip generator arena otomatis, atau simulasi partikel fluida air).
2. **Jangan mengembalikan detail studi kasus Capstone Design** (nama desa, luas lahan, populasi, jumlah buruh, rincian biaya, nama penyakit, atau sitasi CD-1/CD-2) ke dalam `Laporan_Akhir_Paper_Tubes`.
3. **Pertahankan seluruh sitasi `[1]–[12]`** yang sudah terurut rapi di `Laporan_Akhir_Paper_Tubes` saat menyambung Section III & IV.
