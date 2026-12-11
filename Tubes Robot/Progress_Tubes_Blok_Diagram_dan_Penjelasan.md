# PROGRESS TUGAS BESAR — BLOK DIAGRAM & PENJELASAN SISTEM
**Topik:** *Shortest Path Implementation on Robotic* | **Simulasi 3D *Dual-Arm Mobile Robot* Berbasis ROS 2 (A\* & 2-DoF IK)**

---

## Identitas Kelompok
| No | Nama Anggota | NIM |
| :---: | :--- | :---: |
| 1 | Rahmad Hamdi Siregar | 101032330026 |
| 2 | Maheswara Ariq Athallah | 101032300050 |
| 3 | Daffa Hermansyah | 101032330090 |
| 4 | Muhammad Al Qarnie | 101032330043 |
| 5 | Farrel Erza Farrandi | 101032330169 |

---

## 1. Gambaran Singkat & Spesifikasi Robot yang Diajukan

Kami merancang simulasi robot penyiram tanaman otomatis berbasis **ROS 2 Humble** (Gazebo & RViz2) untuk perkebunan buah berjalur lurus panjang (3 koridor). Spesifikasi utama robot yang diajukan adalah sebagai berikut:
- **Basis Bergerak (*Mobile Base*):** Roda penggerak kiri–kanan (*differential drive*, sasis $0{,}72 \times 0{,}50\text{ m}$) + tangki virtual berkapasitas $60\text{ L}$.
- **Navigasi (*Shortest Path*):** Menggunakan algoritma **A\*** pada peta grid 2D untuk mencari rute terpendek melewati 3 koridor, menghindari rintangan statis, serta menjadwalkan rute otomatis kembali ke *refill station* saat tangki menipis.
- **Lengan Penyiram (*Dual-Arm* 2-DoF):** Sepasang lengan kaku kiri–kanan (2 sendi putar: bahu dan siku; panjang ruas lengan $L_1 = 0{,}45\text{ m}$, $L_2 = 0{,}45\text{ m}$) memakai *Inverse Kinematics* ke zona akar (radius $0{,}5\text{--}0{,}8\text{ m}$) sesuai tinggi pohon ($0{,}8\text{--}1{,}2\text{ m}$) tanpa menyentuh batang utama.

---

## 2. Diagram Blok Arsitektur Sistem

![Diagram Blok Arsitektur Sistem Dual-Arm Mobile Robot](Gambar_1_Arsitektur_Sistem.png)

**Gambar 1. Diagram Blok Arsitektur Sistem Dual-Arm Mobile Robot (ROS 2)**

---

## 3. Penjelasan Tiap Blok Sistem

1. **Blok 1, Input & Peta Kebun (3 Koridor):** Menyediakan peta grid 2D, posisi rintangan tetap (parit & blok halangan), serta posisi dan tinggi 12 pohon target pada 3 koridor beserta 1 stasiun isi ulang air.
2. **Blok 2, Navigasi Mobile Base:** Menghitung rute terpendek dengan algoritma A\* antar-pohon maupun rute menuju *refill station*, lalu menerjemahkannya menjadi perintah gerak roda kiri–kanan (*differential drive* `/cmd_vel`).
3. **Blok 3, Kontrol Dual-Arm (`dual_arm_ik.py`):** Mengubah posisi target zona akar menjadi sudut sendi bahu dan siku secara bersamaan untuk lengan kiri dan kanan memakai *Inverse Kinematics* 2-DoF.
4. **Blok 4, Eksekusi & Pencatatan Data (`sim_kinematic_bridge.py` & `fsm_logger.py`):** Menjalankan *Finite State Machine* (FSM) robot di simulator 3D ROS 2, mengatur durasi/indikator penyiraman virtual serta pemicu isi ulang tangki, lalu menyimpan data jarak, waktu, dan selisih (*error*) ke file CSV & grafik Matplotlib.

---

## 4. Update Progress Simulasi Saat Ini (`ros2_ws / dual_arm_orchard`)

Paket simulasi ROS 2 **`dual_arm_orchard`** sudah selesai dibangun dan diuji pada skenario 3 koridor (12 pohon uji + 4 rintangan statis + *refill station*):

| Aspek Progress | Status & Hasil Uji Sementara |
| :--- | :--- |
| **Model 3D & Arena ROS 2** | **[Selesai]** URDF + *mesh* 3D robot, arena 3 koridor (`18 × 13,6 m`), serta *launch file* Gazebo & RViz2. |
| **Navigasi A\* & *Refill*** | **[Berjalan baik]** Panjang rute A\* **`83,39 m`** (hemat **36,0%** dibanding pola sapuan biasa `130,36 m`), waktu hitung rata-rata **`0,40 ms`** ($< 50\text{ ms}$), dan **`2×` isi ulang tangki (*refill*)**. |
| **Akurasi Lengan 2-DoF** | **[Memenuhi target]** Selisih (*error*) posisi ujung penyemprot rata-rata **`1,60 cm`** (maks **`2,79 cm`** $\le 3\text{ cm}$), aman tanpa menyentuh batang. |
| **Dosis Virtual & Kecepatan** | **[Memenuhi target]** Total air `153,07 L` (selisih dosis maks **`1,40%`** $\le 5\%$) dengan laju rata-rata **`11,50 detik/pohon`** ($\le 24\text{ detik/pohon}$). |

### Visualisasi Lintasan A\*, Simulasi 3D Gazebo & Penjelasan Objek

| Grafik Lintasan Optimal A\* | Tampilan Simulasi 3D Gazebo 11 (ROS 2) |
| :---: | :---: |
| ![Grafik Lintasan Optimal Global Capacitated A*](ros2_ws/src/dual_arm_orchard/results/fig_1_orchard_astar_trajectory.png) | ![Tampilan Simulasi 3D di Gazebo 11](Gambar_3_Simulasi_Gazebo_3D.png) |
| **Gambar 2. Grafik Lintasan Optimal A\* (3 Koridor, 2× Refill)** | **Gambar 3. Tampilan Simulasi 3D di Gazebo 11 (ROS 2 Humble)** |

| Simbol / Warna di Grafik | Objek & Penjelasan dalam Simulasi |
| :--- | :--- |
| **Titik Hijau Terang (Start)** | Posisi awal robot (`x = 1,75 m`; `y = 2,40 m`) di ujung barat Koridor 1 sebelum berjalan. |
| **Garis Hitam Tebal (`83,391 m`)** | Jejak lintasan aktual robot mengikuti rute terpendek A\* antar-pohon, menghindar halangan & bolak-balik *refill*. |
| **Garis Putus-Putus Kuning** | Sumbu tengah jalur resmi 3 koridor datar (`y = 2,40; 6,80; 11,20 m`) dan jalur belok ujung kiri–kanan (*headland*, `x = 1,75; 16,25 m`). |
| **Area Krem / Cokelat Muda** | Jalan tanah padat khusus selebar `1,26 m` yang aman dan diizinkan untuk dilalui roda *mobile robot*. |
| **Area Hijau Pucat & Tepi Arena** | Petak tanam berumput serta dinding pembatas arena (`18,0 × 13,6 m`); area terlarang agar roda robot tetap berada di jalur. |
| **Lingkaran Hijau (`T01`–`T12`)** | 12 pohon jeruk target beserta koordinat `(x, y)`; lingkaran cokelat di tengah = batang, lingkaran hijau = lebar tajuk daun (tinggi `0,80–1,20 m`). |
| **Kotak Merah (4 Rintangan)** | Rintangan tetap berupa 2 parit melintang di jalur belok kiri/kanan dan 2 blok halangan di tepi Koridor 1 & 3 yang memaksa A\* memutar. |
| **Kotak Biru (`Refill`)** | Stasiun pengisian air (`x = 1,75 m`; `y = 4,60 m`); robot otomatis kembali ke titik ini (`2×` siklus) sebelum tangki `60 L` habis. |
