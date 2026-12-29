# LAPORAN TAHAP 1: PERENCANAAN SISTEM & PROGRESS SIMULASI ROS 2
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

## 1. Latar Belakang, Ide Utama & Spesifikasi Robot

Pada perkebunan buah berjalur lurus panjang seperti kebun jeruk limau, penyiraman manual sulit menjaga konsistensi takaran air tiap pohon dan berisiko mengenai pangkal batang. Penggunaan pipa atau selang panjang juga rentan mengalami penurunan tekanan air serta mengganggu akses lorong kebun. Oleh karena itu, kami merancang simulasi robot penyiram tanaman otomatis berbasis **ROS 2 Humble** (Gazebo 11 dan RViz2) untuk kebun tiga koridor lurus dengan spesifikasi utama sebagai berikut:

1. **Basis Bergerak:** Roda kiri dan kanan (*differential drive*, sasis `0,72 × 0,50 m`) dilengkapi tangki virtual berkapasitas `60 L`.
2. **Navigasi Jalur Terpendek:** Algoritma **A\*** pada peta grid 2D untuk mencari rute terpendek melewati tiga koridor, menghindari rintangan tetap, serta kembali otomatis ke stasiun isi ulang saat air tangki menipis.
3. **Lengan Penyiram (*Dual-Arm* 2-DoF):** Sepasang lengan kaku kiri dan kanan (dua sendi putar: bahu dan siku; panjang ruas lengan $L_1 = 0{,}45\text{ m}$, $L_2 = 0{,}45\text{ m}$) memakai *Inverse Kinematics* ke zona akar (radius `0,5 sampai 0,8 m`) sesuai tinggi pohon (`0,8 sampai 1,2 m`) tanpa menyentuh batang utama.

---

## 2. Diagram Blok Arsitektur & Penjelasan Tiap Blok

![Diagram Blok Arsitektur Sistem Dual-Arm Mobile Robot](Gambar_1_Arsitektur_Sistem.png)

**Gambar 1. Diagram Blok Arsitektur Sistem *Dual-Arm Mobile Robot* (ROS 2)**

1. **Blok 1, Input & Peta Kebun (3 Koridor):** Menyediakan peta grid 2D, posisi rintangan tetap (parit dan blok halangan), serta posisi dan tinggi 12 pohon target pada tiga koridor beserta satu stasiun isi ulang air.
2. **Blok 2, Navigasi *Mobile Base*:** Menghitung rute terpendek dengan algoritma A\* antar pohon maupun rute menuju stasiun isi ulang, lalu menerjemahkannya menjadi perintah gerak roda kiri dan kanan (*differential drive* `/cmd_vel`).
3. **Blok 3, Kontrol *Dual-Arm* (`dual_arm_ik.py`):** Mengubah posisi target zona akar menjadi sudut sendi bahu dan siku secara bersamaan untuk lengan kiri dan kanan memakai *Inverse Kinematics* 2-DoF.
4. **Blok 4, Eksekusi & Pencatatan Data (`sim_kinematic_bridge.py` & `fsm_logger.py`):** Menjalankan *Finite State Machine* (FSM) robot di simulator 3D ROS 2, mengatur durasi dan indikator penyiraman virtual serta pemicu isi ulang tangki, lalu menyimpan data jarak, waktu, dan selisih posisi ke file CSV serta grafik Matplotlib.

---

## 3. Alur Kerja Robot (*Flowchart*)

![Diagram Alir Operasional Dual-Arm Mobile Robot](Gambar_2_Flowchart_Sistem.png)

**Gambar 2. Diagram Alir Operasional *Dual-Arm Mobile Robot***

Alur kerja robot dimulai dengan memuat peta tiga koridor, posisi pohon, rintangan, serta kapasitas tangki virtual. Sebelum bergerak ke titik pohon berikutnya, sistem memeriksa kecukupan air tangki; jika tidak mencukupi, algoritma A\* mengarahkan robot ke stasiun isi ulang terlebih dahulu. Setelah tiba di samping pohon target, kedua lengan 2-DoF diarahkan ke zona akar untuk menyiram `10 sampai 15 L` secara virtual lalu dilipat kembali hingga seluruh pohon selesai dan hasil telemetri disimpan otomatis.

---

## 4. Hasil Implementasi & Uji Simulasi Terkini (`ros2_ws / dual_arm_orchard`)

Paket simulasi ROS 2 **`dual_arm_orchard`** sudah selesai dibangun dan diuji penuh di Gazebo 11 pada skenario tiga koridor (12 pohon uji, 4 rintangan tetap, dan 1 stasiun isi ulang air):

| Aspek Progress | Status & Hasil Uji Sementara |
| :--- | :--- |
| **Model 3D & Arena ROS 2** | **[Selesai]** URDF dan *mesh* 3D robot, arena tiga koridor (`18 × 13,6 m`), serta *launch file* Gazebo dan RViz2. |
| **Navigasi A\* & Isi Ulang** | **[Berjalan baik]** Panjang rute A\* **`83,39 m`** (hemat **36,0%** dibanding pola sapuan biasa `130,36 m`), waktu hitung rata-rata **`0,40 ms`** ($< 50\text{ ms}$), dan **`2×` isi ulang tangki**. |
| **Akurasi Lengan 2-DoF** | **[Memenuhi target]** Selisih posisi ujung penyemprot rata-rata **`1,60 cm`** (maks **`2,79 cm`** $\le 3\text{ cm}$), aman tanpa menyentuh batang. |
| **Dosis Virtual & Kecepatan** | **[Memenuhi target]** Total air `153,07 L` (selisih dosis maks **`1,40%`** $\le 5\%$) dengan laju rata-rata **`11,50 detik/pohon`** ($\le 24\text{ detik/pohon}$). |

### Visualisasi Lintasan A\*, Simulasi 3D Gazebo & Penjelasan Objek

| Grafik Lintasan Optimal A\* | Tampilan Simulasi 3D di Gazebo 11 (ROS 2) |
| :---: | :---: |
| ![Grafik Lintasan Optimal Global Capacitated A*](ros2_ws/src/dual_arm_orchard/results/fig_1_orchard_astar_trajectory.png) | ![Tampilan Simulasi 3D di Gazebo 11](Gambar_3_Simulasi_Gazebo_3D.png) |
| **Gambar 3. Grafik Lintasan Optimal A\* (3 Koridor, 2× Refill)** | **Gambar 4. Tampilan Simulasi 3D di Gazebo 11 (ROS 2 Humble)** |

| Simbol / Warna di Grafik | Objek & Penjelasan dalam Simulasi |
| :--- | :--- |
| **Titik Hijau Terang (`Start`)** | Posisi awal robot (`x = 1,75 m`; `y = 2,40 m`) di ujung barat Koridor 1 sebelum berjalan. |
| **Garis Hitam Tebal (`83,391 m`)** | Jejak lintasan aktual robot mengikuti rute terpendek A\* antar pohon, menghindar halangan, dan bolak-balik isi ulang. |
| **Garis Putus Kuning** | Sumbu tengah jalur resmi tiga koridor datar (`y = 2,40; 6,80; 11,20 m`) dan jalur belok ujung kiri dan kanan (`x = 1,75; 16,25 m`). |
| **Area Krem / Cokelat Muda** | Jalan tanah padat khusus selebar `1,26 m` yang aman dan diizinkan untuk dilalui roda *mobile robot*. |
| **Area Hijau Pucat & Tepi Arena** | Petak tanam berumput serta dinding pembatas arena (`18,0 × 13,6 m`); area terlarang agar roda robot tetap berada di jalur. |
| **Lingkaran Hijau (`T01` sampai `T12`)** | 12 pohon jeruk target beserta koordinat `(x, y)`; lingkaran cokelat di tengah adalah batang, lingkaran hijau adalah lebar tajuk daun (tinggi `0,80 sampai 1,20 m`). |
| **Kotak Merah (4 Rintangan)** | Rintangan tetap berupa 2 parit melintang di jalur belok kiri dan kanan serta 2 blok halangan di tepi Koridor 1 dan 3 yang memaksa A\* memutar. |
| **Kotak Biru (`Refill`)** | Stasiun pengisian air (`x = 1,75 m`; `y = 4,60 m`); robot otomatis kembali ke titik ini (`2×` siklus) sebelum tangki `60 L` habis. |

---

## 5. Jadwal Kerja & Referensi

| Tahap | Kegiatan | Hasil yang Dikumpulkan | Status & Waktu |
| :---: | :--- | :--- | :---: |
| **Tahap 1** | Perencanaan Sistem | Laporan perencanaan, blok diagram, dan *flowchart* | **[Selesai]** Minggu 1 sampai 2 |
| **Tahap 2** | Pengerjaan Simulasi | Arena 3D, model URDF, serta *node* A\*, 2-DoF IK, dan FSM di ROS 2 | **[Selesai]** Minggu 3 sampai 4 |
| **Tahap 3** | Pengujian & Analisis | Data CSV, grafik evaluasi, dan penyempurnaan laporan akhir paper | **[Berjalan]** Minggu 5 |
| **Final** | Presentasi & Demo | Video demo simulasi Gazebo dan finalisasi paper | Minggu 15 sampai 16 |

**Referensi:**
1. Materi Kuliah *Robotics and Intelligent System* (CEH4C3): *Lecture 1* (Konsep Robotika & *Mobile Robot*), *Lecture 3* (*Inverse Kinematics* Lengan 2-Ruas), *Lecture 4* (Perencanaan Gerak), *Lecture 5* (Otonomi & FSM), *Lecture 6* (*Metric Path Planning* A\*), dan *Lecture 9* (Arsitektur ROS).
2. Buku Acuan Kuliah CEH4C3: *Introduction to AI Robotics*, *Fundamental of Robotics*, dan *Robot Mechanical System*.
3. Referensi Pendukung Mata Kuliah (*Assesment 1 & 2*): Qin, L. (*CJME*, 2026) serta Abdelmaksoud dkk. (*IEEE Access*, 2024).
4. Dokumentasi Resmi ROS 2 Humble & Gazebo 11.
