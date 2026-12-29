# Perancangan dan Simulasi 3D Dual-Arm Mobile Robot Berbasis ROS 2 untuk Navigasi A* Adaptif dan Penyiraman Presisi pada Perkebunan Jeruk Limau

**Penulis:** Rahmad Hamdi Siregar (101032330026), Maheswara Ariq Athallah (101032300050), Daffa Hermansyah (101032330090), Muhammad Al Qarnie (101032330043), dan Farrel Erza Farrandi (101032330169)  
**Afiliasi:** Program Studi S1 Teknik Komputer, Fakultas Teknik Elektro, Universitas Telkom, Bandung, Indonesia  
**Mata Kuliah:** Robotics and Intelligent System (CEH4C3)  

---

**ABSTRAK**  
Pada perkebunan buah berjalur lurus dan panjang seperti jeruk limau, menjaga keseragaman distribusi air ke tiap pohon bukan perkara mudah. Penyiraman manual memakan waktu pada koridor panjang, sedangkan sistem pipa atau *sprinkler* konvensional kerap mengalami penurunan tekanan air (*pressure drop*) dari pangkal ke ujung jalur dan membasahi area di luar zona akar. Makalah ini menyajikan perancangan dan evaluasi simulasi **Dual-Arm Mobile Robot** berbasis **ROS 2 Humble**, **Gazebo 11**, **RViz2**, dan **Python** untuk navigasi jalur terpendek serta penyiraman presisi. Robot memadukan penggerak *differential drive*, algoritma **Global Capacitated A\*** dengan penjadwalan isi ulang tangki, sensor **LiDAR 2D** (`/scan`) untuk perencanaan ulang jalur (*live replanning*), serta sepasang lengan planar 2-DoF berbasis *Inverse Kinematics* secara *goal-coordinated* menuju zona akar (radius $0{,}5\text{--}0{,}8\text{ m}$) sesuai tinggi pohon ($0{,}8\text{--}1{,}2\text{ m}$) tanpa mengenai batang utama. Evaluasi dilakukan pada empat skenario bertahap: arena *baseline* tiga koridor (`3row`, $18{,}0 \times 13{,}6\text{ m}$, $12$ pohon) serta arena perluasan lima koridor dengan satu lorong melintang tengah (`5row_full`, `5row_selective`, dan `5row_dynamic`, $18{,}0 \times 22{,}4\text{ m}$, $20$ pohon). Hasil pengujian menunjukkan penghematan jarak tempuh sebesar $33{,}19\%\text{--}43{,}41\%$ dibanding sapuan tetap (*naive fixed sweep*), penurunan jumlah node ekspansi **A\*** sebesar $49{,}47\%\text{--}62{,}87\%$ dibanding **Dijkstra**, waktu hitung A\* per segmen di bawah $3{,}31\text{ ms}$, waktu *replan* rata-rata $0{,}65\text{ ms}$ tanpa menabrak dua rintangan dinamis mendadak, galat dosis air maksimal $1{,}55\%$, serta jarak kering aman batang minimal $34{,}8\text{ cm}$.

**KATA KUNCI**  
*Dual-Arm Mobile Robot*, ROS 2, Algoritma A\*, LiDAR 2D, *Live Replanning*, *Inverse Kinematics* 2-DoF, Penyiraman Presisi.

---

## I. PENDAHULUAN

Pada kebun buah berjalur lurus dan panjang seperti perkebunan jeruk limau, distribusi air yang merata ke setiap pohon sering menjadi kendala. Penyiraman manual sulit menjaga takaran air tetap konsisten antar-pohon, terutama saat pekerja harus menyusuri lorong kebun yang panjang. Pemakaian pipa, selang, atau *sprinkler* memang membantu, tetapi pada jalur panjang tekanan air cenderung turun (*pressure drop*) dari pangkal ke ujung sehingga volume air yang keluar tidak merata. Cara konvensional ini juga boros karena membasahi tanah di luar perakaran, berisiko membuat pangkal batang terlalu lembap, dan selang panjang yang melintang sering tersangkut atau mengganggu akses perawatan [7]. Idealnya, pohon jeruk limau menerima takaran air terukur sekitar $10\text{--}15\text{ liter}$ tepat di area akar (radius $0{,}5\text{--}0{,}8\text{ m}$) tanpa membasahi batang utamanya.

Penggunaan robot pertanian memberi jalan keluar untuk menyiram atau menyemprot tanaman secara selektif dengan volume yang lebih terkendali dibanding metode seragam [4]–[6], [10]. Pada lorong tanaman yang berjajar rapi, *mobile robot* beroda dengan dua lengan (*dual-arm*) cocok diterapkan karena mendukung kerja *goal-coordinated*: lengan kiri dan kanan bergerak bersamaan secara independen menyiram dua sisi baris pohon sekaligus tanpa perlu memutar badan robot [11]. Robot juga dirancang membawa tangki air sendiri tanpa menarik selang panjang supaya geraknya di koridor tetap bebas hambatan [7].

Atas dasar pertimbangan tersebut, penelitian ini merancang dan menguji simulasi **Dual-Arm Mobile Robot** menggunakan **ROS 2 Humble** dan bahasa **Python** [1], [9]. Pendekatan simulasi didahulukan karena pada literatur robotika pertanian, lebih dari separuh penelitian kendali robot bergerak diuji lewat simulator sebelum diterapkan pada perangkat fisik [8]. Untuk menghindari kesan navigasi yang sekadar mengikuti garis lurus pada peta sempit, sistem dievaluasi dalam empat skenario bertahap: (1) **`3row`** sebagai *baseline* tiga koridor ($12$ pohon); (2) **`5row_full`** pada arena lima koridor dengan satu lorong melintang tengah ($20$ pohon kering); (3) **`5row_selective`** yang hanya mengunjungi $12$ pohon kering dan melewati $8$ pohon lembap; serta (4) **`5row_dynamic`** yang menambahkan dua peti rintangan mendadak dan dideteksi murni melalui sensor **LiDAR 2D** (`/scan`) agar robot melakukan *live replanning* A\*. Kinerja pencarian rute turut dibandingkan langsung terhadap **Dijkstra** berdasarkan jumlah node yang dieksplorasi.

Selanjutnya, **Bagian II** menguraikan arsitektur ROS 2, algoritma navigasi *Global Capacitated A\**, mekanisme *live replanning* berbasis LiDAR, model *Inverse Kinematics* 2-DoF, dan rancangan uji. **Bagian III** memaparkan implementasi model URDF, dunia 3D Gazebo 11, dan node Python. **Bagian IV** menyajikan hasil pengujian empat skenario, validasi penghindaran rintangan dinamis, evaluasi presisi IK serta dosis air, dan pembahasan keterbatasan. **Bagian V** menutup makalah dengan kesimpulan dan arah pengembangan.

---

## II. ARSITEKTUR SISTEM DAN METODOLOGI

### A. Gambaran Umum Sistem dan Lingkungan Simulasi ROS 2

Alur kerja sistem dibagi ke dalam empat blok utama seperti ditunjukkan pada **Gambar 1**, yaitu *Input & Pemodelan Kebun Multi-Koridor*, *Navigasi Mobile Base*, *Kontrol Dual-Arm*, dan *Eksekusi & Logging*.

![Gambar 1. Diagram Blok Arsitektur Sistem Dual-Arm Mobile Robot](Gambar_1_Arsitektur_Sistem.png)

Lingkungan kebun dibangun dalam dua bentuk yang saling melengkapi:
1. **Arena Simulasi 3D (Gazebo 11 / RViz2) dan Model URDF:** Memuat robot beroda dua lengan lengkap dengan sensor LiDAR 2D, koridor tanaman, jalur penghubung di sisi barat, timur, serta lorong tengah (*cross-aisle* pada arena 5 koridor), rintangan statis berupa parit melintang atau balok penghalang, peti rintangan dinamis, dan satu *refill station*.
2. **Peta Grid 2D (*Known Map*) dan Persepsi LiDAR 2D:** Peta okupansi *C-space* resolusi $0{,}25\text{ m/sel}$ menyimpan koordinat pohon, status kelembapan tanah, tinggi tajuk ($0{,}8\text{--}1{,}2\text{ m}$), rintangan statis, dan titik *refill* [1], [2]. Ketika rintangan tak terduga muncul di jalan saat misi berlangsung, peta lokal diperbarui secara langsung dari pembacaan `/scan` LiDAR 2D tanpa membaca daftar rintangan dinamis dari *ground truth*.

Pembagian fungsi antar-node pada ekosistem ROS 2 dirangkum pada **Tabel 1**.

**TABEL 1. Bagian Sistem dan Fungsi Node pada Simulasi ROS 2.**

| Bagian Sistem | Fungsi Utama pada Simulasi ROS 2 |
| :--- | :--- |
| **Arena 3D & Peta 2D** | Model URDF robot (dengan `lidar_link`), arena 3/5 koridor, dan *known map* 2D. |
| **Manajemen Rintangan Dinamis** | Memunculkan peti tak terduga ke arena Gazebo dan RViz2 saat robot memasuki zona pemicu. |
| **Node Navigasi A\* & LiDAR** | Menghitung rute *Global Capacitated A\**, membaca `/scan`, dan memicu *live replanning*. |
| **Node Dual-Arm 2-DoF** | Menghitung sudut bahu dan siku (*Inverse Kinematics*) lengan kiri dan/atau kanan. |
| **Node Dosis & Logger** | Mengatur FSM, integrasi katup solenoid virtual, dan merekam metrik ke CSV serta grafik. |

### B. Navigasi Mobile Base, Global Capacitated A*, dan Live Replanning

Penggerak robot memakai model ***differential drive*** dengan dua roda utama kiri-kanan dan roda penyeimbang [1]. Pengendali lintasan menerapkan fase gerak *ROTATE_TO_WP → DRIVE_STRAIGHT → ALIGN_GOAL_YAW* agar robot berputar di sumbu titik tengah sebelum melaju lurus di tengah jalan selebar $1{,}26\text{ m}$.

Perencanaan rute statis mengikuti pendekatan *Metric Path Planning* [1], [2] pada grid ortogonal 4-arah (*C-space* diinflasi dengan radius $0{,}30\text{--}0{,}34\text{ m}$). **Algoritma A\*** memakai heuristik jarak Manhattan terhadap titik tujuan, dan efisiensinya dibandingkan langsung terhadap **Dijkstra** (heuristik nol) melalui rasio pengurangan jumlah node yang dieksplorasi. Untuk penjadwalan multi-pohon sekaligus isi ulang tangki air berkapasitas $60\text{ L}$ [7], sistem menjalankan **Global Capacitated A\*** memakai *Dynamic Programming* (DP) eksak ketika jumlah titik henti $n \le 12$, disertai *fallback greedy nearest-neighbor* bila skala kebun melebihi $12$ titik henti. Pada mode selektif, pohon dengan kelembapan tanah awal $\ge 32{,}0\%$ diberi kebutuhan dosis $0\text{ L}$ sehingga otomatis dilewati (*SKIP*) dan tidak dimasukkan ke daftar titik henti aktif.

Untuk menghadapi rintangan mendadak (*dynamic obstacle*), node navigasi **hanya** memantau topik `/scan` dari LiDAR 2D. Setiap sinar pada rentang jarak $0{,}30\text{--}3{,}10\text{ m}$ dan sudut depan $|\theta| \le 1{,}35\text{ rad}$ (di luar filter *self-hit* $0{,}72\text{ m}$) diproyeksikan ke koordinat dunia. Jika sebuah sel jalan raya awal menerima sedikitnya tiga kali pantulan (`hit_counts >= 3`), sel tersebut beserta radius inflasi $0{,}52\text{ m}$ ditandai sebagai area terhalang dinamis. Selama terdapat sel dinamis aktif dan jeda *replan* ($0{,}5\text{ s}$) telah lewat, sistem selalu memeriksa ulang setiap segmen jalur yang tersisa; begitu terpotong, jalur lama dibatalkan dan A\* langsung menghitung rute memutar baru menuju tujuan yang sama.

### C. Kontrol Dual-Arm Manipulator (2-DoF Inverse Kinematics)

Pada sisi kiri dan kanan bodi terpasang sepasang lengan planar **2-DoF** (sendi bahu dan siku) dengan panjang ruas $L_1 = 0{,}45\text{ m}$ dan $L_2 = 0{,}45\text{ m}$ (jangkauan total $0{,}90\text{ m}$). Konfigurasi dua derajat kebebasan dipilih karena perhitungan kinematikanya ringkas dan gerakannya lebih stabil dibanding lengan bersendi banyak untuk tugas penyemprotan kebun [3], [12].

Ketika robot berhenti di samping pohon, koordinat target zona akar dan tinggi tajuk ($0{,}8\text{--}1{,}2\text{ m}$) pada *Task Space* diubah menjadi sudut bahu ($\theta_1$) dan siku ($\theta_2$) di *Joint Space* lewat ***Inverse Kinematics* (*elbow-up*)** [1], menyesuaikan orientasi aktual robot serta posisi sisi pohon (satu lengan bila pasangan sebelahnya lembap, atau dua lengan bersamaan bila keduanya kering) [6], [11].

### D. Alur Kerja (FSM), Dosis VRI, dan Skenario Pengujian

Alur operasional diatur dengan **Finite State Machine (FSM)** seperti pada **Gambar 2** [1]. Robot membaca konfigurasi peta, kebutuhan air per pohon berbasis neraca air tanah (*Variable-Rate Irrigation* / VRI), serta posisi *refill station*. Sebelum menuju *stop* berikutnya, sistem memeriksa kecukupan tangki; bila kurang, A\* mengarahkan robot mengisi ulang ke $60\text{ L}$. Saat tiba di titik henti, lengan 2-DoF menjangkau zona akar, katup solenoid virtual mengalirkan dosis target (dengan pemodelan *ramp-up* $0{,}08\text{ s}$ dan *shutoff lag* $0{,}05\text{ s}$), lalu lengan dilipat sebelum melanjutkan misi.

![Gambar 2. Diagram Alir Operasional (FSM) Dual-Arm Mobile Robot](Gambar_2_Flowchart_Sistem.png)

Pengujian dijalankan pada empat skenario progresif:
1. **`3row` (Baseline):** $3$ koridor, $2$ jalan vertikal, $12$ pohon kering, $4$ rintangan statis.
2. **`5row_full`:** $5$ koridor, $3$ jalan vertikal (dengan *cross-aisle* tengah $x = 9{,}00\text{ m}$), $20$ pohon kering, $6$ rintangan statis.
3. **`5row_selective`:** Arena $5$ koridor yang sama dengan $12$ pohon kering (`TARGET`) dan $8$ pohon lembap (`SKIP`: `T03, T04, T05, T09, T10, T12, T17, T18`).
4. **`5row_dynamic`:** Sama seperti `5row_selective`, ditambah dua peti rintangan mendadak (`dyn_obs_2` di jalan barat dan `dyn_obs_1` di Koridor 2) yang wajib dihindari lewat deteksi `/scan`.

Target keberhasilan tiap metrik tercantum pada **Tabel 2**.

**TABEL 2. Parameter dan Target Keberhasilan Uji Simulasi.**

| Parameter Uji | Target Keberhasilan |
| :--- | :--- |
| **Efisiensi & Adaptivitas Jalur A\*** | Rute terpendek bebas tabrakan, hemat dibanding sapuan tetap, dan berhasil *detour* saat ada peti dinamis. |
| **Waktu Hitung A\*** | Waktu komputasi rute per segmen di bawah $50\text{ ms}$. |
| **Ketepatan Ujung Lengan & Batang** | Galat posisi *nozzle* $\le 3\text{ cm}$ (rata-rata/maks) dan jarak kering batang minimal $30\text{ cm}$. |
| **Takaran Air & Laju Kerja** | Galat dosis virtual $\le \pm 5\%$ dengan laju kerja rata-rata $\le 24\text{ detik/pohon}$ pada jalur statis. |

---

## III. IMPLEMENTASI SIMULASI ROS 2 DAN GAZEBO

### A. Pemodelan Robot URDF (dengan LiDAR 2D) dan Arena 3D

Simulasi dikemas dalam paket **`dual_arm_orchard`** pada **ROS 2 Humble** (Ubuntu 22.04 WSL2) memakai **Gazebo 11** dan **RViz2** [9]. Geometri fisik robot didefinisikan dalam `dual_arm_robot.urdf`: sasis *differential drive* $0{,}72 \times 0{,}50\text{ m}$ (jarak antar-roda $0{,}54\text{ m}$, diameter roda $0{,}22\text{ m}$), tangki virtual $60\text{ L}$, dua lengan 2-DoF ($L_1 = L_2 = 0{,}45\text{ m}$, tinggi bahu $0{,}56\text{ m}$), serta sensor **`lidar_link`** di bagian depan sasis (`xyz = [0,34; 0; 0,17] m`). Pada Gazebo, sensor dijalankan oleh plugin `libgazebo_ros_ray_sensor.so` (`121` sinar, sudut pandang $\pm 120^\circ$, jangkauan $0{,}22\text{--}4{,}50\text{ m}$, laju $10\text{ Hz}$) yang memublikasikan `/scan`. Aktuator roda dan lengan dikendalikan plugin `gazebo_ros_diff_drive` dan `gazebo_ros_joint_pose_trajectory`.

Dua lingkungan dunia disiapkan:
- **`orchard_3corridors.world` (`3row`):** Luas $18{,}0 \times 13{,}6\text{ m}$, tiga koridor jalan selebar $1{,}26\text{ m}$, jalan penghubung barat ($x = 1{,}75\text{ m}$) dan timur ($x = 16{,}25\text{ m}$), $12$ pohon uji (`T01–T12`), $4$ rintangan statis, dan *refill station* di $(1{,}75;\; 4{,}60)\text{ m}$ (**Gambar 3**).
- **`orchard_5corridors.world` (`5row_*`):** Luas $18{,}0 \times 22{,}4\text{ m}$, lima koridor ($y = 2{,}4;\; 6{,}8;\; 11{,}2;\; 15{,}6;\; 20{,}0\text{ m}$), tiga jalan vertikal termasuk *cross-aisle* tengah ($x = 1{,}75;\; 9{,}00;\; 16{,}25\text{ m}$), $20$ pohon uji (`T01–T20`), $6$ rintangan statis (parit penghubung dan balok tepi koridor), serta *refill station* di $(1{,}75;\; 9{,}00)\text{ m}$.

![Gambar 3. Tampilan arena 3D tiga koridor dan model Dual-Arm Mobile Robot pada simulasi Gazebo 11](Gambar_3_Simulasi_Gazebo_3D.png)

### B. Implementasi Node ROS 2 dan Skrip Peluncuran Terpadu

Seluruh logika ditulis dalam Python (`rclpy`) dan dikemas ke enam modul utama:
1. **`orchard_core.py`:** Perhitungan VRI neraca air tanah, IK/FK 2-DoF, grid *C-space* statis/dinamis, A\* serta penghitung node Dijkstra, dan penjadwal DP/greedy.
2. **`astar_nav.py`:** Node navigasi ortogonal, filter pantulan `/scan` LiDAR, inflasi rintangan dinamis, pemublikasian jalur lama (`/astar_path_old`) serta sel eksplorasi (`/astar_explored`), dan pengendali *differential drive*.
3. **`dual_arm_ik.py`:** Node penggerak sendi lengan kiri/kanan berdasarkan orientasi aktual robot di tiap *stop* (mendukung mode satu-lengan maupun dua-lengan).
4. **`dynamic_obstacle_manager.py`:** Memantau zona pemicu robot dan memunculkan peti rintangan (`dyn_obs_1`, `dyn_obs_2`) via layanan `/spawn_entity` pada Gazebo serta penanda RViz2.
5. **`sim_kinematic_bridge.py`:** Jembatan kinematik $50\text{ Hz}$ untuk pengujian cepat RViz2/*headless*, dilengkapi *raycast* sintetis 2D *slab intersection* ke `/scan` ($10\text{ Hz}$, `121` sinar) agar logika A\* identik dengan Gazebo.
6. **`fsm_logger.py`:** Pengatur state FSM, integrator katup solenoid, perekam log CSV, JSON ringkasan metrik, serta pembuat grafik Matplotlib otomatis.

Keempat skenario dapat dijalankan langsung memakai satu argumen peluncuran:
- Gazebo 3D + RViz2 berdampingan: `ros2 launch dual_arm_orchard orchard_gazebo.launch.py scenario:=5row_dynamic rviz:=true`
- Mode ringan RViz2: `ros2 launch dual_arm_orchard orchard_rviz.launch.py scenario:=5row_selective`

---

## IV. HASIL PENGUJIAN DAN ANALISIS

### A. Perbandingan Kinerja 4 Skenario dan Efisiensi A* vs Dijkstra

Seluruh empat skenario berhasil menyelesaikan misi secara penuh tanpa tabrakan. Ringkasan kuantitatif dari berkas `summary_metrics.json` masing-masing skenario disajikan pada **Tabel 3**. Sebagai pembanding awal di Gazebo 11 penuh, skenario `3row` juga pernah dijalankan secara langsung dan menghasilkan lintasan $83{,}39\text{ m}$ dalam $142{,}92\text{ s}$ dengan galat IK maksimal $2{,}79\text{ cm}$ (di bawah batas $3{,}0\text{ cm}$).

**TABEL 3. Perbandingan Kinerja Empat Skenario Pengujian (ROS 2 Humble).**

| Metrik Evaluasi | `3row` (Baseline) | `5row_full` | `5row_selective` | `5row_dynamic` |
| :--- | ---: | ---: | ---: | ---: |
| Dimensi / Koridor / Jalan Vertikal | 18,0×13,6 m / 3 / 2 | 18,0×22,4 m / 5 / 3 | 18,0×22,4 m / 5 / 3 | 18,0×22,4 m / 5 / 3 |
| Pohon Aktif / *Skip* (Total) | 12 / 0 (12) | 20 / 0 (20) | 12 / 8 (20) | 12 / 8 (20) |
| Titik Henti Aktif / Jumlah *Refill* | 9 / 2 | 10 / 4 | 7 / 2 | 7 / 2 |
| Waktu Misi Total (detik) | 249,90 | 422,05 | 284,90 | 324,70 |
| Rata-rata Waktu per Pohon (detik) | 20,03 | 20,58 | 23,13 | 26,44 |
| Jarak Tempuh Aktual (m) | 81,56 | 156,50 | 99,87 | 117,91 |
| *Naive Fixed Sweep* (m) | 130,36 | 257,88 | 176,48 | 176,48 |
| Hemat Jarak vs *Naive* (%) | 37,44% | 39,31% | **43,41%** | 33,19% |
| Node Ekspansi A\* vs Dijkstra | 1.092 vs 2.161 | 3.240 vs 8.031 | 1.970 vs 5.305 | 1.970 vs 5.305 |
| Pengurangan Node A\* (%) | **49,47%** | **59,66%** | **62,87%** | **62,87%** |
| Waktu Hitung A\* Rata-rata / Maks (ms) | 0,39 / 1,95 | 0,80 / 3,31 | 0,71 / 1,12 | 0,69 / 1,30 |
| Jumlah *Live Replan* / Rata-rata (ms) | 0 / — | 0 / — | 0 / — | **5 / 0,65** |
| Proyeksi Kebun 100 m (m / menit) | 509,73 / 26,03 | 978,15 / 43,96 | 624,20 / 29,68 | 736,93 / 33,82 |
| Galat IK Rata-rata / Maks (cm) | 1,81 / 3,26* | 1,80 / 3,40* | 1,41 / 2,85 | 1,36 / 2,95 |
| Jarak Kering Batang Min (cm) | 34,8 | 36,8 | 36,8 | 36,8 |
| Total Air / Galat Dosis Maks | 153,56 L / 1,55% | 255,69 L / 1,55% | 151,92 L / 1,55% | 151,82 L / 1,53% |

*\*Catatan: Pada mode kinematik RViz2, galat IK maksimal `3row` dan `5row_full` sedikit melewati batas $3{,}0\text{ cm}$ akibat toleransi berhenti; rata-ratanya tetap $\le 1{,}81\text{ cm}$.*

Perluasan peta dari tiga ke lima koridor disertai satu *cross-aisle* tengah langsung memperlihatkan manfaat heuristik A\*. Persentase pengurangan node ekspansi terhadap Dijkstra meningkat tajam dari **$49{,}47\%$** pada `3row` menjadi **$59{,}66\%$** pada `5row_full` dan **$62{,}87\%$** pada `5row_selective` karena ruang pencarian bercabang semakin besar. Pada **Gambar 4**, lintasan `5row_selective` memotong melalui *cross-aisle* tengah ($x = 9{,}00\text{ m}$), meliuk menghindari balok `obs_corr2_block` di Koridor 2, sekaligus melewati delapan pohon lembap (`T03, T04, T05, T09, T10, T12, T17, T18`), sehingga memangkas jarak tempuh **$43{,}41\%$** dibanding sapuan tetap ($99{,}87\text{ m}$ vs $176{,}48\text{ m}$) serta memangkas dua siklus *refill* dibanding `5row_full`.

![Gambar 4. Lintasan Global Capacitated A* pada skenario 5row_selective (12/20 pohon kering, 8 skip, 2× refill)](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_selective/fig_1_orchard_astar_trajectory.png)

### B. Validasi Persepsi LiDAR 2D dan Live Replanning A* (`5row_dynamic`)

Skenario `5row_dynamic` membuktikan bahwa navigasi robot benar-benar ditentukan oleh algoritma pencarian rute dan persepsi sensor, bukan jalur *hardcoded*. **Gambar 5** menampilkan respons robot terhadap dua peti rintangan yang muncul mendadak di jalur aktif:
1. **`dyn_obs_2` di jalan barat $(1{,}75;\; 5{,}00)\text{ m}$:** Rute pra-replan menuju `STOP_2` (garis merah putus-putus) mengarah tepat ke peti. Begitu sinar LiDAR mendeteksi muka peti, robot memicu pemetaan ulang (bintang kuning di Koridor 1) dalam tiga pembaruan bertahap saat sudut pandang terbuka ($0{,}43\text{ ms}$, $0{,}47\text{ ms}$, dan $0{,}70\text{ ms}$), lalu memilih rute memutar lewat **Koridor 1 → *cross-aisle* tengah ($x = 9{,}00\text{ m}$) → Koridor 2** (panjang *detour* akhir $15{,}03\text{ m}$, ekspansi $226$ node).
2. **`dyn_obs_1` di Koridor 2 $(7{,}14;\; 6{,}80)\text{ m}$:** Setelah mengisi ulang tangki dan berangkat ke `STOP_3`, robot memindai peti yang menutup jalur tengah Koridor 2. Setelah dua pembaruan A\* ($0{,}44\text{ ms}$ dan $1{,}19\text{ ms}$), robot mundur ke jalan barat, naik ke **Koridor 3**, melintas hingga jalan timur ($x = 16{,}25\text{ m}$), lalu turun ke Koridor 2 (*detour* akhir $21{,}39\text{ m}$, ekspansi $437$ node).

![Gambar 5. Bukti visual live replanning A* berbasis LiDAR 2D pada skenario 5row_dynamic (nol tabrakan dengan kedua peti)](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_dynamic/fig_1_orchard_astar_trajectory.png)

Jejak aktual hitam pada Gambar 5 sama sekali tidak menyentuh kotak magenta `dyn_obs_1` maupun `dyn_obs_2`. Akibat dua *detour* penuh tersebut, total jarak tempuh naik dari $99{,}87\text{ m}$ (`5row_selective`) menjadi **$117{,}91\text{ m}$**, tetapi tetap **$33{,}19\%$ lebih hemat** daripada sapuan tetap ($176{,}48\text{ m}$). Seluruh lima peristiwa *replan* tuntas rata-rata dalam **$0{,}65\text{ ms}$** (maks $1{,}19\text{ ms}$), jauh di bawah batas $50\text{ ms}$. Uji *smoke test* *headless* Gazebo 11 untuk `5row_dynamic` turut memverifikasi bahwa `spawn_entity.py` memuat robot dengan `lidar_link` tanpa error serta topik `/scan` aktif memublikasikan data `LaserScan` dari plugin `libgazebo_ros_ray_sensor.so`.

### C. Evaluasi Presisi IK, Dosis VRI, dan Diskusi Keterbatasan

Akurasi manipulasi lengan 2-DoF dan keamanan batang pada skenario `5row_dynamic` diperlihatkan pada **Gambar 6**. Seluruh $12$ pohon kering berhasil dijangkau dengan galat rata-rata **$1{,}36\text{ cm}$** dan galat maksimal **$2{,}95\text{ cm}$** (memenuhi batas $\le 3{,}0\text{ cm}$), sementara jarak kering tepi semprotan terhadap batang utama selalu minimal **$36{,}8\text{ cm}$** (melebihi ambang aman $30\text{ cm}$). Pada `3row` ($3{,}26\text{ cm}$) dan `5row_full` ($3{,}40\text{ cm}$) mode kinematik RViz2, galat puncak sempat melewati $3{,}0\text{ cm}$ akibat toleransi berhenti akhir sasis sebesar beberapa sentimeter sebelum lengan mengunci sudut; penyempitan toleransi posisi akhir atau kompensasi posisi *real-time* saat berhenti dapat menghilangkan lonjakan tersebut.

![Gambar 6. Galat posisi ujung nozzle (kiri) dan jarak kering aman ke batang (kanan) pada skenario 5row_dynamic](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_dynamic/fig_3_ik_rootzone_accuracy.png)

Profil dosis VRI dan siklus tangki $60\text{ L}$ ditampilkan pada **Gambar 7**. Pengendali katup solenoid virtual dengan kompensasi *shutoff lag* menjaga selisih dosis maksimal di **$1{,}53\%$** pada `5row_dynamic` (seluruh skenario $\le 1{,}55\%$, jauh di bawah batas $\pm 5\%$). Dua kali kunjungan ke *refill station* mencegah tangki kosong selama misi (sisa minimum mendekati $2\text{ L}$ sebelum pengisian kedua). Adapun rata-rata waktu operasi per pohon pada skenario statis berada di rentang $20{,}03\text{--}23{,}13\text{ s}$ (memenuhi target $\le 24\text{ s/pohon}$), sedangkan pada `5row_dynamic` naik menjadi **$26{,}44\text{ s/pohon}$** karena tambahan perjalanan *detour* menghindari dua rintangan mendadak.

![Gambar 7. Perbandingan dosis VRI target vs aktual (kiri) dan profil volume tangki 60 L (kanan) pada 5row_dynamic](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_dynamic/fig_4_vri_water_tank_cycle.png)

Beberapa keterbatasan simulasi saat ini masih dapat ditingkatkan pada pengembangan berikutnya: (1) uji fisika penuh Gazebo 11 untuk ketiga skenario 5 koridor baru diverifikasi pada level *smoke test* (`/scan` dan `/spawn_entity`), sehingga pengujian *end-to-end* dengan *physics engine* serta *noise* sensor nyata perlu dilakukan; (2) pencarian ulang saat rintangan muncul masih memanggil ulang A\* dari awal (bisa dihemat menggunakan **D\* Lite**); dan (3) kombinasi peta grid A\* dengan graf **Voronoi** dapat menambah alternatif jalur lebih aman di tengah koridor lebar.

---

## V. KESIMPULAN

Makalah ini telah merancang, mengimplementasikan, dan mengevaluasi simulasi 3D **Dual-Arm Mobile Robot** berbasis **ROS 2 Humble** untuk penyiraman presisi kebun jeruk limau pada empat skenario bertahap (`3row`, `5row_full`, `5row_selective`, dan `5row_dynamic`). Perluasan arena menjadi lima koridor dengan satu *cross-aisle* tengah, pemilihan pohon selektif berbasis kelembapan tanah, serta integrasi sensor **LiDAR 2D** (`/scan`) menjawab kelemahan peta sempit dengan membuktikan bahwa algoritma **A\*** benar-benar mengatur keputusan rute secara dinamis.

Secara kuantitatif, navigasi *Global Capacitated A\** memangkas jarak tempuh sebesar **$33{,}19\%\text{--}43{,}41\%$** dibanding sapuan tetap, menurunkan node ekspansi **$49{,}47\%\text{--}62{,}87\%$** dibanding Dijkstra, dan menyelesaikan *live replanning* rata-rata dalam **$0{,}65\text{ ms}$** tanpa tabrakan pada dua rintangan mendadak. Pengendalian *dual-arm* 2-DoF mencapai galat IK rata-rata **$1{,}36\text{--}1{,}81\text{ cm}$** dengan jarak kering batang minimal **$34{,}8\text{ cm}$** serta selisih dosis maksimal **$1{,}55\%$**. Pekerjaan lanjutan dapat difokuskan pada eksekusi *end-to-end* Gazebo 11 untuk seluruh skenario 5 koridor, penambahan *noise* LiDAR, perbandingan terhadap jalur **Voronoi** atau **D\* Lite**, serta pengujian langsung pada prototipe fisik.

---

## REFERENSI

[1] Materi Kuliah *Robotics and Intelligent System* (CEH4C3): *Lecture 1* (Introduction to Robotics), *Lecture 3* (Kinematics), *Lecture 4* (Path & Trajectory Planning), *Lecture 5* (Robot Autonomy & FSM), *Lecture 6* (Metric Path Planning A\*), dan *Lecture 9* (ROS), Universitas Telkom.  
[2] R. R. Murphy, *Introduction to AI Robotics*, MIT Press.  
[3] S. I. Abdelmaksoud, M. H. Al-Mola, G. E. M. Abro, and V. S. Asirvadam, "In-Depth Review of Advanced Control Strategies and Cutting-Edge Trends in Robot Manipulators," *IEEE Access*, vol. 12, pp. 47672–47701, 2024.  
[4] Q. Zhang, M. Karkee, and A. Tabb, "The use of agricultural robots in orchard management," in *Robotics and automation for improving agriculture*, J. Billingsley, Ed. Burleigh Dodds Science Publishing, 2019, pp. 187–214.  
[5] D. Gerdan Koc, C. Koc, and M. Comakli, "AI-powered autonomous spraying robot for precision orchard applications," *Journal of Agricultural Engineering*, 2025, doi: 10.4081/jae.2025.1766.  
[6] Y. Wang, W. Jia, M. Ou, X. Wang, and X. Dong, "A Review of Orchard Canopy Perception Technologies for Variable-Rate Spraying," *Sensors*, vol. 25, p. 4898, 2025, doi: 10.3390/s25164898.  
[7] N. Elkaoud, S. Ismail, R. Mahmoud, H. Taraby, S. Shang, D. Wang, and M. Rayan, "Efficient and Effective Irrigation Water Management Using Sprinkler Robot," *Eng*, vol. 6, no. 7, p. 138, 2025, doi: 10.3390/eng6070138.  
[8] R. Gu, S. Luan, Y. Zhao, S. Zhao, X. Kan, Y. Ma, T. Teng, Y. Sun, C. Li, X. Sun, and J. Wang, "Heterogeneous agricultural robots: a review of collaborative sensing and control, challenges and opportunities," *Front. Plant Sci.*, vol. 17, p. 1878431, 2026, doi: 10.3389/fpls.2026.1878431.  
[9] Open Robotics, *ROS 2 Documentation (Humble Hawksbill)*, [Online]. Tersedia: https://docs.ros.org/en/humble/  
[10] R. Oberti, M. Marchi, P. Tirelli, A. Calcante, M. Iriti, et al., "Selective spraying of grapevines for disease control using a modular agricultural robot," *Biosystems Engineering*, vol. 146, pp. 203–215, 2016, doi: 10.1016/j.biosystemseng.2015.12.004.  
[11] Y. Jo, Y. Park, J. Seol, J. Pak, B. Kim, C. Kim, and H. I. Son, "A Review on Dual-Arm Manipulation in Agriculture," *IEEE Access*, vol. 13, pp. 150379–150399, 2025, doi: 10.1109/ACCESS.2025.3602396.  
[12] S. A. Abbas, W. S. Qureshi, and A. Munir, "Design and Development of an Unmanned Orchard Spraying Robot with Two Degrees of Freedom," *Proc. IECON 2024 – 50th Annual Conference of the IEEE Industrial Electronics Society*, 2024, doi: 10.1109/IECON55916.2024.10905483.
