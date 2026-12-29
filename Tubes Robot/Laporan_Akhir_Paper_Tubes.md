# Perancangan dan Simulasi 3D Dual-Arm Mobile Robot Berbasis ROS 2 untuk Navigasi A* Adaptif dan Penyiraman Presisi pada Perkebunan Jeruk Limau

**Penulis:** Rahmad Hamdi Siregar (101032330026), Maheswara Ariq Athallah (101032300050), Daffa Hermansyah (101032330090), Muhammad Al Qarnie (101032300043), dan Farrel Erza Farrandi (101032330169)  
**Afiliasi:** Program Studi S1 Teknik Komputer, Fakultas Teknik Elektro, Universitas Telkom, Bandung, Indonesia  
**Mata Kuliah:** Robotics and Intelligent System (CEH4C3)  

---

**ABSTRAK**  
Pada perkebunan buah berjalur lurus dan panjang seperti jeruk limau, menjaga keseragaman distribusi air ke tiap pohon bukan perkara mudah. Penyiraman manual memakan waktu pada koridor panjang, sedangkan sistem pipa atau *sprinkler* konvensional kerap mengalami penurunan tekanan air (*pressure drop*) dari pangkal ke ujung jalur dan membasahi area di luar zona akar. Makalah ini menyajikan perancangan dan evaluasi simulasi fisika penuh **Dual-Arm Mobile Robot** berbasis **ROS 2 Humble**, **Gazebo 11** (`RTF = 1,0×`), **RViz2**, dan **Python** untuk navigasi jalur terpendek serta penyiraman presisi. Robot memadukan penggerak *differential drive*, algoritma **Global Capacitated A\*** dengan penjadwalan isi ulang tangki, sensor **LiDAR 2D** (`/scan`) dengan rem darurat dan perencanaan ulang jalur (*live replanning*), serta sepasang lengan planar 2-DoF ber-sendi pergelangan *leveling* (*leveling wrist*) berbasis *Inverse Kinematics* dan umpan balik `/joint_states` aktual menuju zona akar (radius $0{,}5\text{--}0{,}8\text{ m}$) sesuai tinggi pohon ($0{,}8\text{--}1{,}2\text{ m}$) tanpa mengenai batang utama. Evaluasi *end-to-end* di Gazebo 11 dilakukan pada empat skenario bertahap: arena *baseline* tiga koridor (`3row`, $18{,}0 \times 13{,}6\text{ m}$, $12$ pohon) serta arena perluasan lima koridor dengan satu lorong melintang tengah (`5row_full`, `5row_selective`, dan `5row_dynamic`, $18{,}0 \times 22{,}4\text{ m}$, $20$ pohon). Hasil pengujian menunjukkan penghematan jarak tempuh sebesar **$32{,}66\%\text{--}42{,}98\%$** dibanding sapuan tetap (*naive fixed sweep*), penurunan jumlah node ekspansi **A\*** sebesar **$49{,}65\%\text{--}62{,}96\%$** dibanding **Dijkstra**, waktu hitung A\* per segmen di bawah **$1{,}92\text{ ms}$**, waktu *replan* rata-rata **$0{,}48\text{ ms}$** tanpa menabrak rintangan statis maupun dinamis, galat posisi *nozzle* aktual (`/joint_states`) maksimal **$0{,}89\text{ cm}$** dengan kemiringan *wrist* **$0{,}00^\circ$**, galat dosis air maksimal **$3{,}16\%$**, jarak kering aman batang minimal **$34{,}8\text{ cm}$**, serta laju kerja statis **$20{,}24\text{--}22{,}95\text{ detik/pohon}$**.

**KATA KUNCI**  
*Dual-Arm Mobile Robot*, ROS 2, Gazebo 11, Algoritma A\*, LiDAR 2D, *Live Replanning*, *Inverse Kinematics* 2-DoF, Penyiraman Presisi.

---

## I. PENDAHULUAN

Pada kebun buah berjalur lurus dan panjang seperti perkebunan jeruk limau, distribusi air yang merata ke setiap pohon sering menjadi kendala. Penyiraman manual sulit menjaga takaran air tetap konsisten antar-pohon, terutama saat pekerja harus menyusuri lorong kebun yang panjang. Pemakaian pipa, selang, atau *sprinkler* memang membantu, tetapi pada jalur panjang tekanan air cenderung turun (*pressure drop*) dari pangkal ke ujung sehingga volume air yang keluar tidak merata. Cara konvensional ini juga boros karena membasahi tanah di luar perakaran, berisiko membuat pangkal batang terlalu lembap, dan selang panjang yang melintang sering tersangkut atau mengganggu akses perawatan [7]. Idealnya, pohon jeruk limau menerima takaran air terukur sekitar $10\text{--}15\text{ liter}$ tepat di area akar (radius $0{,}5\text{--}0{,}8\text{ m}$) tanpa membasahi batang utamanya.

Penggunaan robot pertanian memberi jalan keluar untuk menyiram atau menyemprot tanaman secara selektif dengan volume yang lebih terkendali dibanding metode seragam [4]–[6], [10]. Pada lorong tanaman yang berjajar rapi, *mobile robot* beroda dengan dua lengan (*dual-arm*) cocok diterapkan karena mendukung kerja *goal-coordinated*: lengan kiri dan kanan bergerak bersamaan secara independen menyiram dua sisi baris pohon sekaligus tanpa perlu memutar badan robot [11]. Robot juga dirancang membawa tangki air sendiri tanpa menarik selang panjang supaya geraknya di koridor tetap bebas hambatan [7].

Atas dasar pertimbangan tersebut, penelitian ini merancang dan menguji simulasi **Dual-Arm Mobile Robot** menggunakan **ROS 2 Humble**, **Gazebo 11**, dan bahasa **Python** [1], [9]. Pendekatan simulasi didahulukan karena pada literatur robotika pertanian, lebih dari separuh penelitian kendali robot bergerak diuji lewat simulator sebelum diterapkan pada perangkat fisik [8]. Untuk menghindari kesan navigasi yang sekadar mengikuti garis lurus pada peta sempit, seluruh empat skenario diuji penuh *end-to-end* pada mesin fisika Gazebo 11 (`RTF = 1,0×`): (1) **`3row`** sebagai *baseline* tiga koridor ($12$ pohon); (2) **`5row_full`** pada arena lima koridor dengan satu lorong melintang tengah ($20$ pohon kering); (3) **`5row_selective`** yang hanya mengunjungi $12$ pohon kering dan melewati $8$ pohon lembap; serta (4) **`5row_dynamic`** yang menambahkan dua peti rintangan mendadak dan dideteksi murni melalui sensor **LiDAR 2D** (`/scan`) agar robot melakukan rem darurat bila diperlukan dan *live replanning* A\*. Kinerja pencarian rute turut dibandingkan langsung terhadap **Dijkstra** berdasarkan jumlah node yang dieksplorasi.

Selanjutnya, **Bagian II** menguraikan arsitektur ROS 2, algoritma navigasi *Global Capacitated A\**, mekanisme *live replanning* serta rem darurat berbasis LiDAR, model *Inverse Kinematics* 2-DoF dengan *leveling wrist*, dan rancangan uji. **Bagian III** memaparkan implementasi model URDF 6-sendi, dunia 3D Gazebo 11, dan node Python. **Bagian IV** menyajikan hasil pengujian fisika penuh empat skenario, validasi penghindaran rintangan dinamis, evaluasi presisi IK aktual serta dosis air, dan pembahasan keterbatasan. **Bagian V** menutup makalah dengan kesimpulan dan arah pengembangan.

---

## II. ARSITEKTUR SISTEM DAN METODOLOGI

### A. Gambaran Umum Sistem dan Lingkungan Simulasi ROS 2

Alur kerja sistem dibagi ke dalam empat blok utama seperti ditunjukkan pada **Gambar 1**, yaitu *Input, Peta Kebun & Persepsi Sensor*, *Navigasi Mobile Base*, *Kontrol Dual-Arm*, dan *Eksekusi, FSM & Pencatatan Data*.

![Gambar 1. Diagram Blok Arsitektur Sistem Dual-Arm Mobile Robot](Gambar_1_Arsitektur_Sistem.png)

Lingkungan kebun dibangun dalam dua bentuk yang saling melengkapi:
1. **Arena Simulasi 3D (Gazebo 11 / RViz2) dan Model URDF:** Memuat robot beroda dua lengan (6 sendi: bahu, siku, dan *leveling wrist* kiri-kanan) lengkap dengan sensor LiDAR 2D, dinding keliling 4 sisi, koridor tanaman, jalur penghubung di sisi barat, timur, serta lorong tengah (*cross-aisle* pada arena 5 koridor), rintangan statis berupa parit melintang atau balok penghalang, peti rintangan dinamis, dan satu *refill station*.
2. **Peta Grid 2D (*Known Map*) dan Persepsi LiDAR 2D:** Peta okupansi *C-space* resolusi $0{,}25\text{ m/sel}$ menyimpan koordinat pohon, status kelembapan tanah, tinggi tajuk ($0{,}8\text{--}1{,}2\text{ m}$), rintangan statis, dan titik *refill* [1], [2]. Ketika rintangan tak terduga muncul di jalan—termasuk peti di tepi jalan maupun jarak dekat—peta lokal diperbarui langsung dari pembacaan `/scan` LiDAR 2D tanpa membaca daftar rintangan dinamis dari *ground truth*.

Pembagian fungsi antar-node pada ekosistem ROS 2 dirangkum pada **Tabel 1**.

**TABEL 1. Bagian Sistem dan Fungsi Node pada Simulasi ROS 2.**

| Bagian Sistem | Fungsi Utama pada Simulasi ROS 2 |
| :--- | :--- |
| **Arena 3D & Peta 2D** | Model URDF 6-sendi (`lidar_link` + *leveling wrist*), arena 3/5 koridor berdinding keliling, dan *known map* 2D. |
| **Manajemen Rintangan Dinamis** | Memunculkan peti tak terduga ke Gazebo (`/spawn_entity`) dan RViz2 saat robot memasuki zona pemicu. |
| **Node Navigasi A\* & LiDAR** | Menghitung rute A\*, membaca `/scan`, memicu rem darurat (`RECOVER_BACK`), dan *live replanning*. |
| **Node Dual-Arm 2-DoF** | Menghitung IK bahu-siku + *leveling wrist*, menunggu `/joint_states` aktual sebelum menyemprot. |
| **Node Dosis & Logger** | Mengatur FSM berbasis *sim-clock*, katup solenoid 20 Hz, *startup handshake*, dan ekspor CSV/JSON/PNG. |

### B. Navigasi Mobile Base, Global Capacitated A*, dan Live Replanning

Penggerak robot memakai model ***differential drive*** dengan dua roda utama kiri-kanan dan roda penyeimbang [1]. Pengendali lintasan menerapkan fase gerak *ROTATE_TO_WP → DRIVE_STRAIGHT → ALIGN_GOAL_YAW* dengan toleransi posisi akhir rapat ($< 1{,}5\text{ cm}$ atau $< 3{,}5\text{ cm}$ *along-track*) dan toleransi orientasi akhir $< 0{,}012\text{ rad}$ ($0{,}69^\circ$) agar penempatan lengan konsisten presisi.

Perencanaan rute statis mengikuti pendekatan *Metric Path Planning* [1], [2] pada grid ortogonal 4-arah (*C-space* diinflasi $0{,}30\text{ m}$). **Algoritma A\*** memakai heuristik jarak Manhattan terhadap titik tujuan dengan *tie-breaking* ke nilai $g$ terbesar, dan efisiensinya dibandingkan langsung terhadap **Dijkstra** (heuristik nol) melalui rasio pengurangan jumlah node ekspansi. Untuk penjadwalan multi-pohon sekaligus isi ulang tangki air $60\text{ L}$ [7], sistem menjalankan **Global Capacitated A\*** memakai *Dynamic Programming* (DP) eksak untuk $n \le 12$ titik henti (termasuk dukungan *refill* awal saat $k = 0$), disertai *fallback greedy nearest-neighbor* untuk $n > 12$. Pada mode selektif, pohon dengan kelembapan tanah awal $\ge 32{,}0\%$ diberi dosis $0\text{ L}$ sehingga otomatis dilewati (*SKIP*).

Untuk menghadapi rintangan mendadak (*dynamic obstacle*), node navigasi **hanya** memantau topik `/scan` dari LiDAR 2D. Setiap sinar pada rentang jarak $0{,}22\text{--}3{,}10\text{ m}$ dan sudut depan $|\theta| \le 1{,}35\text{ rad}$ (di luar *bumper* depan $0{,}46\text{ m}$) diuji terhadap fungsi `is_on_detectable_road` (jarak Euclidean $\ge 0{,}14\text{ m}$ dari seluruh area statis) sehingga peti yang menjorok dari tepi jalan tetap terdeteksi tanpa memicu *false positive* dinding statis. Pantulan jarak dekat ($< 0{,}85\text{ m}$) langsung ditandai pada 1 deteksi, sedangkan jarak jauh memakai filter 3 deteksi dengan radius inflasi $0{,}52\text{ m}$ sambil melindungi sel posisi robot sendiri (`protect_cell`). Bila rintangan muncul tepat di sektor depan pada jarak $< 0{,}65\text{ m}$, robot langsung menjalankan **rem darurat** dan fase `RECOVER_BACK` (mundur $0{,}40\text{ m}$) sebelum memanggil ulang A\* untuk mencari rute memutar baru.

### C. Kontrol Dual-Arm Manipulator (2-DoF IK + Leveling Wrist)

Pada sisi kiri dan kanan bodi terpasang sepasang lengan planar **2-DoF** (sendi bahu dan siku, $L_1 = L_2 = 0{,}45\text{ m}$, jangkauan total $0{,}90\text{ m}$) ditambah sendi pergelangan *leveling* (`left/right_nozzle_joint`) [3], [12]. Ketika robot berhenti di samping pohon, koordinat target zona akar dan tinggi tajuk ($0{,}8\text{--}1{,}2\text{ m}$) pada *Task Space* diubah menjadi sudut bahu ($\theta_1$) dan siku ($\theta_2$) di *Joint Space* lewat ***Inverse Kinematics* (*elbow-up*)** [1], sedangkan sudut pergelangan diatur $\theta_w = \operatorname{wrap}(-\theta_1 - \theta_2)$ agar *nozzle* selalu mengarah tegak lurus ke bawah ($-Z$, kemiringan $0^\circ$).

Berbeda dari simulasi *open-loop*, node `dual_arm_ik.py` mengirimkan trajektori berdurasi delta terkoreksi (`4 × 0,20 s = 0,80 s`) dan **menunggu umpan balik `/joint_states` aktual** hingga seluruh sendi menetap (toleransi $\le 0{,}020\text{ rad}$ untuk bahu/siku) sebelum mengirim status `SPRAYING` dan menghitung galat *nozzle* dari posisi aktual robot maupun sendi. Saat berpindah antar-pohon, lengan dilipat ke konfigurasi *non-crossing stow* ($\theta_1 = 1{,}50\text{ rad}$, $\theta_2 = 2{,}78\text{ rad}$) dengan celah antar-ujung $18{,}65\text{ cm}$ dan tinggi $5\text{ cm}$ di atas tangki.

### D. Alur Kerja (FSM), Dosis VRI, dan Skenario Pengujian

Alur operasional diatur dengan **Finite State Machine (FSM)** berbasis **ROS 2 Simulation Clock** (`/clock`) seperti pada **Gambar 2** [1]. Sebelum mulai bergerak, FSM melakukan *startup handshake* memastikan `/odom`, `astar_nav`, dan `dual_arm_ik` siap menerima pesan. Kebutuhan air per pohon dihitung dari neraca air tanah (*Variable-Rate Irrigation* / VRI) pada pita akar, dan sebelum berangkat ke *stop* berikutnya sistem memeriksa sisa tangki plus margin keamanan ($+0{,}35\text{ L}$); bila kurang, rute ke *refill station* ($60\text{ L}$) disisipkan otomatis. Saat menyiram, katup solenoid virtual diintegrasikan pada $20\text{ Hz}$ (*ramp-up* $0{,}08\text{ s}$, *shutoff lag* $0{,}05\text{ s}$).

![Gambar 2. Diagram Alir Operasional (FSM) Dual-Arm Mobile Robot](Gambar_2_Flowchart_Sistem.png)

Pengujian *end-to-end* pada mesin fisika Gazebo 11 dijalankan pada empat skenario progresif:
1. **`3row` (Baseline):** $3$ koridor, $2$ jalan vertikal, $12$ pohon kering, $4$ rintangan statis.
2. **`5row_full`:** $5$ koridor, $3$ jalan vertikal (*cross-aisle* tengah $x = 9{,}00\text{ m}$), $20$ pohon kering, $6$ rintangan statis.
3. **`5row_selective`:** Arena $5$ koridor yang sama dengan $12$ pohon kering (`TARGET`) dan $8$ pohon lembap (`SKIP`: `T03, T04, T05, T09, T10, T12, T17, T18`).
4. **`5row_dynamic`:** Sama seperti `5row_selective`, ditambah dua peti rintangan mendadak (`dyn_obs_2` di jalan barat dan `dyn_obs_1` di Koridor 2) yang dideteksi murni via `/scan`.

Target keberhasilan tiap metrik tercantum pada **Tabel 2**.

**TABEL 2. Parameter dan Target Keberhasilan Uji Simulasi.**

| Parameter Uji | Target Keberhasilan |
| :--- | :--- |
| **Efisiensi & Adaptivitas Jalur A\*** | Rute terpendek bebas tabrakan, hemat dibanding sapuan tetap, dan berhasil *detour* saat ada peti dinamis. |
| **Waktu Hitung A\*** | Waktu komputasi rute per segmen di bawah $50\text{ ms}$. |
| **Ketepatan Ujung Lengan & Batang** | Galat posisi *nozzle* aktual (`/joint_states`) $\le 3\text{ cm}$ dan jarak kering batang minimal $30\text{ cm}$. |
| **Takaran Air & Laju Kerja** | Galat dosis virtual $\le \pm 5\%$ dengan laju kerja rata-rata $\le 24\text{ detik/pohon}$ pada skenario statis. |

---

## III. IMPLEMENTASI SIMULASI ROS 2 DAN GAZEBO

### A. Pemodelan Robot URDF (6-Sendi + LiDAR 2D) dan Arena 3D

Simulasi dikemas dalam paket **`dual_arm_orchard`** pada **ROS 2 Humble** (Ubuntu 22.04 WSL2) memakai **Gazebo 11** (`real_time_update_rate = 500`, `max_step_size = 0,002 s` → `RTF = 1,00×`) dan **RViz2** (`use_sim_time: True`) [9]. Geometri fisik robot didefinisikan dalam `dual_arm_robot.urdf`: sasis *differential drive* $0{,}72 \times 0{,}50\text{ m}$ (jarak antar-roda $0{,}54\text{ m}$, diameter roda $0{,}22\text{ m}$), tangki virtual $60\text{ L}$, dua lengan 2-DoF dengan *leveling wrist* (`left/right_nozzle_joint`, 6 sendi terpantau), serta sensor **`lidar_link`** di depan sasis (`xyz = [0,34; 0; 0,17] m`). Pada Gazebo, sensor dijalankan plugin `libgazebo_ros_ray_sensor.so` (`121` sinar, $\pm 120^\circ$, jangkauan $0{,}22\text{--}4{,}50\text{ m}$, laju $10\text{ Hz}$) yang memublikasikan `/scan`. Aktuator roda dan lengan dikendalikan plugin `gazebo_ros_diff_drive` dan `gazebo_ros_joint_pose_trajectory`.

Dua lingkungan dunia lengkap dengan **4 dinding keliling** disiapkan:
- **`orchard_3corridors.world` (`3row`):** Luas $18{,}0 \times 13{,}6\text{ m}$, tiga koridor jalan selebar $1{,}26\text{ m}$, jalan penghubung barat ($x = 1{,}75\text{ m}$) dan timur ($x = 16{,}25\text{ m}$), $12$ pohon uji (`T01–T12`), $4$ rintangan statis, dan *refill station* di $(1{,}75;\; 4{,}60)\text{ m}$.
- **`orchard_5corridors.world` (`5row_*`):** Luas $18{,}0 \times 22{,}4\text{ m}$, lima koridor ($y = 2{,}4;\; 6{,}8;\; 11{,}2;\; 15{,}6;\; 20{,}0\text{ m}$), tiga jalan vertikal termasuk *cross-aisle* tengah ($x = 1{,}75;\; 9{,}00;\; 16{,}25\text{ m}$), $20$ pohon uji (`T01–T20`) dengan papan koordinat khusus `Label_T01_5ROW..T20_5ROW`, $6$ rintangan statis, serta *refill station* di $(1{,}75;\; 9{,}00)\text{ m}$ (**Gambar 3**).

![Gambar 3. Tampilan arena 3D lima koridor (orchard_5corridors.world), 4 dinding keliling, peti rintangan dinamis, refill station, dan Dual-Arm Mobile Robot 6-sendi pada Gazebo 11](Gambar_3_Simulasi_Gazebo_3D.png)

### B. Implementasi Node ROS 2 dan Skrip Peluncuran Terpadu

Seluruh logika ditulis dalam Python (`rclpy`) berformat baris LF dan dikemas ke tujuh modul utama:
1. **`orchard_core.py`:** Perhitungan VRI neraca air tanah, IK/FK 2-DoF, grid *C-space* statis/dinamis (`is_on_detectable_road` + `protect_cell`), A\* dengan *tie-breaking* serta penghitung node Dijkstra, dan penjadwal DP (mendukung *refill* awal $k=0$) / *greedy* bebas pengali buatan.
2. **`astar_nav.py`:** Node navigasi ortogonal berbasis *sim-clock*, filter pantulan `/scan` LiDAR tepi jalan, rem darurat (`RECOVER_BACK`), pencegahan *loop* `[REPLAN FAILED]` (maks 3× percobaan), telemetri jarak aktual tiap segmen, dan publikasi overlay rute (`/path_overlay`).
3. **`dual_arm_ik.py`:** Node penggerak 6 sendi (termasuk *leveling wrist*) dengan timing delta terkoreksi dan sinkronisasi `/joint_states` aktual sebelum menyemprot maupun *stow*.
4. **`dynamic_obstacle_manager.py`:** Memantau zona pemicu robot dan memunculkan peti rintangan (`dyn_obs_1`, `dyn_obs_2`) via layanan `/spawn_entity` pada Gazebo serta penanda RViz2.
5. **`sim_kinematic_bridge.py`:** Jembatan kinematik $50\text{ Hz}$ (6 sendi) untuk pengujian cepat RViz2/*headless*, dilengkapi *raycast* sintetis 2D *slab intersection* ke `/scan` ($10\text{ Hz}$, `121` sinar).
6. **`fsm_logger.py`:** Pengatur state FSM berbasis *sim-clock*, *startup handshake*, integrator katup solenoid, penanganan *auto-exit* bersih tanpa *deadlock*, perekam CSV/JSON, dan generator 4 grafik Matplotlib otomatis.
7. **`path_visualizer.py`:** Memproyeksikan pita jalur *visual-only* tanpa `<collision>` langsung pada Gazebo 11 (hijau solid rute aktif A\*, merah putus-putus rute batal saat *replan*, dan *beacon* biru-cyan titik tujuan) beserta label target RViz2 agar lintasan *real-time* dapat diamati tanpa mengganggu fisika maupun LiDAR.

Keempat skenario dapat dijalankan langsung memakai satu argumen peluncuran:
- Gazebo 11 3D + RViz2 berdampingan: `ros2 launch dual_arm_orchard orchard_gazebo.launch.py scenario:=5row_dynamic rviz:=true show_paths:=true`
- Mode ringan RViz2: `ros2 launch dual_arm_orchard orchard_rviz.launch.py scenario:=5row_selective`

---

## IV. HASIL PENGUJIAN DAN ANALISIS

### A. Perbandingan Kinerja 4 Skenario di Gazebo 11 (`RTF = 1,00×`)

Seluruh empat skenario berhasil dijalankan penuh *end-to-end* pada mesin fisika **Gazebo 11** pada kecepatan waktu nyata (`avg_rtf = 0,997×–0,998×`), keluar bersih (`exit code = 0` dengan `auto_exit:=true`), dan tanpa satu pun tabrakan statis maupun dinamis. Ringkasan kuantitatif dari berkas `summary_metrics.json` masing-masing skenario disajikan pada **Tabel 3**.

**TABEL 3. Perbandingan Kinerja Empat Skenario Pengujian End-to-End Gazebo 11 (`RTF = 1,00×`).**

| Metrik Evaluasi | `3row` (Baseline) | `5row_full` | `5row_selective` | `5row_dynamic` |
| :--- | ---: | ---: | ---: | ---: |
| Dimensi / Koridor / Jalan Vertikal | 18,0×13,6 m / 3 / 2 | 18,0×22,4 m / 5 / 3 | 18,0×22,4 m / 5 / 3 | 18,0×22,4 m / 5 / 3 |
| Pohon Aktif / *Skip* (Total) | 12 / 0 (12) | 20 / 0 (20) | 12 / 8 (20) | 12 / 8 (20) |
| Titik Henti Aktif / Jumlah *Refill* | 9 / 2 | 10 / 4 | 7 / 2 | 7 / 2 |
| Waktu Misi Sim Nyata (detik) | 243,30 | 404,70 | 275,40 | 313,10 |
| Rata-rata Waktu per Pohon (detik) | **20,28** | **20,24** | **22,95** | 26,09* |
| Jarak Tempuh Aktual Trail (m) | 81,96 | 157,26 | 100,46 | 118,65 |
| Static Optimal A\* / *Local Fixed* A\* (m) | 83,34 / 91,84 | 160,29 / 160,29 | 103,02 / 103,02 | 103,02 / 103,02 |
| *Naive Fixed Sweep* (m, tanpa pengali) | 128,20 | 254,60 | 176,20 | 176,20 |
| Hemat Jarak vs *Naive* (%) | 36,07% | 38,23% | **42,98%** | 32,66% |
| Hemat Statis DP vs *Local Fixed* (%) | **9,26%** | 0,00% | 0,00% | 0,00% |
| Node Ekspansi A\* vs Dijkstra (awal) | 1.088 vs 2.161 | 3.233 vs 8.031 | 1.965 vs 5.305 | 1.965 vs 5.305 |
| Pengurangan Node A\* (%) | **49,65%** | **59,74%** | **62,96%** | **62,96%** |
| Waktu Hitung A\* Rata-rata / Maks (ms) | 0,36 / 1,92 | 0,49 / 1,63 | 0,45 / 0,95 | 0,44 / 0,86 |
| Jumlah *Live Replan* / Rata-rata (ms) | 0 / — | 0 / — | 0 / — | **4 / 0,48** |
| Node *Replan* A\* vs Dijkstra | — | — | — | **965 vs 1.955** |
| Proyeksi Kebun 100 m (m / menit) | 512,23 / 25,34 | 982,87 / 42,16 | 627,90 / 28,69 | 741,58 / 32,61 |
| Galat IK Aktual Avg / Maks (cm) | **0,49 / 0,84** | **0,54 / 0,89** | **0,36 / 0,75** | **0,37 / 0,75** |
| Kemiringan *Wrist* Maks ($^\circ$) | **0,00°** | **0,00°** | **0,00°** | **0,00°** |
| Jarak Kering Batang Min (cm) | **34,8** | **36,8** | **36,8** | **36,8** |
| Total Air / Dosis Maks / Galat Maks | 154,08 L / 15,21 L† / 2,91% | 253,80 L / 14,49 L / 3,16% | 150,12 L / 14,49 L / 3,16% | 150,12 L / 14,49 L / 3,16% |
| Tabrakan Fisik (Statis / Dinamis) | **0** | **0** | **0** | **0** |

*\*Catatan: `5row_dynamic` memiliki laju 26,09 s/pohon karena tambahan dua detour panjang menghindari peti mendadak; seluruh skenario statis memenuhi target $\le 24\text{ s/pohon}$.*  
*†Pada `3row`, kebutuhan agronomis tertinggi `T11` adalah $14{,}917\text{ L}$ ($\le 15\text{ L}$); akibat sisa ekor penutupan katup $20\text{ Hz}$ ($+0{,}29\text{ L}$), volume aktual menjadi $15{,}21\text{ L}$ (galat $1{,}96\%$, masih di bawah batas $\pm 5\%$). Pada seluruh skenario 5 koridor, dosis aktual maksimum adalah $14{,}49\text{ L}$.*

Perluasan peta dari tiga ke lima koridor disertai satu *cross-aisle* tengah langsung memperlihatkan manfaat heuristik A\*. Persentase pengurangan node ekspansi terhadap Dijkstra meningkat tajam dari **$49{,}65\%$** pada `3row` menjadi **$59{,}74\%$** pada `5row_full` dan **$62{,}96\%$** pada `5row_selective` karena ruang pencarian bercabang semakin besar. Pada **Gambar 4**, lintasan `5row_selective` memotong melalui *cross-aisle* tengah ($x = 9{,}00\text{ m}$), meliuk menghindari balok `obs_corr2_block` di Koridor 2, sekaligus melewati delapan pohon lembap (`T03, T04, T05, T09, T10, T12, T17, T18`), sehingga memangkas jarak tempuh **$42{,}98\%$** dibanding sapuan tetap ($100{,}46\text{ m}$ vs $176{,}20\text{ m}$) serta memangkas dua siklus *refill* dibanding `5row_full`. Sementara perbandingan *apples-to-apples* pada grid statis menunjukkan penghematan *Global Capacitated DP* terhadap *Local Fixed-Order A\** mencapai **$9{,}26\%$** pada `3row` ($83{,}34\text{ m}$ vs $91{,}84\text{ m}$).

![Gambar 4. Lintasan Global Capacitated A* pada skenario 5row_selective di Gazebo 11 (12/20 pohon kering, 8 skip, 2× refill)](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_selective/fig_1_orchard_astar_trajectory.png)

### B. Validasi Persepsi LiDAR 2D, Rem Darurat, dan Live Replanning A* (`5row_dynamic`)

Skenario `5row_dynamic` dijalankan langsung dengan **Gazebo 11 GUI + RViz2** aktif berdampingan (**Gambar 5**). Kedua peti rintangan mendadak berhasil dideteksi murni lewat topik `/scan`:
1. **`dyn_obs_2` di jalan barat $(1{,}75;\; 5{,}00)\text{ m}$:** Rute pra-replan menuju `STOP_2` (garis merah putus-putus) mengarah tepat ke peti. Sinar LiDAR memicu dua pembaruan A\* ($0{,}28\text{ ms}$ dan $0{,}43\text{ ms}$), lalu robot memilih memutar lewat **Koridor 1 → *cross-aisle* tengah ($x = 9{,}00\text{ m}$) → Koridor 2** (*detour* akhir $15{,}05\text{ m}$, ekspansi $226$ node vs $414$ Dijkstra).
2. **`dyn_obs_1` di Koridor 2 $(7{,}14;\; 6{,}80)\text{ m}$:** Setelah *refill* dan berangkat ke `STOP_3`, LiDAR memindai peti yang menutup jalur tengah Koridor 2. Setelah dua pembaruan A\* ($0{,}28\text{ ms}$ dan $0{,}92\text{ ms}$), robot mundur ke jalan barat, naik ke **Koridor 3**, melintas ke jalan timur ($x = 16{,}25\text{ m}$), lalu turun ke Koridor 2 (*detour* akhir $21{,}49\text{ m}$, ekspansi $437$ node vs $763$ Dijkstra).

![Gambar 5. Bukti visual live replanning A* berbasis LiDAR 2D pada skenario 5row_dynamic di Gazebo 11 (nol tabrakan)](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_dynamic/fig_1_orchard_astar_trajectory.png)

Jejak aktual hitam pada Gambar 5 sama sekali tidak menyentuh kotak magenta `dyn_obs_1` maupun `dyn_obs_2` (nol tabrakan). Total jarak tempuh naik dari $100{,}46\text{ m}$ (`5row_selective`) menjadi **$118{,}65\text{ m}$**, tetapi tetap **$32{,}66\%$ lebih hemat** dibanding sapuan tetap ($176{,}20\text{ m}$). Seluruh empat peristiwa *replan* tuntas rata-rata dalam **$0{,}48\text{ ms}$** (maks $0{,}92\text{ ms}$) dengan total ekspansi $965$ node dibanding $1.955$ node Dijkstra (**hemat $50{,}64\%$** saat *replan*). Pada uji stres tambahan di Gazebo 11, fitur `is_on_detectable_road` berhasil mendeteksi peti tepi jalan (`y ∈ [2,62; 3,06] m`) dengan jarak aman $1{,}72\text{ m}$, dan fitur rem darurat (`RECOVER_BACK`) langsung menghentikan serta memundurkan robot $0{,}40\text{ m}$ saat peti dijatuhkan mendadak tepat di depan hidung robot.

### C. Evaluasi Presisi IK Aktual, Leveling Wrist, dan Dosis VRI

Sinkronisasi umpan balik `/joint_states` dan toleransi henti rapat memangkas galat posisi ujung *nozzle* secara drastis. Pada **Gambar 6** (`5row_dynamic`), seluruh $12$ pohon kering dijangkau dengan galat aktual rata-rata **$0{,}37\text{ cm}$** dan galat maksimal **$0{,}75\text{ cm}$** (seluruh empat skenario $\le 0{,}89\text{ cm}$, lebih baik dari batas target $\le 3{,}0\text{ cm}$), dengan *lag* lengan saat katup mulai menyiram sebesar **$0{,}00\text{--}0{,}01\text{ cm}$**. Sendi pergelangan *leveling* menjaga arah *nozzle* tegak lurus ke bawah ($0{,}00^\circ$ deviasi di seluruh pohon), sementara jarak kering tepi semprotan terhadap batang utama selalu minimal **$36{,}8\text{ cm}$** (`3row`: $34{,}8\text{ cm}$, melebihi ambang aman $30\text{ cm}$).

![Gambar 6. Galat posisi ujung nozzle aktual /joint_states (kiri) dan jarak kering aman ke batang (kanan) pada skenario 5row_dynamic](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_dynamic/fig_3_ik_rootzone_accuracy.png)

Profil dosis VRI dan siklus tangki $60\text{ L}$ ditampilkan pada **Gambar 7**. Pengendali katup solenoid virtual berbasis *sim-clock* menjaga seluruh dosis aktual `5row_dynamic` di bawah garis batas atas $15\text{ L}$ (maks **$14{,}49\text{ L}$**) dengan galat dosis maksimal **$3{,}16\%$** (di bawah batas $\pm 5\%$). Dua kali kunjungan ke *refill station* mencegah tangki kosong selama misi (sisa minimum $\approx 1{,}6\text{ L}$ sebelum pengisian kedua). Adapun waktu operasi rata-rata per pohon pada seluruh skenario statis berada di rentang **$20{,}24\text{--}22{,}95\text{ s/pohon}$** (memenuhi target $\le 24\text{ s/pohon}$), sedangkan pada `5row_dynamic` menjadi **$26{,}09\text{ s/pohon}$** akibat tambahan perjalanan *detour* menghindari dua rintangan mendadak.

![Gambar 7. Perbandingan dosis VRI target vs aktual (kiri) dan profil volume tangki 60 L (kanan) pada 5row_dynamic](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_dynamic/fig_4_vri_water_tank_cycle.png)

Beberapa keterbatasan yang masih dapat dikembangkan pada penelitian berikutnya antara lain: (1) pemetaan ulang saat rintangan muncul masih memanggil ulang A\* dari awal (dapat dihemat memakai **D\* Lite**); (2) kombinasi peta grid A\* dengan graf **Voronoi** dapat menambah alternatif jalur lebih jauh dari tepi koridor; (3) pengendali gerak *differential drive* saat ini berbasis proporsional (P) yang dapat ditingkatkan menjadi **PID** untuk meredam gangguan slip roda pada tanah nyata; dan (4) pengujian langsung pada prototipe fisik beserta sensor LiDAR/kelembapan nyata.

---

## V. KESIMPULAN

Makalah ini telah merancang, mengimplementasikan, dan memvalidasi simulasi fisika penuh **Dual-Arm Mobile Robot** berbasis **ROS 2 Humble** dan **Gazebo 11** (`RTF = 1,00×`) untuk penyiraman presisi kebun jeruk limau pada empat skenario bertahap (`3row`, `5row_full`, `5row_selective`, dan `5row_dynamic`). Perluasan arena menjadi lima koridor dengan satu *cross-aisle* tengah, pemilihan pohon selektif berbasis kelembapan tanah, sensor **LiDAR 2D** (`/scan`) dengan rem darurat dan deteksi tepi jalan, serta *dual-arm* 2-DoF ber-*leveling wrist* tersinkronisasi `/joint_states` terbukti menghasilkan navigasi adaptif dan penyiraman akurat tanpa tabrakan.

Secara kuantitatif, navigasi *Global Capacitated A\** memangkas jarak tempuh sebesar **$32{,}66\%\text{--}42{,}98\%$** dibanding sapuan tetap (*naive fixed sweep*), menurunkan node ekspansi **$49{,}65\%\text{--}62{,}96\%$** dibanding Dijkstra, dan menyelesaikan *live replanning* rata-rata dalam **$0{,}48\text{ ms}$** (maks $0{,}92\text{ ms}$) pada dua rintangan mendadak. Pengendalian *dual-arm* 2-DoF mencapai galat IK aktual maksimal **$0{,}75\text{--}0{,}89\text{ cm}$**, kemiringan *nozzle* **$0{,}00^\circ$**, jarak kering batang minimal **$34{,}8\text{ cm}$**, galat dosis maksimal **$3{,}16\%$**, serta laju kerja statis **$20{,}24\text{--}22{,}95\text{ s/pohon}$**. Pekerjaan lanjutan difokuskan pada algoritma **D\* Lite**, pembanding jalur **Voronoi**, kontroler kecepatan **PID**, serta uji coba lapangan pada prototipe fisik.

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
