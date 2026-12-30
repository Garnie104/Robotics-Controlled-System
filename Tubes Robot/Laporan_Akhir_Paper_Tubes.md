# Perancangan dan Simulasi 3D Dual-Arm Mobile Robot Berbasis ROS 2 untuk Navigasi A* Adaptif dan Penyiraman Presisi pada Perkebunan Jeruk Limau

**Rahmad Hamdi Siregar** (101032330026) · **Maheswara Ariq Athallah** (101032300050) · **Daffa Hermansyah** (101032330090)  
**Muhammad Al Qarnie** (101032330043) · **Farrel Erza Farrandi** (101032330169)  
Program Studi S1 Teknik Komputer, Fakultas Teknik Elektro, Universitas Telkom, Bandung, Indonesia  
Mata Kuliah: *Robotics and Intelligent System* (CEH4C3)

---

*Abstrak—***Distribusi air pada kebun buah berjalur lurus panjang sulit merata. Penyiraman manual lambat dan tidak konsisten, sedangkan pipa atau *sprinkler* panjang mengalami penurunan tekanan air dari pangkal ke ujung jalur serta membasahi area di luar perakaran. Makalah ini merancang dan menguji simulasi fisika penuh Dual-Arm Mobile Robot berbasis ROS 2 Humble, Gazebo 11 (RTF = 1,00×), RViz2, dan Python untuk navigasi jalur terpendek dan penyiraman presisi kebun jeruk limau. Robot menggabungkan *differential drive*, algoritma Global Capacitated A\*, sensor LiDAR 2D (`/scan`) dengan rem darurat dan *live replanning*, proyeksi pita jalur *visual-only* di Gazebo 11, serta dua lengan planar 2-DoF ber-*leveling wrist* berbasis *Inverse Kinematics* yang tersinkron `/joint_states` aktual ke zona akar (radius $0{,}5\text{--}0{,}8\text{ m}$, tinggi pohon $0{,}8\text{--}1{,}2\text{ m}$) tanpa mengenai batang. Uji *end-to-end* di Gazebo 11 dijalankan pada empat skenario: `3row` ($18{,}0 \times 13{,}6\text{ m}$, 12 pohon), serta `5row_full`, `5row_selective`, dan `5row_dynamic` ($18{,}0 \times 22{,}4\text{ m}$, 20 pohon, satu *cross-aisle* tengah) dengan total 56 observasi pohon. Jarak tempuh turun $32{,}66\%\text{--}42{,}98\%$ dibanding *naive fixed sweep*, node ekspansi A\* turun $49{,}65\%\text{--}62{,}96\%$ dibanding Dijkstra, waktu hitung A\* maks $1{,}92\text{ ms}$, waktu *replan* rata-rata $0{,}48\text{ ms}$ (965 vs 1.955 node Dijkstra) tanpa tabrakan, galat *nozzle* aktual maks $0{,}89\text{ cm}$ (*wrist tilt* $0{,}00^\circ$), *manipulability* hingga $0{,}2020$, galat dosis maks $3{,}16\%$, jarak kering batang min $34{,}8\text{ cm}$, laju statis $20{,}24\text{--}22{,}95\text{ s/pohon}$, dan 13/13 uji unit lulus.**

*Kata Kunci—***Dual-Arm Mobile Robot, ROS 2, Gazebo 11, A\*, LiDAR 2D, *Live Replanning*, *Inverse Kinematics* 2-DoF, Penyiraman Presisi.**

---

## I. PENDAHULUAN

Kebun buah berjalur lurus panjang seperti jeruk limau menghadapi masalah keseragaman irigasi. Penyiraman manual memakan waktu dan sulit menjaga volume air tiap pohon tetap sama. Di sisi lain, instalasi pipa atau *sprinkler* panjang mengalami penurunan tekanan air dari pangkal ke ujung sehingga ujung baris mendapat air lebih sedikit. Metode itu juga membasahi area di luar zona akar, melembapkan pangkal batang, dan selang panjang yang melintang menghambat akses perawatan [7]. Tiap pohon jeruk limau membutuhkan sekitar $10\text{--}15\text{ L}$ air tepat di area akar (radius $0{,}5\text{--}0{,}8\text{ m}$) tanpa membasahi batang utama.

Robot pertanian dapat menyiram atau menyemprot secara selektif dengan takaran lebih terkendali dibanding metode seragam [4]–[6], [10]. Pada lorong tanaman yang rapi, *mobile robot* beroda dengan konfigurasi *dual-arm* mendukung kerja *goal-coordinated*: lengan kiri dan kanan menyiram dua baris pohon sekaligus tanpa perlu memutar sasis [11]. Robot juga membawa tangki sendiri sehingga koridor bebas selang panjang [7].

Kami merancang simulasi Dual-Arm Mobile Robot di ROS 2 Humble, Gazebo 11, dan Python [1], [9]. Simulasi didahulukan karena lebih dari separuh studi kendali robot bergerak pertanian diuji di simulator sebelum turun ke perangkat keras [8]. Supaya kerja algoritma A\* tidak terkesan sekadar lurus di lorong sempit, pengujian *end-to-end* di Gazebo 11 (`RTF = 1,00×`) mencakup empat skenario: `3row` (*baseline*, 3 koridor, 12 pohon), `5row_full` (5 koridor + *cross-aisle* tengah, 20 pohon kering), `5row_selective` (12 pohon kering, 8 lembap dilewati), dan `5row_dynamic` (ditambah dua peti dinamis yang dideteksi murni lewat `/scan` untuk rem darurat dan *live replanning*). Kinerja pencarian rute juga dibandingkan langsung dengan Dijkstra dari jumlah node ekspansi.

Bagian II menjelaskan arsitektur ROS 2, rumus navigasi A\*, IK 2-DoF, dan dosis VRI. Bagian III memaparkan implementasi URDF 6-sendi, arena Gazebo 11, dan tujuh modul Python. Bagian IV membahas hasil uji empat skenario, telemetri per segmen `5row_dynamic`, statistik kinematika untuk 56 observasi pohon, dosis VRI, kepatuhan target, dan keterbatasan. Bagian V merangkum kesimpulan.

---

## II. ARSITEKTUR SISTEM DAN METODOLOGI

### A. Gambaran Umum Sistem dan Lingkungan ROS 2

Sistem terdiri atas empat blok utama (**Gambar 1**): masukan peta dan sensor, navigasi *mobile base*, kontrol *dual-arm*, serta eksekusi FSM dan *logging*.

![Gambar 1. Diagram blok arsitektur sistem Dual-Arm Mobile Robot berbasis ROS 2.](Gambar_1_Arsitektur_Sistem.png)

Lingkungan simulasi terbagi dua. Pertama, arena 3D Gazebo 11/RViz2 dan model URDF memuat robot 6-sendi dengan LiDAR 2D, dinding keliling 4 sisi, koridor tanaman, jalur penghubung barat/timur/*cross-aisle*, rintangan statis, peti dinamis, pita jalur *visual-only*, dan *refill station*. Kedua, peta *C-space* 2D ($0{,}25\text{ m/sel}$) menyimpan koordinat pohon, kelembapan tanah, tinggi tajuk ($0{,}8\text{--}1{,}2\text{ m}$), rintangan statis, dan titik *refill* [1], [2]. Ketika rintangan baru muncul di jalan, peta lokal diperbarui langsung dari `/scan` tanpa membaca data *ground truth*. Pembagian fungsi node tercantum pada **Tabel I**.

**TABEL I. BAGIAN SISTEM DAN FUNGSI NODE ROS 2.**

| Bagian Sistem | Fungsi Utama pada Simulasi ROS 2 |
| :--- | :--- |
| Arena 3D & Peta 2D | URDF 6-sendi (`lidar_link`, *leveling wrist*), arena 3/5 koridor berdinding, *known map* 2D. |
| Manajemen Rintangan | Memunculkan peti dinamis via `/spawn_entity` ke Gazebo dan penanda RViz2 saat dipicu. |
| Navigasi A\* & LiDAR | Menghitung rute A\*, membaca `/scan`, rem darurat (`RECOVER_BACK`), *live replanning*. |
| Visualisasi Rute | Pita jalur aktif hijau, batal merah, *beacon* target di Gazebo (tanpa kolisi) dan RViz2. |
| Node Dual-Arm 2-DoF | IK bahu-siku dan *leveling wrist*; menunggu `/joint_states` aktual sebelum menyiram. |
| Node Dosis & Logger | FSM *sim-clock*, katup solenoid 20 Hz, *startup handshake*, ekspor CSV/JSON/PNG. |

### B. Navigasi Mobile Base, Global Capacitated A*, dan Replanning

Robot memakai penggerak *differential drive* dengan dua roda utama dan *caster* penyeimbang [1]. Pengendali lintasan menjalankan fase `ROTATE_TO_WP → DRIVE_STRAIGHT → ALIGN_GOAL_YAW` dengan toleransi henti posisi $< 1{,}5\text{ cm}$ (atau $< 3{,}5\text{ cm}$ searah lintasan) dan sudut $< 0{,}012\text{ rad}$ ($0{,}69^\circ$) agar penempatan lengan konsisten.

Rute statis dihitung memakai *Metric Path Planning* [1], [2] pada grid ortogonal 4-arah dengan inflasi *C-space* $0{,}30\text{ m}$. Biaya tiap node $n = (c, r)$ mengikuti Persamaan (1) dengan heuristik Manhattan $h(n)$ menuju $n_g$ dan *tie-breaking* ke nilai $g(n)$ terbesar supaya gerak lurus diprioritaskan:

$$f(n) = g(n) + h(n), \quad h(n) = |c_n - c_g| + |r_n - r_g| \tag{1}$$

Efisiensi A\* diukur dari pengurangan node ekspansi dibanding Dijkstra ($h(n) = 0$). Untuk penjadwalan multi-pohon dan isi ulang tangki $60\text{ L}$ [7], Global Capacitated A\* memakai *Dynamic Programming* (DP) eksak saat jumlah titik henti $n \le 12$ (termasuk *refill* awal pada $k = 0$) dan beralih ke *greedy nearest-neighbor* bila $n > 12$. Pada mode selektif, pohon berkelembapan tanah awal $\ge 32{,}0\%$ diberi dosis $0\text{ L}$ lalu dilewati (`SKIP`).

Untuk rintangan dinamis, node navigasi hanya berlangganan `/scan` dari LiDAR 2D. Sinar pada rentang $0{,}22\text{--}3{,}10\text{ m}$ dan $|\theta| \le 1{,}35\text{ rad}$ (di luar sasis depan $0{,}46\text{ m}$) disaring oleh `is_on_detectable_road` (jarak $\ge 0{,}14\text{ m}$ dari seluruh objek statis) agar peti di tepi jalan terdeteksi tanpa memicu *false positive* dinding. Pantulan dekat ($< 0{,}85\text{ m}$) langsung ditandai pada 1 deteksi, sementara jarak jauh memakai filter 3 deteksi dengan inflasi $0{,}52\text{ m}$ dan proteksi sel robot (`protect_cell`). Bila jarak depan $< 0{,}65\text{ m}$, robot melakukan rem darurat lalu mundur `RECOVER_BACK` sejauh $0{,}40\text{ m}$ sebelum menghitung ulang rute A\*.

### C. Kontrol Dual-Arm Manipulator (2-DoF IK + Leveling Wrist)

Sisi kiri dan kanan sasis dilengkapi sepasang lengan planar 2-DoF ($L_1 = L_2 = 0{,}45\text{ m}$, jangkauan $0{,}90\text{ m}$) serta sendi pergelangan *leveling* (`left/right_nozzle_joint`) [3], [12]. Target zona akar $(r, \Delta z)$ dengan $d = \sqrt{r^2 + \Delta z^2}$ untuk tinggi tajuk $0{,}8\text{--}1{,}2\text{ m}$ dipetakan ke sudut bahu $\theta_1$, siku $\theta_2$ (*elbow-up*), dan pergelangan $\theta_w$ lewat Persamaan (2)–(3) [1]:

$$\theta_2 = -\arccos\!\left(\frac{d^2 - L_1^2 - L_2^2}{2 L_1 L_2}\right) \tag{2}$$

$$\theta_1 = \operatorname{atan2}(\Delta z, r) - \operatorname{atan2}(L_2 \sin\theta_2,\, L_1 + L_2 \cos\theta_2) \tag{3a}$$

$$\theta_w = \operatorname{wrap}(-\theta_1 - \theta_2) \tag{3b}$$

Pengaturan $\theta_w$ menjaga ujung *nozzle* tegak lurus ke bawah ($-Z$, kemiringan $0^\circ$). Indeks *manipulability* planar dihitung dengan $w = L_1 L_2 |\sin\theta_2|$ (puncak teoretis $w_{\max} = 0{,}2025$ pada $\theta_2 = \pm 90^\circ$). Node `dual_arm_ik.py` mengirim trajektori delta $4 \times 0{,}20\text{ s} = 0{,}80\text{ s}$ lalu menunggu `/joint_states` aktual menetap ($\le 0{,}020\text{ rad}$) sebelum menyiram (`SPRAYING`) dan menghitung galat posisi *nozzle*. Saat berpindah, kedua lengan dilipat *non-crossing stow* ($\theta_1 = 1{,}50\text{ rad}$, $\theta_2 = 2{,}78\text{ rad}$; celah $18{,}65\text{ cm}$, $5\text{ cm}$ di atas tangki).

### D. Alur Kerja FSM, Model Dosis VRI, dan Skenario Uji

Urutan misi diatur oleh *Finite State Machine* (FSM) berbasis `/clock` ROS 2 (**Gambar 2**) [1]. Sebelum mulai, FSM memastikan `/odom`, `astar_nav`, dan `dual_arm_ik` siap lewat *startup handshake*. Kebutuhan air tiap pohon dihitung dari neraca air tanah (*Variable-Rate Irrigation*/VRI) pada Persamaan (4)–(5):

$$A_{\text{root}} = 2\pi R_{\text{root}} w_r \tag{4a}$$

$$d_{\text{def}} = \max\!\left(0,\; \frac{\theta_{\text{tgt}} - \theta_{\text{curr}}}{100}\, Z_r \cdot 1000\right) \tag{4b}$$

$$V_{\text{req}} = \frac{A_{\text{root}} \cdot d_{\text{def}}}{\eta} \tag{5}$$

dengan $R_{\text{root}} = 0{,}52\text{--}0{,}78\text{ m}$, $w_r = 0{,}35\text{ m}$, $Z_r = 0{,}25\text{ m}$, $\theta_{\text{tgt}} = 32{,}0\%$, dan $\eta = 0{,}90$. Sebelum menuju *stop* berikut, FSM memeriksa sisa air plus margin $+0{,}35\text{ L}$; bila kurang, robot diarahkan ke *refill station* ($60\text{ L}$). Katup solenoid virtual diintegrasikan pada $20\text{ Hz}$ (*ramp-up* $0{,}08\text{ s}$, *shutoff lag* $0{,}05\text{ s}$).

![Gambar 2. Diagram alir operasional (FSM) Dual-Arm Mobile Robot.](Gambar_2_Flowchart_Sistem.png)

Empat skenario uji dijalankan *end-to-end* di Gazebo 11:
1. `3row`: 3 koridor, 2 jalan vertikal, 12 pohon kering, 4 rintangan statis.
2. `5row_full`: 5 koridor, 3 jalan vertikal (*cross-aisle* $x = 9{,}00\text{ m}$), 20 pohon kering, 6 rintangan statis.
3. `5row_selective`: arena 5 koridor dengan 12 pohon kering (`TARGET`) dan 8 lembap (`SKIP`: `T03, T04, T05, T09, T10, T12, T17, T18`).
4. `5row_dynamic`: sama dengan `5row_selective`, ditambah peti `dyn_obs_2` dan `dyn_obs_1` yang dideteksi via `/scan`.

Target evaluasi tercantum pada **Tabel II**.

**TABEL II. PARAMETER DAN TARGET KEBERHASILAN UJI SIMULASI.**

| Parameter Uji | Target Keberhasilan |
| :--- | :--- |
| Efisiensi & Adaptivitas A\* | Rute terpendek bebas tabrakan, hemat vs *naive sweep*, lolos *detour*. |
| Waktu Hitung A\* | Komputasi rute per segmen $< 50\text{ ms}$. |
| Ketepatan Lengan & Batang | Galat *nozzle* aktual (`/joint_states`) $\le 3\text{ cm}$; jarak kering batang $\ge 30\text{ cm}$. |
| Takaran Air & Laju Kerja | Galat dosis $\le \pm 5\%$; laju statis $\le 24\text{ s/pohon}$. |

---

## III. IMPLEMENTASI SIMULASI ROS 2 DAN GAZEBO

### A. Model URDF 6-Sendi, LiDAR 2D, dan Arena 3D

Paket `dual_arm_orchard` berjalan pada ROS 2 Humble (Ubuntu 22.04 WSL2) dengan Gazebo 11 (`real_time_update_rate = 500`, `max_step_size = 0,002 s`, `RTF = 1,00×`) dan RViz2 (`use_sim_time: True`) [9]. Berkas `dual_arm_robot.urdf` memodelkan sasis $0{,}72 \times 0{,}50\text{ m}$ (jarak roda $0{,}54\text{ m}$, diameter $0{,}22\text{ m}$), tangki $60\text{ L}$, dua lengan 2-DoF dengan *leveling wrist* (`left/right_nozzle_joint`, 6 sendi terpantau), serta `lidar_link` di bagian depan (`xyz = [0,34; 0; 0,17] m`) memakai `libgazebo_ros_ray_sensor.so` (121 sinar, $\pm 120^\circ$, $0{,}22\text{--}4{,}50\text{ m}$, $10\text{ Hz}$ ke `/scan`). Penggerak roda dan lengan memakai plugin `gazebo_ros_diff_drive` dan `gazebo_ros_joint_pose_trajectory`.

Dua arena berdinding keliling 4 sisi disiapkan: `orchard_3corridors.world` ($18{,}0 \times 13{,}6\text{ m}$, 3 koridor $1{,}26\text{ m}$, jalan vertikal $x = 1{,}75$ dan $16{,}25\text{ m}$, 12 pohon, 4 rintangan statis, *refill* di $[1{,}75;\; 4{,}60]\text{ m}$) serta `orchard_5corridors.world` ($18{,}0 \times 22{,}4\text{ m}$, 5 koridor di $y = 2{,}4; 6{,}8; 11{,}2; 15{,}6; 20{,}0\text{ m}$, 3 jalan vertikal termasuk *cross-aisle* $x = 9{,}00\text{ m}$, 20 pohon berlabel `Label_T01_5ROW..T20_5ROW`, 6 rintangan statis, *refill* di $[1{,}75;\; 9{,}00]\text{ m}$, **Gambar 3**).

![Gambar 3. Arena 3D lima koridor (orchard_5corridors.world), 4 dinding keliling, peti dinamis, refill station, dan robot 6-sendi di Gazebo 11.](Gambar_3_Simulasi_Gazebo_3D.png)

### B. Modul Node ROS 2, Uji Unit, dan Peluncuran

Kode Python (`rclpy`, format baris LF) terbagi ke tujuh modul: (1) `orchard_core.py` (VRI, IK/FK 2-DoF, *C-space*, A\* *tie-breaking*, Dijkstra, DP/*greedy*); (2) `astar_nav.py` (*sim-clock*, filter `/scan` tepi jalan, `RECOVER_BACK`, batas $3\times$ gagal *replan*, `/path_overlay`); (3) `dual_arm_ik.py` (6 sendi *leveling wrist*, delta terkoreksi, sinkron `/joint_states`); (4) `dynamic_obstacle_manager.py` (peti `/spawn_entity` Gazebo dan penanda RViz2); (5) `sim_kinematic_bridge.py` (kinematik $50\text{ Hz}$ dan *raycast* `/scan` $10\text{ Hz}$); (6) `fsm_logger.py` (FSM, *handshake*, katup $20\text{ Hz}$, *auto-exit* bersih, CSV/JSON/grafik); dan (7) `path_visualizer.py` (pita jalur *visual-only* di Gazebo dengan nama model bergantian—hijau aktif, merah batal saat *replan*, *beacon* tujuan—serta label RViz2).

Logika inti dan aset diverifikasi lewat `test/test_orchard_core.py` berisi 13 tes `unittest` (batas dosis VRI, *round-trip* IK/FK, *leveling wrist*, *non-crossing stow*, *trunk clearance*, A\* vs Dijkstra, grid tertutup penuh, *edge-case* DP, URDF `revolute`, `RTF = 500`, 4 dinding, 20 tekstur label 5 koridor). Perintah peluncuran: `ros2 launch dual_arm_orchard orchard_gazebo.launch.py scenario:=5row_dynamic rviz:=true show_paths:=true` (atau `orchard_rviz.launch.py` untuk mode kinematik ringan).

---

## IV. HASIL PENGUJIAN DAN ANALISIS

### A. Perbandingan Empat Skenario di Gazebo 11

Keempat skenario tuntas *end-to-end* di Gazebo 11 (`avg_rtf = 0,997×–0,998×`, *exit code* 0 saat `auto_exit:=true`) tanpa tabrakan statis maupun dinamis (**Tabel III**).

**TABEL III. PERBANDINGAN KINERJA EMPAT SKENARIO END-TO-END GAZEBO 11 (RTF = 1,00×).**

| Metrik Evaluasi | `3row` | `5row_full` | `5row_selective` | `5row_dynamic` |
| :--- | ---: | ---: | ---: | ---: |
| Dimensi / Koridor / Jalan Vertikal | 18,0×13,6 m / 3 / 2 | 18,0×22,4 m / 5 / 3 | 18,0×22,4 m / 5 / 3 | 18,0×22,4 m / 5 / 3 |
| Pohon Aktif / Skip (Total) | 12 / 0 (12) | 20 / 0 (20) | 12 / 8 (20) | 12 / 8 (20) |
| Titik Henti / *Refill* | 9 / 2 | 10 / 4 | 7 / 2 | 7 / 2 |
| Waktu Misi Sim (s) | 243,30 | 404,70 | 275,40 | 313,10 |
| Laju Operasi (s/pohon) | **20,28** | **20,24** | **22,95** | 26,09* |
| Jarak Aktual Trail (m) | 81,96 | 157,26 | 100,46 | 118,65 |
| Static Optimal / Local Fixed A\* (m) | 83,34 / 91,84 | 160,29 / 160,29 | 103,02 / 103,02 | 103,02 / 103,02 |
| *Naive Fixed Sweep* (m) | 128,20 | 254,60 | 176,20 | 176,20 |
| Hemat vs *Naive* (%) | 36,07% | 38,23% | **42,98%** | 32,66% |
| Hemat DP vs Local Fixed (%) | **9,26%** | 0,00% | 0,00% | 0,00% |
| Node A\* vs Dijkstra (awal) | 1.088 vs 2.161 | 3.233 vs 8.031 | 1.965 vs 5.305 | 1.965 vs 5.305 |
| Pengurangan Node A\* (%) | **49,65%** | **59,74%** | **62,96%** | **62,96%** |
| Waktu A\* Avg / Maks (ms) | 0,36 / 1,92 | 0,49 / 1,63 | 0,45 / 0,95 | 0,44 / 0,86 |
| *Live Replan* / Avg (ms) | 0 / — | 0 / — | 0 / — | **4 / 0,48** |
| Node *Replan* A\* vs Dijkstra | — | — | — | **965 vs 1.955** |
| Proyeksi Kebun 100 m (m / mnt) | 512,23 / 25,34 | 982,87 / 42,16 | 627,90 / 28,69 | 741,58 / 32,61 |
| Galat IK Aktual Avg / Maks (cm) | **0,49 / 0,84** | **0,54 / 0,89** | **0,36 / 0,75** | **0,37 / 0,75** |
| *Wrist Tilt* Maks (°) | **0,00°** | **0,00°** | **0,00°** | **0,00°** |
| Jarak Kering Batang Min (cm) | **34,8** | **36,8** | **36,8** | **36,8** |
| Total Air / Maks / Galat Maks | 154,08 L / 15,21 L† / 2,91% | 253,80 L / 14,49 L / 3,16% | 150,12 L / 14,49 L / 3,16% | 150,12 L / 14,49 L / 3,16% |
| Tabrakan (Statis / Dinamis) | **0** | **0** | **0** | **0** |

*\*Laju `5row_dynamic` 26,09 s/pohon karena dua detour menghindari peti dinamis; skenario statis memenuhi $\le 24\text{ s/pohon}$.*  
*†Pada `3row`, target tertinggi `T11` adalah $14{,}917\text{ L}$; sisa ekor katup $20\text{ Hz}$ ($+0{,}29\text{ L}$) membuat volume aktual $15{,}21\text{ L}$ (galat $1{,}96\%$, di bawah $\pm 5\%$). Skenario 5 koridor seluruhnya $\le 14{,}49\text{ L}$.*

![Gambar 4. Lintasan Global Capacitated A* skenario 3row (12/12 pohon, 2× refill, hemat 9,26% vs Local Fixed).](ros2_ws/src/dual_arm_orchard/results/scenarios/3row/fig_1_orchard_astar_trajectory.png)

![Gambar 5. Lintasan Global Capacitated A* skenario 5row_full (20/20 pohon, cross-aisle tengah, 4× refill).](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_full/fig_1_orchard_astar_trajectory.png)

![Gambar 6. Lintasan skenario 5row_selective di Gazebo 11 (12/20 pohon kering, 8 skip, 2× refill).](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_selective/fig_1_orchard_astar_trajectory.png)

Heuristik A\* makin terasa di peta bercabang: pengurangan node terhadap Dijkstra naik dari $49{,}65\%$ (`3row`) menjadi $59{,}74\%$ (`5row_full`) dan $62{,}96\%$ (`5row_selective`). Dari **Gambar 4** dan **Gambar 5**, *cross-aisle* tengah ($x = 9{,}00\text{ m}$) dipakai langsung untuk memotong antar-koridor dan melayani empat siklus *refill*. Pada `5row_selective` (**Gambar 6**), melewati delapan pohon lembap (`T03, T04, T05, T09, T10, T12, T17, T18`) sambil menghindari `obs_corr2_block` memangkas jarak $36{,}12\%$ dari `5row_full` ($157{,}26\text{ m} \rightarrow 100{,}46\text{ m}$), mengurangi *refill* dari $4\times$ ke $2\times$, dan menghemat $42{,}98\%$ dibanding *naive fixed sweep*. Di sisi penjadwalan, DP menghemat $9{,}26\%$ dibanding *Local Fixed* pada `3row` ($83{,}34\text{ m}$ vs $91{,}84\text{ m}$) karena parit kiri-kanan tidak simetris; pada arena 5 koridor simetris, keduanya menghasilkan panjang sama.

### B. Telemetri Per Segmen, LiDAR 2D, dan Live Replanning

Skenario `5row_dynamic` menguji adaptivitas robot terhadap dua peti mendadak yang hanya dibaca lewat `/scan` (**Gambar 7**). Pada segmen `L2`, `dyn_obs_2` di jalan barat $(1{,}75;\; 5{,}00)\text{ m}$ memicu dua *replan* ($0{,}28$ dan $0{,}43\text{ ms}$; total $+0{,}708\text{ ms}$) sehingga robot memutar lewat Koridor 1 → *cross-aisle* ($x = 9{,}00\text{ m}$) → Koridor 2 (*detour* akhir $15{,}05\text{ m}$; 226 vs 414 node Dijkstra). Pada `L4`, `dyn_obs_1` di Koridor 2 $(7{,}14;\; 6{,}80)\text{ m}$ memicu dua *replan* ($0{,}28$ dan $0{,}92\text{ ms}$; total $+1{,}201\text{ ms}$) sehingga robot mundur ke jalan barat, naik ke Koridor 3, menyeberang ke timur ($x = 16{,}25\text{ m}$), lalu turun ke Koridor 2 (*detour* akhir $21{,}49\text{ m}$; 437 vs 763 node Dijkstra).

![Gambar 7. Bukti live replanning A* berbasis LiDAR 2D pada skenario 5row_dynamic di Gazebo 11 (nol tabrakan).](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_dynamic/fig_1_orchard_astar_trajectory.png)

**TABEL IV. TELEMETRI NAVIGASI PER SEGMEN `5row_dynamic` (GAZEBO 11, RTF = 1,00×).**

| Seg. | Tipe & Tujuan | Rencana (m) | Aktual (m) | A\* Awal (ms) | Replan (ms) | Total (ms) | Node Awal | Waktu (s) | Status |
| :---: | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :---: |
| L1 | `TREE` → `STOP_1` | 3,51 | 3,49 | 0,069 | — | 0,069 | 25 | 8,9 | `ARRIVED` |
| L2 | `TREE` → `STOP_2` | 11,26 | **18,16** | 0,487 | **+0,708 (2×)** | **1,195** | 232 | 38,0 | `REPLANNED` |
| L3 | `REFILL` → `REFILL_STATION` | 5,58 | 5,48 | 0,217 | — | 0,217 | 57 | 16,0 | `ARRIVED` |
| L4 | `TREE` → `STOP_3` | 13,54 | **24,54** | 0,404 | **+1,201 (2×)** | **1,605** | 224 | 63,1 | `REPLANNED` |
| L5 | `TREE` → `STOP_4` | 11,03 | 10,86 | 0,290 | — | 0,290 | 155 | 24,0 | `ARRIVED` |
| L6 | `TREE` → `STOP_5` | 12,03 | 11,85 | 0,466 | — | 0,466 | 239 | 24,7 | `ARRIVED` |
| L7 | `REFILL` → `REFILL_STATION` | 17,27 | 17,02 | 0,863 | — | 0,863 | 398 | 35,5 | `ARRIVED` |
| L8 | `TREE` → `STOP_6` | 17,52 | 17,26 | 0,568 | — | 0,568 | 315 | 35,5 | `ARRIVED` |
| L9 | `TREE` → `STOP_7` | 11,29 | 11,01 | 0,553 | — | 0,553 | 258 | 26,8 | `ARRIVED` |

![Gambar 8. Perbandingan total lintasan (kiri) dan waktu komputasi A* per segmen termasuk akumulasi replan (kanan) pada 5row_dynamic.](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_dynamic/fig_2_routing_benchmark.png)

Pada **Tabel IV** dan **Gambar 8**, selisih jarak rencana vs aktual di tujuh segmen bebas rintangan baru (`L1, L3, L5–L9`) selalu $< 0{,}27\text{ m}$. Pada `L2` dan `L4`, jarak bertambah $+6{,}90\text{ m}$ dan $+11{,}00\text{ m}$ untuk *detour*. Total waktu komputasi tertinggi hanya $1{,}605\text{ ms}$ pada `L4` (31× di bawah batas $50\text{ ms}$), dan node ekspansi *replan* turun $50{,}64\%$ dibanding Dijkstra ($965$ vs $1.955$). Pada uji stres Gazebo 11, `is_on_detectable_road` menangkap peti tepi jalan ($y \in [2{,}62;\; 3{,}06]\text{ m}$) dari jarak $1{,}72\text{ m}$, rem darurat `RECOVER_BACK` memundurkan robot $0{,}40\text{ m}$ saat peti jatuh tepat di depan sasis, dan `path_visualizer.py` menukar pita hijau aktif serta menampilkan pita merah batal tanpa mengganggu `/scan`.

### C. Presisi IK Aktual, Manipulability, dan Variasi Tinggi Pohon

Sinkronisasi `/joint_states` dan *leveling wrist* menjaga galat *nozzle* `5row_dynamic` di rata-rata $0{,}37\text{ cm}$ dan maks $0{,}75\text{ cm}$ (**Gambar 9**), dengan *lag* lengan saat katup membuka $0{,}00\text{--}0{,}01\text{ cm}$. **Tabel V** merangkum seluruh 56 observasi pohon dari empat skenario Gazebo 11 (`3row`: 12, `5row_full`: 20, `5row_selective`: 12, `5row_dynamic`: 12).

![Gambar 9. Galat posisi nozzle aktual /joint_states (kiri) dan jarak kering aman ke batang (kanan) pada 5row_dynamic.](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_dynamic/fig_3_ik_rootzone_accuracy.png)

**TABEL V. STATISTIK AGREGAT KINEMATIKA, MANIPULABILITY, DAN DOSIS PER TINGGI POHON (n = 56, GAZEBO 11).**

| Tinggi | n | Rentang $\theta_1$ (°) | Rentang $\theta_2$ (°) | $w$ Avg (Min) | IK Avg/Maks (cm) | *Wrist Tilt* | *Clearance* Min/Avg (cm) | Dosis Aktual (L) | Galat Dosis Avg/Maks |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 0,8 m | 21 | $-1{,}57\text{ s/d }+0{,}90$ | $-65{,}66\text{ s/d }-57{,}91$ | 0,1792 (0,1716) | 0,37 / 0,87 | **0,00°** | 34,8 / 36,8 | 10,17–11,97 | 1,86% / 3,16% |
| 1,0 m | 19 | $+9{,}28\text{ s/d }+10{,}62$ | $-90{,}45\text{ s/d }-83{,}28$ | **0,2020 (0,2011)** | 0,58 / 0,89 | **0,00°** | 43,5 / 45,6 | 11,97–13,77 | 1,66% / 2,71% |
| 1,2 m | 16 | $+16{,}68\text{ s/d }+16{,}79$ | $-108{,}35\text{ s/d }-103{,}23$ | 0,1950 (0,1922) | 0,42 / 0,69 | **0,00°** | 52,1 / 54,1 | 14,13–15,21 | 0,96% / 1,96% |

Seluruh 56 sampel jauh dari singularitas ($w \ge 0{,}1716$). Nilai $w$ tertinggi dicapai di $H = 1{,}0\text{ m}$ ($0{,}2020$, dekat puncak teoretis $0{,}2025$ karena $\theta_2 \approx -90^\circ$). Kemiringan *wrist* tetap $0{,}00^\circ$ di ketiga tinggi tajuk, sementara jarak kering batang naik dari rata-rata $36{,}8\text{ cm}$ ($0{,}8\text{ m}$) menjadi $45{,}6\text{ cm}$ ($1{,}0\text{ m}$) dan $54{,}1\text{ cm}$ ($1{,}2\text{ m}$), seluruhnya di atas batas $30\text{ cm}$.

### D. Dosis VRI, Siklus Tangki, dan Kepatuhan Target

Pada `5row_dynamic` (**Gambar 10**), dosis aktual seluruhnya di bawah $15\text{ L}$ (maks $14{,}49\text{ L}$) dengan galat maks $3{,}16\%$. Rata-rata galat dosis lebih kecil pada pohon bervolume besar ($0{,}96\%$ di $1{,}2\text{ m}$ vs $1{,}86\%$ di $0{,}8\text{ m}$) karena sisa ekor penutupan katup $20\text{ Hz}$ relatif konstan. Dua siklus *refill* menjaga tangki tetap terisi (sisa minimum $\approx 1{,}6\text{ L}$). Ringkasan kepatuhan target dan uji unit ada pada **Tabel VI**.

![Gambar 10. Perbandingan dosis VRI target vs aktual (kiri) dan profil volume tangki 60 L (kanan) pada 5row_dynamic.](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_dynamic/fig_4_vri_water_tank_cycle.png)

**TABEL VI. RINGKASAN KEPATUHAN TARGET DAN UJI UNIT OTOMATIS.**

| Kriteria Uji | Capaian Aktual (Gazebo 11) | Status |
| :--- | :--- | :---: |
| Hemat vs *Naive Sweep* | 32,66%–42,98% (0 tabrakan) | OK |
| *Live Replanning* (`/scan`) | 4/4 sukses (`L2`: 18,16 m; `L4`: 24,54 m) | OK |
| Waktu A\* & *Replan* ($< 50\text{ ms}$) | Maks 1,92 ms (*replan* avg 0,48 ms) | OK |
| Galat *Nozzle* Aktual ($\le 3\text{ cm}$) | Avg 0,36–0,54 cm; maks 0,89 cm | OK |
| Kemiringan *Wrist* ($0^\circ$) | 0,00° pada seluruh 56 observasi | OK |
| Jarak Kering Batang ($\ge 30\text{ cm}$) | Min 34,8 cm (`5row`: 36,8 cm) | OK |
| Galat Dosis Air ($\le \pm 5\%$) | Maks 3,16% (`5row` $\le 14{,}49\text{ L}$; `3row` $15{,}21\text{ L}$†) | OK |
| Laju Kerja Statis ($\le 24\text{ s}$) | 20,24–22,95 s/pohon (`dynamic`: 26,09 s\*) | OK |
| Uji Unit & Integritas Aset | 13/13 lulus (`test_orchard_core.py`) | OK |

### E. Keterbatasan dan Pengembangan Lanjutan

Empat aspek masih dapat disempurnakan: (1) pemanggilan ulang A\* dari awal saat *replan* bisa diganti D\* Lite untuk menghemat komputasi di peta besar; (2) kombinasi A\* dengan graf Voronoi memberi jarak aman koridor lebih lega; (3) kontroler *differential drive* proporsional dapat ditingkatkan ke PID guna meredam slip tanah nyata; dan (4) frekuensi kendali katup di atas $20\text{ Hz}$ untuk menekan ekor dosis $+0{,}29\text{ L}$ pada `T11`, diikuti uji prototipe fisik.

---

## V. KESIMPULAN

Simulasi fisika penuh Dual-Arm Mobile Robot di ROS 2 Humble dan Gazebo 11 (`RTF = 1,00×`) telah dirancang dan diuji pada empat skenario (`3row`, `5row_full`, `5row_selective`, `5row_dynamic`). Arena lima koridor dengan *cross-aisle* tengah, pemilihan pohon selektif, LiDAR 2D (`/scan`) beserta rem darurat dan deteksi tepi jalan, proyeksi jalur *visual-only* (`path_visualizer.py`), serta dua lengan 2-DoF ber-*leveling wrist* tersinkron `/joint_states` menyelesaikan seluruh misi tanpa tabrakan.

Navigasi Global Capacitated A\* menghemat jarak $32{,}66\%\text{--}42{,}98\%$ dibanding *naive fixed sweep*, mengurangi node ekspansi $49{,}65\%\text{--}62{,}96\%$ dibanding Dijkstra, dan menjalankan *live replanning* rata-rata $0{,}48\text{ ms}$ (maks $0{,}92\text{ ms}$; 965 vs 1.955 node Dijkstra). Dari 56 observasi pohon, galat IK aktual maks $0{,}75\text{--}0{,}89\text{ cm}$, kemiringan *wrist* $0{,}00^\circ$, *manipulability* puncak $0{,}2020$, jarak kering batang min $34{,}8\text{ cm}$, galat dosis maks $3{,}16\%$, laju statis $20{,}24\text{--}22{,}95\text{ s/pohon}$, dan 13/13 uji unit lulus. Pengembangan berikutnya difokuskan pada D\* Lite, Voronoi, PID, dan prototipe fisik.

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
