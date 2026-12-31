# Perancangan dan Simulasi 3D Dual-Arm Mobile Robot Berbasis ROS 2 untuk Navigasi A* Adaptif dan Penyiraman Presisi pada Perkebunan Jeruk Limau

**Penulis:**  
Rahmad Hamdi Siregar (101032330026) · Maheswara Ariq Athallah (101032300050) · Daffa Hermansyah (101032330090)  
Muhammad Al Qarnie (101032330043) · Farrel Erza Farrandi (101032330169)  
Program Studi S1 Teknik Komputer, Fakultas Teknik Elektro, Universitas Telkom, Bandung, Indonesia  
*Laporan Tugas Besar Mata Kuliah Robotics and Intelligent System (CEH4C3)*

---

**Abstrak—**Pada perkebunan buah berjalur lurus dan panjang seperti jeruk limau, menjaga keseragaman distribusi air ke tiap pohon bukan perkara mudah. Penyiraman manual memakan waktu di sepanjang koridor, sedangkan sistem pipa atau *sprinkler* konvensional mengalami penurunan tekanan air (*pressure drop*) dari pangkal ke ujung jalur dan membasahi area di luar zona akar. Makalah ini menyajikan perancangan, pemodelan matematis, dan evaluasi simulasi fisika penuh **Dual-Arm Mobile Robot** berbasis **ROS 2 Humble**, **Gazebo 11** (`RTF = 1,00×`), **RViz2**, dan **Python** untuk navigasi jalur terpendek adaptif serta penyiraman presisi. Robot memadukan penggerak *differential drive*, algoritma **Global Capacitated A\*** berbasis *Dynamic Programming* (DP) eksak, persepsi **LiDAR 2D** (`/scan`) dengan filter deteksi tepi jalan, rem darurat (`RECOVER_BACK`), dan perencanaan ulang jalur (*live replanning*), serta sepasang lengan planar **2-DoF** ber-sendi pergelangan *leveling* (`left/right_nozzle_joint`) berbasis *Inverse Kinematics* analitik (*elbow-up*) dan umpan balik `/joint_states` aktual menuju zona akar (radius $0{,}5\text{–}0{,}8\text{ m}$) sesuai tinggi tajuk ($0{,}8\text{–}1{,}2\text{ m}$) tanpa membasahi batang utama. Pengujian *end-to-end* di Gazebo 11 mencakup empat skenario progresif (`3row`, `5row_full`, `5row_selective`, dan `5row_dynamic`), ditambah enam uji stres langsung (`C1–C6`), tiga uji *edge-case* integrasi (`E1–E3`), dan 13 uji unit otomatis. Hasil menunjukkan penghematan jarak tempuh **$32{,}66\%\text{–}42{,}98\%$** dibanding sapuan tetap (*naive fixed sweep*), penurunan ekspansi node **A\*** sebesar **$49{,}65\%\text{–}62{,}96\%$** dibanding **Dijkstra**, waktu hitung A\* per segmen di bawah **$1{,}92\text{ ms}$**, empat peristiwa *live replanning* rata-rata **$0{,}48\text{ ms}$** tanpa tabrakan terhadap dua peti dinamis, galat posisi *nozzle* aktual maksimal **$0{,}89\text{ cm}$** (target $\le 3{,}0\text{ cm}$) dengan kemiringan *wrist* **$0{,}00^\circ$**, jarak kering aman batang minimal **$34{,}8\text{ cm}$** (target $\ge 30\text{ cm}$), galat dosis VRI maksimal **$3{,}16\%$** (target $\le \pm 5\%$), serta laju kerja statis **$20{,}24\text{–}22{,}95\text{ detik/pohon}$**.

**Kata Kunci—***Dual-Arm Mobile Robot*, ROS 2, Gazebo 11, Algoritma A\*, LiDAR 2D, *Live Replanning*, *Inverse Kinematics* 2-DoF, *Leveling Wrist*, Penyiraman Presisi.

**Abstract—**Maintaining uniform water distribution across long, straight orchard rows—such as key lime plantations—remains challenging. Manual watering is time-consuming, while conventional pipes and sprinklers suffer pressure drop along long corridors and waste water outside the root zone. This paper presents the design, mathematical modeling, and full-physics simulation of a **Dual-Arm Mobile Robot** built on **ROS 2 Humble**, **Gazebo 11** (`RTF = 1.00×`), **RViz2**, and **Python** for adaptive shortest-path navigation and precision irrigation. The robot integrates a differential-drive base, **Global Capacitated A\*** routing with exact Dynamic Programming (DP) refill scheduling, **2D LiDAR** (`/scan`) perception featuring road-edge crate filtering, emergency braking (`RECOVER_BACK`), and live replanning, plus dual planar **2-DoF** arms equipped with revolute leveling wrists (`left/right_nozzle_joint`) driven by analytical elbow-up inverse kinematics synchronized to actual `/joint_states`. End-to-end Gazebo 11 evaluations span four progressive scenarios (`3row`, `5row_full`, `5row_selective`, and `5row_dynamic`), complemented by six live physics stress tests (`C1–C6`), three integration edge-case tests (`E1–E3`), and 13 automated unit tests. Compared against a naive fixed sweep, the robot reduces travel distance by **$32.66\%\text{–}42.98\%$**, expands **$49.65\%\text{–}62.96\%$** fewer nodes than Dijkstra, computes A\* legs in under **$1.92\text{ ms}$**, and resolves four live replans in **$0.48\text{ ms}$** average with zero collisions. Closed-loop `/joint_states` feedback yields a maximum nozzle tip error of **$0.89\text{ cm}$** (target $\le 3.0\text{ cm}$), **$0.00^\circ$** wrist tilt, minimum dry trunk clearance of **$34.8\text{ cm}$**, maximum VRI dosage error of **$3.16\%$**, and static throughput of **$20.24\text{–}22.95\text{ s/tree}$**.

**Index Terms—**Dual-arm mobile robot, ROS 2, Gazebo 11, A\* algorithm, 2D LiDAR, live replanning, 2-DoF inverse kinematics, leveling wrist, precision irrigation.

---

## I. PENDAHULUAN

### A. Latar Belakang

Pada kebun buah berjalur lurus dan panjang seperti perkebunan jeruk limau, menjaga keseragaman distribusi air ke setiap pohon merupakan tantangan utama. Penyiraman manual sulit mempertahankan konsistensi volume antar-pohon saat pekerja harus menyusuri lorong yang panjang. Penggunaan pipa, selang, atau *sprinkler* konvensional memang mempercepat proses, tetapi pada lintasan panjang terjadi penurunan tekanan air (*pressure drop*) dari pangkal ke ujung sehingga tanaman di ujung jalur kekurangan air. Metode konvensional tersebut juga boros karena membasahi tanah di luar area perakaran, berisiko meningkatkan kelembapan berlebih di pangkal batang, serta menimbulkan kendala selang panjang yang mengganggu pergerakan [7]. Secara agronomis, pohon jeruk limau membutuhkan takaran terukur sekitar $10\text{–}15\text{ liter}$ tepat di pita zona akar (radius $0{,}5\text{–}0{,}8\text{ m}$) tanpa membasahi batang utamanya.

Otomasi robot pertanian menawarkan penyiraman dan penyemprotan selektif berbasis kebutuhan tanaman dengan efisiensi air lebih tinggi dibanding metode seragam [4]–[6], [10]. Untuk lorong tanaman sejajar, *mobile robot* beroda dengan sepasang lengan (*dual-arm*) sangat sesuai karena mendukung kerja *goal-coordinated*: lengan kiri dan kanan bergerak secara independen menyiram dua sisi baris pohon dalam satu kali berhenti tanpa harus memutar sasis [11]. Dengan membawa tangki air sendiri tanpa selang panjang, robot dapat bermanuver bebas di antara koridor dan menuju *refill station* secara otonom [7].

Penelitian ini mengembangkan dan mengevaluasi simulasi fisika penuh **Dual-Arm Mobile Robot** berbasis **ROS 2 Humble**, **Gazebo 11**, dan **Python** [1], [9], [16], [17]. Pendekatan simulasi dipilih sesuai tren literatur robotika pertanian di mana sebagian besar penelitian kendali robot bergerak divalidasi di simulator sebelum diterapkan pada perangkat keras [8].

### B. Rumusan Masalah

Rumusan masalah dalam tugas besar ini adalah sebagai berikut:
1. Bagaimana merancang dan membandingkan algoritma **Global Capacitated A\*** (berbasis DP eksak dengan *soft centering cost*) terhadap **Dijkstra** dan sapuan tetap (*naive fixed sweep*) pada kebun multi-koridor dengan kebutuhan isi ulang tangki?
2. Bagaimana mengintegrasikan persepsi **LiDAR 2D** (`/scan`) agar robot mampu mendeteksi rintangan dinamis mendadak (termasuk di tepi jalan dan jarak dekat), memicu rem darurat, serta melakukan *live replanning* A\* tanpa tabrakan?
3. Bagaimana menurunkan dan memvalidasi model kinematika maju (*forward kinematics*), kinematika balik (*inverse kinematics* *elbow-up*), sendi pergelangan *leveling* ($\theta_w$), serta manipulabilitas lengan **2-DoF** agar galat posisi *nozzle* aktual $\le 3{,}0\text{ cm}$ dengan jarak kering batang $\ge 30\text{ cm}$?
4. Bagaimana mengintegrasikan seluruh node pada **ROS 2 Humble** dan **Gazebo 11** (`RTF = 1,00×`) menggunakan *Finite State Machine* (FSM) berbasis *simulation clock* sehingga dosis air VRI akurat ($\pm 5\%$) dan seluruh misi tuntas secara otonom?

### C. Tujuan dan Batasan Masalah

Tujuan penelitian ini adalah: (1) mengimplementasikan navigasi *Global Capacitated A\** multi-koridor yang efisien terhadap Dijkstra dan sapuan tetap; (2) membuktikan kemampuan *obstacle avoidance* dan *live replanning* berbasis `/scan` LiDAR 2D; (3) memodelkan dan memvalidasi presisi serta stabilitas konfigurasi engsel *dual-arm* 2-DoF bersendi *leveling wrist* untuk variasi tinggi pohon ($0{,}8;\; 1{,}0;\; 1{,}2\text{ m}$); dan (4) menjalankan validasi *end-to-end* penuh pada mesin fisika Gazebo 11.

Batasan masalah yang ditetapkan: (1) seluruh pengujian dilakukan pada lingkungan simulasi 3D Gazebo 11 dan RViz2 tanpa perangkat keras fisik; (2) peta statis koridor dan posisi pohon diketahui (*known map* 2D), sehingga **tidak** menggunakan kamera, OpenCV, *ArUco marker*, maupun *SLAM*; (3) rintangan dinamis dideteksi murni melalui sensor LiDAR 2D (`/scan`) tanpa membaca daftar *ground truth*; dan (4) penyiraman dimodelkan memakai integrator katup solenoid virtual $20\text{ Hz}$ dan penanda kerucut semprot visual (tanpa simulasi dinamika fluida partikel).

### D. Pengembangan terhadap Proposal Awal

Selama pengerjaan dan bimbingan dosen, lingkup proposal awal diperluas pada empat aspek kunci:
1. **Perluasan arena 3 → 5 koridor + *cross-aisle*:** selain *baseline* tiga koridor (`3row`), ditambahkan arena lima koridor (`18,0 × 22,4 m`, `20` pohon) dengan satu lorong melintang tengah ($x = 9{,}00\text{ m}$) serta mode penyiraman selektif berbasis kelembapan tanah (`DRY` vs `SKIP`).
2. **Persepsi LiDAR 2D & rem darurat:** dari perencanaan *offline* murni, ditambahkan sensor `lidar_link` (`/scan`), filter tepi jalan `is_on_detectable_road`, proteksi sel robot `protect_cell`, rem darurat `< 0,65 m`, dan fase mundur `RECOVER_BACK`.
3. **Peningkatan lengan menjadi 6-sendi (*leveling wrist*) + `/joint_states`:** ditambahkan sendi pergelangan *revolute* agar *nozzle* selalu tegak lurus $-Z$ ($0{,}00^\circ$), pose lipat *non-crossing stow*, koreksi *delta timing* Gazebo, dan sinkronisasi `/joint_states` aktual sebelum menyemprot.
4. **Pengujian *full-physics* Gazebo 11 (`RTF = 1,00×`):** seluruh timer FSM/navigasi dimigrasi ke ROS *simulation clock* (`/clock`), dinding keliling 4 sisi ditambahkan, dan keempat skenario dijalankan penuh *end-to-end* di Gazebo 11 lengkap dengan uji stres (`C1–C6`), *edge-case* (`E1–E3`), dan 13 uji unit otomatis.

---

## II. TINJAUAN PUSTAKA

### A. *Metric Path Planning* (A\* dan Dijkstra)

Dalam robotika bergerak, *metric path planning* memetakan ruang kerja ke dalam *occupancy grid* beresolusi tetap dengan rintangan yang diinflasi sebesar radius keamanan robot (*Configuration Space* / *C-space*) [1], [2]. Algoritma Dijkstra menjamin lintasan terpendek dengan mengekspansi simpul berdasarkan biaya akumulasi $g(n)$ dari titik awal, namun cenderung menyapu area secara seragam ke segala arah. Algoritma A\* yang diperkenalkan oleh Hart, Nilsson, dan Raphael [13] mempercepat pencarian dengan menambahkan fungsi heuristik yang *admissible* $h(n)$ ke biaya total $f(n) = g(n) + h(n)$. Pada pergerakan ortogonal 4-arah, jarak Manhattan bersifat *admissible* sekaligus *consistent*, sehingga A\* tetap menjamin keoptimalan rute dengan jumlah node ekspansi jauh lebih sedikit dibanding Dijkstra.

### B. Penjadwalan Berkapasitas dan *Live Replanning* Berbasis LiDAR

Misi penyiraman multi-pohon dengan tangki berkapasitas terbatas menyerupai *Capacitated Vehicle Routing Problem* (CVRP) skala kecil [7]. Pada jumlah titik henti moderat ($n \le 12$), *Dynamic Programming* (DP) berbasis *bitmask* mampu menemukan urutan kunjungan dan titik *refill* yang optimal secara global pada ruang keadaan `(mask, node, tank_rem)`. Ketika lingkungan mengandung ketidakpastian berupa rintangan mendadak (*dynamic obstacle*), perencana *offline* tidak lagi memadai. Dengan memanfaatkan pemindaian jarak *laser scanner* 2D (LiDAR) secara *real-time* untuk memperbarui sel terhalang lokal lalu memicu *replanning* A\* [1], [2], robot dapat memutar rute secara adaptif menuju tujuan yang sama.

### C. Kinematika Manipulator 2-DoF dan *Dual-Arm* Pertanian

Pemodelan lengan robot menghubungkan *Joint Space* $(\theta_1, \theta_2)$ dengan *Task Space* $(r, \Delta z)$ melalui *forward kinematics* (FK) dan *inverse kinematics* (IK) [1], [14], [15]. Untuk tugas penyemprotan koridor kebun, manipulator planar bersendi putar **2-DoF** dipilih karena struktur mekanik dan analitik IK-nya ringkas serta stabil dibanding lengan banyak sendi [3], [12]. Penambahan sendi pergelangan *leveling* satu derajat kebebasan memastikan orientasi *nozzle* tetap vertikal terhadap tanah tanpa menambah kompleksitas IK posisi. Indeks manipulabilitas Jacobian $|\det \mathbf{J}| = L_1 L_2 |\sin\theta_2|$ digunakan untuk memantau kedekatan lengan terhadap konfigurasi singular ($\theta_2 = 0^\circ$ atau $\pm 180^\circ$) [14], [15]. Pada konteks pertanian, konfigurasi *dual-arm* memungkinkan pelayanan simultan kiri-kanan secara *goal-coordinated* untuk menekan waktu siklus per baris [11].

### D. Irigasi Presisi (VRI) dan Simulasi ROS 2 / Gazebo

Pendekatan *Variable-Rate Irrigation* (VRI) atau penyemprotan selektif menentukan volume cairan berbeda sesuai kondisi aktual tiap pohon [5], [6], [10]. Pada arsitektur perangkat lunak, **ROS 2** menyusun modul robot sebagai *node* yang berkomunikasi melalui *topic*, *service*, dan *message* secara deterministik [9], [16], sementara **Gazebo** menghitung dinamika benda tegar, kontak roda, serta model sensor sinar LiDAR [17].

### E. Posisi Penelitian

Penelitian terdahulu umumnya berfokus secara terpisah pada navigasi jalur kebun *atau* kendali manipulator saja. Tugas besar ini menggabungkan **perencanaan rute global berkapasitas (A\* + DP)**, **persepsi LiDAR 2D dengan rem darurat dan *live replanning***, **manipulasi *dual-arm* 2-DoF ber-*leveling wrist* tersinkronisasi `/joint_states`**, serta **kendali dosis VRI berbasis *sim-clock*** dalam satu sistem ROS 2/Gazebo 11 terpadu yang dievaluasi menyeluruh pada empat skenario kebun.

---

## III. PERANCANGAN SISTEM DAN MODEL MATEMATIKA

### A. Arsitektur Sistem ROS 2

Arsitektur perangkat lunak dibagi ke dalam empat blok utama seperti ditunjukkan pada **Gbr. 1**, yaitu: (1) *Input, Peta Kebun & Persepsi Sensor*, (2) *Navigasi Mobile Base*, (3) *Kontrol Dual-Arm*, dan (4) *Eksekusi, FSM & Pencatatan Data*.

![Gbr. 1. Diagram blok arsitektur sistem Dual-Arm Mobile Robot berbasis ROS 2 Humble.](Gambar_1_Arsitektur_Sistem.png)

Pembagian tanggung jawab antar-modul Python (`rclpy`) dan lingkungan simulasi dirangkum pada **Tabel I**.

**TABEL I. Pembagian Modul dan Fungsi Node pada Simulasi ROS 2.**

| Modul / Node | Berkas | Fungsi Utama pada Simulasi |
| :--- | :--- | :--- |
| Inti Matematika & Rute | `orchard_core.py` | Neraca air VRI, FK/IK 2-DoF, grid *C-space*, `is_on_detectable_road`, `protect_cell`, A\*/Dijkstra, DP/*greedy*. |
| Navigasi & Persepsi LiDAR | `astar_nav.py` | Kendali *differential drive* berbasis *sim-clock*, filter `/scan`, rem darurat `RECOVER_BACK`, *live replanning*. |
| Kontrol *Dual-Arm* 6-Sendi | `dual_arm_ik.py` | IK bahu-siku + *leveling wrist*, trajektori delta `4 × 0,20 s`, sinkronisasi `/joint_states`, galat FK & *clearance*. |
| Rintangan Dinamis | `dynamic_obstacle_manager.py` | Memunculkan peti tak terduga ke Gazebo (`/spawn_entity`) dan RViz2 saat robot masuk zona pemicu. |
| Jembatan Kinematik | `sim_kinematic_bridge.py` | Simulasi cepat 50 Hz (6 sendi) + *raycast* sintetis 2D `/scan` 10 Hz untuk mode ringan RViz2. |
| FSM, Dosis & *Logger* | `fsm_logger.py` | FSM *sim-clock*, *handshake* `WAIT_READY`, katup solenoid 20 Hz, `auto_exit`, ekspor CSV/JSON/PNG. |

### B. Pemodelan Robot 6-Sendi dan Arena Multi-Koridor

Robot didefinisikan melalui berkas URDF `dual_arm_robot.urdf` dan dijalankan pada **Gazebo 11** (`real_time_update_rate = 500`, `max_step_size = 0,002 s` → `RTF = 1,00×`) bersama **RViz2** (`use_sim_time: True`). Ringkasan dimensi fisik robot, sensor LiDAR 2D, dan kedua arena kebun tercantum pada **Tabel II**.

**TABEL II. Parameter Robot, Sensor LiDAR 2D, dan Arena Simulasi.**

| Kategori | Parameter | Nilai |
| :--- | :--- | :--- |
| Sasis & Roda | Dimensi sasis (`P × L × T`) | `0,72 × 0,50 × 0,16 m` |
| | Diameter / jarak antar-roda | `0,22 m` / `0,54 m` |
| | Tinggi / kapasitas tangki | `0,34 m` (`60 L` virtual) |
| Lengan *Dual-Arm* | Offset bahu ($y_s;\; z_s$) | `±0,25 m` / `0,56 m` |
| | Panjang ruas ($L_1;\; L_2$) | `0,45 m` / `0,45 m` (maks `0,90 m`) |
| | Sudut kerucut *nozzle* penuh | `60°` (`±30°` dari vertikal) |
| Sensor LiDAR 2D | Posisi `lidar_link` | `[0,34; 0; 0,17] m` |
| | Sinar / FOV / rentang / laju | `121` / `±120°` / `0,22–4,50 m` / `10 Hz` |
| Arena `3row` | Luas / koridor / jalan vert. | `18,0 × 13,6 m` / `3` / `2` |
| | Pohon / rintangan / *refill* | `12` / `4` statis / `[1,75; 4,60] m` |
| Arena `5row_*` | Luas / koridor / jalan vert. | `18,0 × 22,4 m` / `5` / `3` (*cross-aisle* `9,0 m`) |
| | Pohon / rintangan / *refill* | `20` / `6` statis / `[1,75; 9,00] m` |
| Grid *C-Space* | Resolusi / radius inflasi | `0,25 m/sel` / `0,30 m` |

Kedua lingkungan dunia (`orchard_3corridors.world` dan `orchard_5corridors.world`) dilengkapi empat dinding keliling (`wall_south`, `wall_north`, `wall_west`, `wall_east`) agar selaras 1:1 dengan berkas peta YAML. Tampilan arena lima koridor beserta robot 6-sendi, *refill station*, dan peti rintangan dinamis `dyn_obs_2` di Gazebo 11 diperlihatkan pada **Gbr. 2**.

![Gbr. 2. Arena 3D lima koridor (orchard_5corridors.world), empat dinding keliling, peti rintangan dinamis magenta (dyn_obs_2), refill station, papan koordinat Label_T01_5ROW..T20_5ROW, dan Dual-Arm Mobile Robot 6-sendi pada Gazebo 11.](Gambar_3_Simulasi_Gazebo_3D.png)

### C. Navigasi A\*, *Soft Centering Cost*, dan Persepsi LiDAR 2D

Peta okupansi 2D dibentuk dengan menginflasi setiap rintangan persegi panjang statis $B_j$ sebesar radius inflasi robot $r_{\mathrm{inf}} = 0{,}30\text{ m}$ memakai jarak Euclidean eksak ke tepi kotak $d_{\mathrm{rect}}$:

$$d_{\mathrm{rect}}(\mathbf{p}, B_j) \le r_{\mathrm{inf}} \tag{1}$$

Pada grid ortogonal 4-arah, algoritma **A\*** memilih simpul $n$ dengan biaya total minimum berdasarkan fungsi evaluasi (2), heuristik Manhattan (3), dan biaya langkah berbobot *soft centering cost* (4):

$$f(n) = g(n) + h(n) \tag{2}$$

$$h(n) = |c_n - c_g| + |r_n - r_g| \tag{3}$$

$$g(n') = g(n) + 1 + c_{\mathrm{soft}}(n'), \quad c_{\mathrm{soft}} = \begin{cases} 0{,}80, & d_{\infty}=1 \\ 0{,}25, & d_{\infty}=2 \\ 0, & d_{\infty}\ge 3 \end{cases} \tag{4}$$

dengan $d_\infty$ merupakan jarak Chebyshev dari sel $n'$ ke sel terhalang terdekat. *Soft cost* ini menjaga robot melaju tepat di tengah lorong selebar $1{,}26\text{ m}$. Untuk pembanding **Dijkstra**, digunakan $h(n) = 0$. Saat ada nilai $f(n)$ yang sama, *priority queue* memprioritaskan nilai $g$ terbesar agar cabang mendekati tujuan diperiksa lebih dulu.

Untuk mendeteksi rintangan dinamis murni dari `/scan`, setiap sinar pada rentang jarak $0{,}22\text{–}3{,}10\text{ m}$ dan sektor depan $|\theta| \le 1{,}35\text{ rad}$ (di luar filter *bumper* depan $0{,}46\text{ m}$) diproyeksikan ke koordinat dunia $\mathbf{p}_{\mathrm{hit}}$ lalu disaring oleh `is_on_detectable_road`:

$$\min_j\; d_{\mathrm{rect}}(\mathbf{p}_{\mathrm{hit}}, B_j) \ge m_{\mathrm{stat}}, \qquad m_{\mathrm{stat}} = 0{,}14\text{ m} \tag{5}$$

Penyaringan (5) menolak pantulan dinding/parit statis akibat derau sensor sekaligus tetap menangkap peti dinamis yang menjorok dari tepi jalan. Pantulan jarak dekat ($< 0{,}85\text{ m}$) langsung ditandai pada 1 deteksi (`thresh = 1`), sedangkan jarak lebih jauh memerlukan `hit_counts ≥ 3`, kemudian diinflasi dengan radius $0{,}52\text{ m}$ sambil melindungi sel posisi robot sendiri (`protect_cell`). Bila objek muncul di sektor depan pada jarak $< 0{,}65\text{ m}$ saat fase `DRIVE_STRAIGHT`, robot menjalankan **rem darurat** dan fase **`RECOVER_BACK`** (mundur $0{,}40\text{ m}$ pada $-0{,}25\text{ m/s}$) sebelum memanggil ulang A\*. Jika *replanning* gagal hingga 3 kali berturut-turut, `astar_nav` memublikasikan status `FAILED` bersih agar FSM tidak macet.

Pengendali lintasan *differential drive* bekerja dalam tiga fase (*ROTATE_TO_WP → DRIVE_STRAIGHT → ALIGN_GOAL_YAW*) dengan kecepatan jelajah maksimum $0{,}85\text{ m/s}$, kecepatan putar $1{,}35\text{ rad/s}$, toleransi posisi akhir rapat ($< 1{,}5\text{ cm}$ atau $< 3{,}5\text{ cm}$ *along-track*), serta toleransi orientasi $< 0{,}012\text{ rad}$ ($0{,}69^\circ$).

### D. Penjadwalan *Global Capacitated DP* dan Neraca Air Tanah VRI

Kebutuhan air setiap pohon dihitung menggunakan neraca air tanah pada pita zona akar dengan parameter radius akar $R_{\mathrm{akar}}$, lebar pita $w_r = 0{,}35\text{ m}$, kedalaman perakaran $Z_r = 0{,}25\text{ m}$, kelembapan tanah awal $\theta_{\mathrm{curr}}$, kelembapan target $\theta_{\mathrm{tgt}} = 32{,}0\%$, dan efisiensi aplikasi $\eta = 0{,}90$:

$$A_{\mathrm{root}} = 2\pi R_{\mathrm{akar}} w_r \tag{6}$$

$$d_{\mathrm{def}} = \max\!\left(0,\; \frac{\theta_{\mathrm{tgt}} - \theta_{\mathrm{curr}}}{100}\, Z_r \cdot 1000\right) \tag{7}$$

$$V_{\mathrm{req}} = \frac{A_{\mathrm{root}}\, d_{\mathrm{def}}}{\eta} \tag{8}$$

Pada mode selektif, pohon dengan $\theta_{\mathrm{curr}} \ge 32{,}0\%$ menghasilkan $V_{\mathrm{req}} = 0\text{ L}$ sehingga dilewati (`SKIP`). Pohon kering dikelompokkan berdasarkan titik henti fisik (`STOP_1..STOP_n`), lalu dijadwalkan memakai **Global Capacitated DP** berbasis *bitmask* (untuk $n \le 12$, termasuk dukungan *refill* awal pada $k = 0$ jika tangki awal kurang dari *stop* pertama) dengan *Pareto pruning* `(tank_rem, total_dist, latency_sum)` dan *fallback greedy nearest-neighbor* untuk $n > 12$.

### E. Kinematika Maju, Kinematika Balik 2-DoF, *Leveling Wrist*, dan Manipulabilitas

Skema geometri lengan planar 2-DoF dengan sendi pergelangan *leveling* diperlihatkan pada **Gbr. 3**, sementara spesifikasi keenam sendi URDF tercantum pada **Tabel III**.

![Gbr. 3. Skema geometri kinematika lengan planar 2-DoF dengan leveling wrist pada bidang vertikal-lateral (ilustrasi konfigurasi umum elbow-up θ₁ = +24°, θ₂ = −74°, θw = +50° agar seluruh sudut dan tanda siku 90° nozzle terlihat jelas; pose stow non-crossing terlipat ke sisi −r di atas sasis).](Gambar_Geometri_DualArm_2DoF.png)

**TABEL III. Spesifikasi Enam Sendi Manipulator URDF (`dual_arm_robot.urdf`).**

| Sendi (Kiri / Kanan) | Sumbu | Batas Sudut (rad) | Kec. Maks | Pose *Stow* (rad) |
| :--- | :---: | :---: | :---: | :---: |
| `*_shoulder_joint` | $+X$ | $[-2{,}00;\; +2{,}50]$ | $2{,}5\text{ rad/s}$ | $+1{,}500$ |
| `*_elbow_joint` | $+X$ | $[-2{,}80;\; +2{,}80]$ | $3{,}0\text{ rad/s}$ | $+2{,}780$ |
| `*_nozzle_joint` | $+X$ | $[-3{,}14;\; +3{,}14]$ | $4{,}0\text{ rad/s}$ | $+2{,}003$ |

Pada bidang bahu $(r, \Delta z)$ dengan $r = y_{\mathrm{tgt}} - y_s$ dan $\Delta z = z_n - z_s$, *forward kinematics* (FK) untuk ruas $L_1 = L_2 = 0{,}45\text{ m}$ diberikan oleh (9):

$$r = L_1\cos\theta_1 + L_2\cos(\theta_1+\theta_2), \quad \Delta z = L_1\sin\theta_1 + L_2\sin(\theta_1+\theta_2) \tag{9}$$

*Inverse kinematics* (IK) analitik memakai konfigurasi siku-atas (*elbow-up*, $\theta_2 < 0$) agar lengan tetap terangkat menjauhi tanah dan tidak menyenggol tajuk bawah:

$$\cos\theta_2 = \frac{r^2 + \Delta z^2 - L_1^2 - L_2^2}{2 L_1 L_2}, \qquad \theta_2 = -\arccos(\cos\theta_2) \tag{10}$$

$$\theta_1 = \operatorname{atan2}(\Delta z, r) - \operatorname{atan2}\!\big(L_2\sin\theta_2,\; L_1 + L_2\cos\theta_2\big) \tag{11}$$

Agar ujung *nozzle* selalu tegak lurus mengarah ke tanah ($-Z$, kemiringan $0^\circ$), sudut sendi pergelangan *leveling* dikompensasi otomatis oleh (12):

$$\theta_w = \operatorname{atan2}\!\big(\sin(-\theta_1 - \theta_2),\; \cos(-\theta_1 - \theta_2)\big) \tag{12}$$

Kedekatan terhadap singularitas dipantau melalui indeks manipulabilitas Jacobian planar (13), yang mencapai nilai maksimum teoritis $w_{\max} = L_1 L_2 = 0{,}2025$ saat $|\theta_2| = 90^\circ$. Jarak kering tepi semprotan terhadap permukaan batang ($r_{\mathrm{batang}} = 0{,}08\text{ m}$) dihitung oleh (14) untuk kerucut semprot penuh $60^\circ$:

$$w = |\det \mathbf{J}| = L_1 L_2 |\sin\theta_2| \tag{13}$$

$$d_{\mathrm{kering}} = \|\mathbf{p}_{\mathrm{nozzle}} - \mathbf{p}_{\mathrm{batang}}\|_2 - r_{\mathrm{batang}} - z_n \tan 30^\circ \tag{14}$$

Saat berpindah antar-pohon, kedua lengan dilipat ke pose *non-crossing stow* ($\theta_1 = 1{,}50\text{ rad}$, $\theta_2 = 2{,}78\text{ rad}$, $\theta_w = +2{,}003\text{ rad}$) sehingga kedua ujung terpisah aman **$18{,}65\text{ cm}$** dan melayang $\ge 5\text{ cm}$ di atas tangki air $60\text{ L}$. Pengiriman perintah ke plugin `gazebo_ros_joint_pose_trajectory` menggunakan **4 langkah delta** terkoreksi (`4 × 0,20 s = 0,80 s`), lalu node `dual_arm_ik.py` menunggu umpan balik `/joint_states` aktual menetap ($\le 0{,}020\text{ rad}$ untuk bahu/siku dan $\le 0{,}050\text{ rad}$ untuk *wrist*) sebelum mengirim status `SPRAYING`.

### F. Alur Kerja FSM Berbasis *Sim-Clock* dan Katup Solenoid Virtual

Seluruh alur misi diatur oleh *Finite State Machine* (FSM) berbasis `/clock` seperti ditunjukkan pada **Gbr. 4**. Sebelum berangkat, FSM menjalankan *startup handshake* (`WAIT_READY`) memastikan `/odom`, `astar_nav`, dan `dual_arm_ik` telah terhubung. Sebelum menuju setiap *stop*, sisa tangki diperiksa dengan margin keamanan $+0{,}35\text{ L}$; bila kurang, kunjungan ke *refill station* disisipkan otomatis. Saat menyemprot, katup solenoid virtual diintegrasikan pada $20\text{ Hz}$ (*ramp-up* $0{,}08\text{ s}$, *shutoff lag* $0{,}05\text{ s}$).

![Gbr. 4. Diagram alir operasional (FSM) Dual-Arm Mobile Robot berbasis ROS 2 Simulation Clock.](Gambar_2_Flowchart_Sistem.png)

---

## IV. METODE PENGUJIAN

### A. Prosedur dan Kelompok Pengujian

Seluruh pengujian disusun ke dalam empat kelompok (**Tabel IV**) untuk memastikan keabsahan algoritma, dinamika fisika Gazebo 11, ketahanan terhadap rintangan tak terduga, serta kondisi *edge-case*.

**TABEL IV. Kelompok Pengujian Simulasi dan Validasi Kode.**

| Kel. | Cakupan Pengujian | Mode / Jumlah Uji |
| :---: | :--- | :--- |
| **A** | 4 skenario utama *end-to-end*: `3row`, `5row_full`, `5row_selective`, `5row_dynamic` | Gazebo 11 penuh (`RTF=1,00×`), 4 misi lengkap |
| **B** | Uji stres fisika langsung (`C1–C6`): *RTF*, `/joint_states`, peti tengah, peti tepi jalan, peti mendadak depan, *goal* di dinding | Gazebo 11 langsung, 6 uji |
| **C** | Uji integrasi *edge-case* (`E1–E3`): 0 pohon kering, tangki awal `5 L`, *startup race* `astar_nav` telat `3 s` | ROS 2 terintegrasi, 3 uji |
| **D** | Uji unit & integritas aset otomatis (`test/test_orchard_core.py`): dosis VRI, FK/IK, *stow*, A\* vs Dijkstra, DP, URDF/`world`/label | `unittest` Python, 13 uji |

### B. Metrik Evaluasi dan Kriteria Keberhasilan

Galat posisi ujung *nozzle* ($e_p$) dan galat volume dosis VRI ($e_V$) dihitung langsung dari pembacaan `/joint_states` aktual serta integrator katup solenoid melalui (15):

$$e_p = \|\mathbf{p}_{\mathrm{nozzle,akt}} - \mathbf{p}_{\mathrm{tgt}}\|_2, \qquad e_V = \frac{|V_{\mathrm{akt}} - V_{\mathrm{req}}|}{V_{\mathrm{req}}} \times 100\% \tag{15}$$

Kriteria keberhasilan seluruh misi (`K1–K6`) ditetapkan sebelum evaluasi dan dirangkum pada **Tabel V**.

**TABEL V. Kriteria Keberhasilan Pengujian (`K1–K6`).**

| Kode | Kriteria Evaluasi | Ambang Lulus |
| :---: | :--- | :--- |
| **K1** | Efisiensi & adaptivitas jalur | Rute bebas tabrakan, hemat vs sapuan tetap, berhasil *detour* |
| **K2** | Waktu komputasi A\* per segmen | $< 50\text{ ms}$ (termasuk *live replanning*) |
| **K3** | Ketepatan *nozzle* aktual (`/joint_states`) | Galat posisi $e_p \le 3{,}0\text{ cm}$ & *tilt wrist* $\approx 0^\circ$ |
| **K4** | Keamanan pangkal batang | Jarak kering aman $d_{\mathrm{kering}} \ge 30\text{ cm}$ |
| **K5** | Akurasi dosis VRI virtual | Galat volume $e_V \le \pm 5\%$ |
| **K6** | Laju kerja skenario statis | Rata-rata $\le 24\text{ detik/pohon}$ |

---

## V. HASIL PENGUJIAN DAN PEMBAHASAN

### A. Perbandingan Kinerja Empat Skenario *End-to-End* Gazebo 11

Keempat skenario berhasil diselesaikan penuh *end-to-end* pada mesin fisika **Gazebo 11** pada kecepatan waktu nyata (`avg_rtf = 0,997×–0,998×`), keluar bersih (`exit code = 0` pada `auto_exit:=true`), dan tanpa satu pun tabrakan statis maupun dinamis. Seluruh metrik dari berkas `summary_metrics.json` masing-masing skenario dirangkum pada **Tabel VI**.

**TABEL VI. Perbandingan Kinerja Empat Skenario Pengujian End-to-End Gazebo 11 (`RTF = 1,00×`).**

| Metrik Evaluasi | `3row` (*Baseline*) | `5row_full` | `5row_selective` | `5row_dynamic` |
| :--- | ---: | ---: | ---: | ---: |
| Dimensi / Koridor / Jalan Vertikal | 18,0×13,6 m / 3 / 2 | 18,0×22,4 m / 5 / 3 | 18,0×22,4 m / 5 / 3 | 18,0×22,4 m / 5 / 3 |
| Pohon Aktif / *Skip* (Total) | 12 / 0 (12) | 20 / 0 (20) | 12 / 8 (20) | 12 / 8 (20) |
| Titik Henti Aktif / Jumlah *Refill* | 9 / 2 | 10 / 4 | 7 / 2 | 7 / 2 |
| Waktu Misi Sim Nyata (s) | 243,30 | 404,70 | 275,40 | 313,10 |
| Rata-rata Waktu per Pohon (s) | **20,28** | **20,24** | **22,95** | 26,09* |
| Jarak Tempuh Aktual Trail (m) | 81,96 | 157,26 | 100,46 | 118,65 |
| Static Optimal A\* / *Local Fixed* (m) | 83,34 / 91,84 | 160,29 / 160,29 | 103,02 / 103,02 | 103,02 / 103,02 |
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
| Kemiringan *Wrist* Maks (°) | **0,00°** | **0,00°** | **0,00°** | **0,00°** |
| Jarak Kering Batang Min (cm) | **34,8** | **36,8** | **36,8** | **36,8** |
| Total Air / Dosis Maks / Galat Maks | 154,08 / 15,21† / 2,91% | 253,80 / 14,49 / 3,16% | 150,12 / 14,49 / 3,16% | 150,12 / 14,49 / 3,16% |
| Tabrakan Fisik (Statis / Dinamis) | **0** | **0** | **0** | **0** |

*\*`5row_dynamic` mencatat 26,09 s/pohon karena tambahan dua detour panjang menghindari peti dinamis mendadak; seluruh skenario statis memenuhi **K6** ($\le 24\text{ s/pohon}$). †Pada `3row`, kebutuhan agronomis tertinggi `T11` adalah $14{,}917\text{ L}$; akibat sisa ekor penutupan katup $20\text{ Hz}$ ($+0{,}29\text{ L}$), volume aktual menjadi $15{,}21\text{ L}$ (galat $1{,}96\% \le \pm 5\%$). Seluruh skenario 5 koridor memiliki dosis aktual maks $14{,}49\text{ L}$.*

Perluasan peta dari tiga ke lima koridor disertai satu *cross-aisle* tengah secara nyata memperlihatkan keunggulan heuristik A\*: pengurangan node ekspansi terhadap Dijkstra naik dari **$49{,}65\%$** (`3row`) menjadi **$59{,}74\%$** (`5row_full`) dan **$62{,}96\%$** (`5row_selective`). Pada **Gbr. 5**, lintasan `5row_selective` memotong melalui *cross-aisle* ($x = 9{,}00\text{ m}$), menghindari `obs_corr2_block`, dan melewati delapan pohon lembap (`T03, T04, T05, T09, T10, T12, T17, T18`), sehingga menghemat jarak **$42{,}98\%$** dibanding sapuan tetap serta memangkas dua siklus *refill* dibanding `5row_full`. Sementara perbandingan *apples-to-apples* pada grid statis membuktikan penghematan DP terhadap *Local Fixed-Order A\** mencapai **$9{,}26\%$** pada `3row` ($83{,}34\text{ m}$ vs $91{,}84\text{ m}$).

![Gbr. 5. Lintasan Global Capacitated A* pada skenario 5row_selective di Gazebo 11 (12/20 pohon kering, 8 skip, 2× refill).](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_selective/fig_1_orchard_astar_trajectory.png)

### B. Validasi Persepsi LiDAR 2D dan *Live Replanning* A\* (`5row_dynamic`)

Skenario `5row_dynamic` dijalankan langsung dengan **Gazebo 11 GUI + RViz2** aktif berdampingan (**Gbr. 6**), sementara rincian seluruh sembilan segmen navigasi dari `telemetry_navigation.csv` disajikan pada **Tabel VII**.

![Gbr. 6. Bukti visual live replanning A* berbasis LiDAR 2D pada skenario 5row_dynamic di Gazebo 11 (nol tabrakan dengan kedua peti dinamis).](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_dynamic/fig_1_orchard_astar_trajectory.png)

**TABEL VII. Rincian Segmen Navigasi `5row_dynamic` (`telemetry_navigation.csv`).**

| Leg | Tujuan | A\* Awal (m) | Aktual (m) | Node | $t_{\mathrm{A^*}}$ (ms) | *Replan* / $t_{\mathrm{rep}}$ (ms) | $t_{\mathrm{jalan}}$ (s) |
| :-: | :--- | ---: | ---: | ---: | ---: | :---: | ---: |
| 1 | `STOP_1` | 3,51 | 3,49 | 25 | 0,07 | Tidak | 8,9 |
| 2 | `STOP_2` | 11,26 | **18,16** | 232 | 0,49 | **Ya** / 0,71 | 38,0 |
| 3 | `REFILL` | 5,58 | 5,48 | 57 | 0,22 | Tidak | 16,0 |
| 4 | `STOP_3` | 13,54 | **24,54** | 224 | 0,40 | **Ya** / 1,20 | 63,1 |
| 5 | `STOP_4` | 11,03 | 10,86 | 155 | 0,29 | Tidak | 24,0 |
| 6 | `STOP_5` | 12,03 | 11,85 | 239 | 0,47 | Tidak | 24,7 |
| 7 | `REFILL` | 17,27 | 17,02 | 398 | 0,86 | Tidak | 35,5 |
| 8 | `STOP_6` | 17,52 | 17,26 | 315 | 0,57 | Tidak | 35,5 |
| 9 | `STOP_7` | 11,29 | 11,01 | 258 | 0,55 | Tidak | 26,8 |

*Total panjang segmen aktual per-leg = 119,68 m (trail ter-sampling di `summary_metrics.json` = 118,65 m); total ekspansi live A\* = 1.903 node (rencana statis awal DP = 1.965 node vs 5.305 Dijkstra). Pada kolom `t_rep`, nilai adalah akumulasi waktu hitung 2 peristiwa replan tiap segmen.*

Kedua peti mendadak berhasil dideteksi murni melalui `/scan`:
1. **`dyn_obs_2` di jalan barat $(1{,}75;\; 5{,}00)\text{ m}$ (Leg 2):** memicu dua pembaruan A\* ($0{,}28\text{ ms}$ dan $0{,}43\text{ ms}$), lalu robot memutar lewat **Koridor 1 → *cross-aisle* ($x = 9{,}00\text{ m}$) → Koridor 2** (*detour* akhir $15{,}05\text{ m}$, $226$ node vs $414$ Dijkstra).
2. **`dyn_obs_1` di Koridor 2 $(7{,}14;\; 6{,}80)\text{ m}$ (Leg 4):** memicu dua pembaruan A\* ($0{,}28\text{ ms}$ dan $0{,}92\text{ ms}$), memaksa robot mundur ke jalan barat, naik ke **Koridor 3**, melintas ke jalan timur ($x = 16{,}25\text{ m}$), lalu turun ke Koridor 2 menuju `STOP_3` (*detour* akhir $21{,}49\text{ m}$, $437$ node vs $763$ Dijkstra).

Secara keseluruhan, keempat peristiwa *replan* tuntas rata-rata dalam **$0{,}48\text{ ms}$** (maks $0{,}92\text{ ms}$) dengan total ekspansi $965$ node dibanding $1.955$ node Dijkstra (**hemat $50{,}64\%$** saat *replan*). Jejak aktual hitam pada **Gbr. 6** tidak menyentuh satu pun kotak magenta, dan total jarak tempuh ($118{,}65\text{ m}$) tetap **$32{,}66\%$** lebih hemat dibanding sapuan tetap ($176{,}20\text{ m}$).

### C. Respons Sendi Aktual (`/joint_states`), Presisi IK, dan Manipulabilitas 3 Tinggi Pohon

Rekaman langsung `490` sampel `/joint_states` dari Gazebo 11 saat robot melayani **`STOP_1`** secara *goal-coordinated* (lengan kiri `T02`, $H = 1{,}0\text{ m}$, bersamaan dengan lengan kanan `T01`, $H = 0{,}8\text{ m}$) ditampilkan pada **Gbr. 7**. Pada panel (a), ketiga engsel lengan kiri bergerak melewati **Deploy (`0,70 s`) → Siram (`3,80 s`) → Stow (`0,60 s`)** dengan profil 4-langkah diskrit (`4 × 0,20 s`) sesuai perintah `gazebo_ros_joint_pose_trajectory`, lalu mengunci tepat pada sudut referensi IK ($\theta_1 = +9{,}80^\circ$, $\theta_2 = -85{,}76^\circ$, $\theta_w = +75{,}96^\circ$). Panel (b) menunjukkan galat ujung *nozzle* kedua lengan selama fase penyiraman berada jauh di bawah ambang `3,0 cm` (rata-rata *steady*: kiri **`0,58 cm`**, kanan **`0,55 cm`**).

![Gbr. 7. Respons sudut sendi aktual (/joint_states) di Gazebo 11 pada STOP_1: (a) sudut θ₁ bahu, θ₂ siku, dan θw wrist lengan kiri (T02, H = 1,0 m) serta (b) galat posisi ujung nozzle kedua lengan secara simultan terhadap batas 3,0 cm.](Gambar_Respons_Sendi_DualArm.png)

Rangkuman sudut sendi aktual, indeks manipulabilitas $w$, galat posisi *nozzle*, dan jarak kering aman batang pada ketiga kelompok tinggi pohon skenario `5row_dynamic` disajikan pada **Tabel VIII** dan divisualisasikan pada **Gbr. 8**.

**TABEL VIII. Kinematika Aktual Dual-Arm per Tinggi Pohon (`5row_dynamic`).**

| $H$ (m) | $n$ | $R_{\mathrm{akar}}$ / $z_n$ (m) | $\bar{\theta}_1$ (°) | $\bar{\theta}_2$ (°) | $\bar{\theta}_w$ (°) | $\bar{w}$ | Galat Avg / Maks (cm) | $d_{\mathrm{kering}}$ (cm) |
| :-: | :-: | :---: | ---: | ---: | ---: | :---: | :---: | ---: |
| 0,8 | 5 | 0,54 / 0,16 | −0,10 | −62,42 | +62,52 | 0,1795 | 0,19 / 0,38 | **36,8** |
| 1,0 | 4 | 0,65 / 0,20 | +9,84 | −85,95 | +76,12 | **0,2020** | 0,60 / 0,75 | **45,5** |
| 1,2 | 3 | 0,76 / 0,24 | +16,77 | −105,49 | +88,71 | 0,1951 | 0,36 / 0,53 | **54,1** |

*Seluruh 12 pohon kering menghasilkan `wrist_tilt_deg = 0,00°` saat log penyiraman dicatat di `telemetry_trees.csv`.*

![Gbr. 8. Galat posisi ujung nozzle aktual /joint_states (kiri) dan jarak kering aman ke batang (kanan) pada skenario 5row_dynamic.](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_dynamic/fig_3_ik_rootzone_accuracy.png)

Terlihat bahwa pada tinggi tajuk menengah ($H = 1{,}0\text{ m}$), siku berada pada $\bar{\theta}_2 = -85{,}95^\circ$ sehingga menghasilkan manipulabilitas **$\bar{w} = 0{,}2020$ (99,8% dari nilai maksimum teoritis $0{,}2025$)**. Pada tinggi $0{,}8\text{ m}$ dan $1{,}2\text{ m}$, manipulabilitas tetap jauh dari nol (`0,1795` dan `0,1951`), menandakan seluruh lintasan kerja aman dari singularitas kinematik.

### D. Evaluasi Dosis VRI, Siklus Tangki 60 L, dan Laju Operasi

Profil volume air VRI dan dinamika isi ulang tangki `60 L` untuk `5row_dynamic` ditampilkan pada **Gbr. 9**. Katup solenoid virtual berbasis *sim-clock* menjaga seluruh dosis aktual berada di bawah batas atas `15 L` (maks **`14,49 L`**) dengan galat maksimal **`3,16%`** (memenuhi **K5**: $\le \pm 5\%$). Dua kali kunjungan ke *refill station* mencegah tangki kosong (sisa minimum $\approx 1{,}6\text{ L}$ sebelum pengisian kedua). Pada seluruh skenario statis, rata-rata waktu operasi per pohon berkisar **$20{,}24\text{–}22{,}95\text{ s/pohon}$** (**K6** lulus).

![Gbr. 9. Perbandingan dosis VRI target vs aktual (kiri) dan profil volume tangki 60 L (kanan) pada skenario 5row_dynamic.](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_dynamic/fig_4_vri_water_tank_cycle.png)

### E. Ringkasan Validasi Stres, *Edge-Case*, dan Uji Unit

Selain empat skenario misi utama, ketahanan sistem telah diverifikasi melalui enam uji stres fisika Gazebo 11, tiga uji integrasi *edge-case*, dan 13 uji unit otomatis (**Tabel IX**).

**TABEL IX. Hasil Uji Stres Gazebo 11, *Edge-Case*, dan Uji Unit.**

| ID | Skenario Pengujian | Hasil Kunci Terukur | Status |
| :-: | :--- | :--- | :---: |
| `C1` | Stabilitas *real-time* Gazebo | `RTF = 0,999×` (sinkron `rtu=500`) | Lulus |
| `C2` | Akurasi `/joint_states` awal | `T01: 0,36 cm`, `T02: 0,26 cm`, *tilt* `0,0°` | Lulus |
| `C3` | Peti tengah koridor | 3× *replan* & tiba (`min_clear = 0,69 m`) | Lulus |
| `C4` | Peti di tepi jalan | Terdeteksi via (5), *replan* `0,69 ms` (`1,72 m`) | Lulus |
| `C5` | Peti mendadak tepat depan | Rem darurat + mundur `0,40 m` + *replan* `0,51 ms` | Lulus |
| `C6` | *Goal* tepat di dalam dinding | 1× `FAILED` bersih (tanpa *spam* pengulangan) | Lulus |
| `E1` | Peta 0 pohon kering | Keluar bersih `exit code = 0` tanpa error | Lulus |
| `E2` | Tangki awal rendah (`5 L`) | DP menjadwalkan `REFILL_STATION` pertama (`k=0`) | Lulus |
| `E3` | *Startup race* (`astar_nav` telat `3 s`) | *Handshake* `WAIT_READY` menahan lalu lanjut normal | Lulus |
| `U` | `test_orchard_core.py` | VRI, FK/IK, *stow*, A\*/Dijkstra, DP, URDF/aset: **13/13 OK** (`0,44 s`) | Lulus |

### F. Pembahasan Kritis dan Keterbatasan

Beberapa catatan teknis dan keterbatasan simulasi perlu disampaikan secara objektif:
1. **Ekor penutupan katup $20\text{ Hz}$ (`3row T11`):** Karena integrator katup berjalan diskrit pada $20\text{ Hz}$ ($dt = 0{,}05\text{ s}$) dengan *shutoff lag* $0{,}05\text{ s}$, pohon dengan kebutuhan mendekati batas atas (`T11` pada `3row`, target $14{,}917\text{ L}$) menerima kelebihan $+0{,}29\text{ L}$ sehingga total aktual menjadi $15{,}21\text{ L}$ (galat $1{,}96\% \le \pm 5\%$). Pengurangan satu langkah *lead-time* penutupan atau peningkatan frekuensi integrator dapat menghilangkan *overshoot* kecil ini.
2. **Profil gerak engsel diskrit vs kuintik:** Kurva `Gbr. 7(a)` memperlihatkan undakan 4-langkah (`4 × 0,20 s`) karena plugin `gazebo_ros_joint_pose_trajectory` menafsirkan tiap titik trajektori secara langsung tanpa interpolator *spline* orde tinggi. Meski sudah sangat akurat untuk penyiraman stasioner ($e_p \le 0{,}89\text{ cm}$), penggunaan **polinomial kuintik** pada implementasi fisik akan menghasilkan kecepatan dan percepatan awal/akhir nol yang lebih lembut bagi motor servo.
3. **Pengembangan algoritma lanjutan:** *Replanning* saat ini masih memanggil ulang A\* dari awal (dapat dihemat memakai **D\* Lite**); kombinasi peta grid dengan graf **Voronoi** berpotensi menambah *clearance* di tengah koridor lebar; serta pengendali gerak *differential drive* berbasis proporsional (P) dapat ditingkatkan menjadi **PID** untuk meredam slip roda pada tanah nyata.

---

## VI. KESIMPULAN

Makalah ini telah merancang, memodelkan secara matematis, dan memvalidasi simulasi fisika penuh **Dual-Arm Mobile Robot** berbasis **ROS 2 Humble** dan **Gazebo 11** (`RTF = 1,00×`) untuk penyiraman presisi kebun jeruk limau. Jawaban atas keempat rumusan masalah adalah sebagai berikut:

1. **Navigasi Global Capacitated A\*:** Penjadwalan DP eksak pada grid *C-space* berskema *soft centering cost* memangkas jarak tempuh sebesar **$32{,}66\%\text{–}42{,}98\%$** dibanding sapuan tetap (*naive fixed sweep*), menghemat **$9{,}26\%$** terhadap *Local Fixed-Order A\** pada `3row`, serta menurunkan ekspansi node sebesar **$49{,}65\%\text{–}62{,}96\%$** dibanding Dijkstra dengan waktu hitung $< 1{,}92\text{ ms}$.
2. **Persepsi LiDAR 2D & *Live Replanning*:** Penyaringan `is_on_detectable_road` dan rem darurat `RECOVER_BACK` mendeteksi kedua peti rintangan mendadak (termasuk skenario stres tepi jalan dan jarak dekat) murni melalui `/scan`, menyelesaikan 4 *live replanning* rata-rata dalam **$0{,}48\text{ ms}$** (hemat **$50{,}64\%$** node dibanding Dijkstra) tanpa satu pun tabrakan.
3. **Kinematika & Engsel *Dual-Arm* 6-Sendi:** Solusi analitik FK/IK *elbow-up*, *leveling wrist* $\theta_w$, dan sinkronisasi `/joint_states` mencapai galat posisi *nozzle* aktual maksimal **$0{,}75\text{–}0{,}89\text{ cm}$** (target $\le 3{,}0\text{ cm}$), kemiringan *wrist* **$0{,}00^\circ$**, manipulabilitas hingga **`0,2020`** (`99,8%` puncak teoritis pada $H = 1{,}0\text{ m}$), serta jarak kering batang minimal **$34{,}8\text{ cm}$** (target $\ge 30\text{ cm}$).
4. **Integrasi ROS 2 / Gazebo 11 & Dosis VRI:** FSM berbasis *sim-clock* menyelesaikan seluruh 4 skenario (`exit code = 0`), 6 uji stres (`C1–C6`), 3 uji *edge-case* (`E1–E3`), dan 13 uji unit otomatis dengan galat dosis VRI maksimal **$3{,}16\%$** (target $\le \pm 5\%$) serta laju kerja statis **$20{,}24\text{–}22{,}95\text{ s/pohon}$**.

Penelitian selanjutnya difokuskan pada penerapan trajektori **polinomial kuintik**, algoritma **D\* Lite**, pembanding jalur **Voronoi**, kontroler kecepatan **PID**, dan validasi langsung pada prototipe perangkat keras di lapangan. Kode sumber dan data lengkap tersedia pada repositori publik tim [18].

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
[13] P. E. Hart, N. J. Nilsson, and B. Raphael, "A Formal Basis for the Heuristic Determination of Minimum Cost Paths," *IEEE Trans. Syst. Sci. Cybern.*, vol. 4, no. 2, pp. 100–107, Jul. 1968.  
[14] J. J. Craig, *Introduction to Robotics: Mechanics and Control*, 4th ed. Pearson, 2018.  
[15] M. W. Spong, S. Hutchinson, and M. Vidyasagar, *Robot Modeling and Control*, 2nd ed. Wiley, 2020.  
[16] S. Macenski, T. Foote, B. Gerkey, C. Lalancette, and W. Woodall, "Robot Operating System 2: Design, architecture, and uses in the wild," *Sci. Robot.*, vol. 7, no. 66, Art. no. eabm6074, May 2022.  
[17] N. Koenig and A. Howard, "Design and use paradigms for Gazebo, an open-source multi-robot simulator," in *Proc. IEEE/RSJ Int. Conf. Intell. Robots Syst. (IROS)*, Sendai, Japan, 2004, pp. 2149–2154.  
[18] Tim Tugas Besar CEH4C3, "Robotics-Controlled-System: `dual_arm_orchard` ROS 2 Package," GitHub repository, 2026. [Online]. Tersedia: https://github.com/Garnie104/Robotics-Controlled-System
