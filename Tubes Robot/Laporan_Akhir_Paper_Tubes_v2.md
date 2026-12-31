# Perancangan dan Simulasi 3D Dual-Arm Mobile Robot Berbasis ROS 2 untuk Navigasi A* Adaptif dan Penyiraman Presisi pada Perkebunan Jeruk Limau

**Rahmad Hamdi Siregar** (101032330026) · **Maheswara Ariq Athallah** (101032300050) · **Daffa Hermansyah** (101032330090)  
**Muhammad Al Qarnie** (101032330043) · **Farrel Erza Farrandi** (101032330169)  
Program Studi S1 Teknik Komputer, Fakultas Teknik Elektro, Universitas Telkom, Bandung, Indonesia  
*Tugas Besar Mata Kuliah Robotics and Intelligent System (CEH4C3)*

---

***Abstrak—*Distribusi air pada kebun buah berjalur lurus panjang sulit merata. Penyiraman manual lambat dan tidak konsisten, sedangkan pipa atau *sprinkler* panjang mengalami penurunan tekanan air dari pangkal ke ujung jalur serta membasahi area di luar perakaran. Makalah ini merancang, memodelkan secara matematis, dan menguji simulasi fisika penuh Dual-Arm Mobile Robot berbasis ROS 2 Humble, Gazebo 11 (RTF = 1,00×), RViz2, dan Python untuk navigasi jalur terpendek adaptif dan penyiraman presisi kebun jeruk limau. Robot menggabungkan *differential drive*, algoritma Global Capacitated A\* berbasis Dynamic Programming (DP) eksak, sensor LiDAR 2D (`/scan`) dengan filter tepi jalan, rem darurat (`RECOVER_BACK`), dan *live replanning*, proyeksi pita jalur *visual-only* di Gazebo 11 (`path_visualizer.py`), serta dua lengan planar 2-DoF ber-*leveling wrist* berbasis *Inverse Kinematics* analitik (*elbow-up*) yang tersinkron `/joint_states` aktual ke zona akar (radius $0{,}5\text{--}0{,}8\text{ m}$, tinggi pohon $0{,}8\text{--}1{,}2\text{ m}$) tanpa mengenai batang. Uji *end-to-end* di Gazebo 11 dijalankan pada empat skenario (`3row`, `5row_full`, `5row_selective`, `5row_dynamic`) dengan total 56 observasi pohon, dilengkapi enam uji stres (`C1–C6`), tiga uji *edge-case* (`E1–E3`), dan 15 uji unit otomatis. Jarak tempuh turun $32{,}66\%\text{--}42{,}98\%$ dibanding *naive fixed sweep*, node ekspansi A\* turun $49{,}65\%\text{--}62{,}96\%$ dibanding Dijkstra, waktu hitung A\* maks $1{,}92\text{ ms}$, waktu *replan* rata-rata $0{,}48\text{ ms}$ (965 vs 1.955 node Dijkstra) tanpa tabrakan, galat *nozzle* aktual maks $0{,}89\text{ cm}$ (*wrist tilt* $0{,}00^\circ$), *manipulability* hingga $0{,}2020$, galat dosis maks $3{,}16\%$, jarak kering batang min $34{,}8\text{ cm}$, laju statis $20{,}24\text{--}22{,}95\text{ s/pohon}$, dan 15/15 uji unit lulus.**

***Kata Kunci—*Dual-Arm Mobile Robot, ROS 2, Gazebo 11, A\*, LiDAR 2D, *Live Replanning*, *Inverse Kinematics* 2-DoF, *Leveling Wrist*, Penyiraman Presisi.**

***Abstract—*Maintaining uniform water distribution across long, straight orchard rows—such as key lime plantations—remains challenging. Manual watering is slow and inconsistent, while long pipes or sprinklers suffer pressure drop and waste water outside the root zone. This paper presents the design, mathematical modeling, and full-physics simulation of a Dual-Arm Mobile Robot built on ROS 2 Humble, Gazebo 11 (RTF = 1.00×), RViz2, and Python for adaptive shortest-path navigation and precision irrigation. The robot combines a differential-drive base, Global Capacitated A\* routing via exact Dynamic Programming (DP), 2D LiDAR (`/scan`) perception with road-edge filtering, emergency braking (`RECOVER_BACK`), and live replanning, visual-only path ribbons in Gazebo 11 (`path_visualizer.py`), and dual planar 2-DoF arms with revolute leveling wrists synchronized to actual `/joint_states` targeting root zones ($0.5\text{--}0.8\text{ m}$ radius, $0.8\text{--}1.2\text{ m}$ tree height) without wetting trunks. End-to-end Gazebo 11 evaluations cover four scenarios (`3row`, `5row_full`, `5row_selective`, `5row_dynamic`) with 56 tree observations, six live stress tests (`C1–C6`), three integration edge-case tests (`E1–E3`), and 15 automated unit tests. Compared to a naive fixed sweep, travel distance drops $32.66\%\text{--}42.98\%$, A\* expands $49.65\%\text{--}62.96\%$ fewer nodes than Dijkstra, A\* leg computation stays under $1.92\text{ ms}$, and four live replans average $0.48\text{ ms}$ (965 vs 1,955 Dijkstra nodes) with zero collisions. Closed-loop `/joint_states` tracking achieves $0.89\text{ cm}$ max nozzle error ($0.00^\circ$ wrist tilt), manipulability up to $0.2020$, $34.8\text{ cm}$ min dry trunk clearance, $3.16\%$ max dosage error, $20.24\text{--}22.95\text{ s/tree}$ static throughput, and 15/15 passing unit tests.**

***Index Terms—*Dual-arm mobile robot, ROS 2, Gazebo 11, A\*, 2D LiDAR, live replanning, 2-DoF inverse kinematics, leveling wrist, precision irrigation.**

---

## I. PENDAHULUAN

### A. Latar Belakang

Kebun buah berjalur lurus panjang seperti jeruk limau menghadapi masalah keseragaman irigasi. Penyiraman manual memakan waktu dan sulit menjaga volume air tiap pohon tetap sama. Di sisi lain, instalasi pipa atau *sprinkler* panjang mengalami penurunan tekanan air dari pangkal ke ujung sehingga ujung baris mendapat air lebih sedikit. Metode itu juga membasahi area di luar zona akar, melembapkan pangkal batang, dan selang panjang yang melintang menghambat akses perawatan [7]. Tiap pohon jeruk limau membutuhkan sekitar $10\text{--}15\text{ L}$ air tepat di area akar (radius $0{,}5\text{--}0{,}8\text{ m}$) tanpa membasahi batang utama.

Robot pertanian dapat menyiram atau menyemprot secara selektif dengan takaran lebih terkendali dibanding metode seragam [4]–[6], [10]. Pada lorong tanaman yang rapi, *mobile robot* beroda dengan konfigurasi *dual-arm* mendukung kerja *goal-coordinated*: lengan kiri dan kanan menyiram dua baris pohon sekaligus tanpa perlu memutar sasis [11]. Robot juga membawa tangki sendiri sehingga koridor bebas selang panjang [7].

Kami merancang simulasi Dual-Arm Mobile Robot di ROS 2 Humble, Gazebo 11, dan Python [1], [9], [16], [17]. Simulasi didahulukan karena lebih dari separuh studi kendali robot bergerak pertanian diuji di simulator sebelum turun ke perangkat keras [8].

### B. Rumusan Masalah

1. Bagaimana merancang dan membandingkan algoritma **Global Capacitated A\*** (DP eksak dengan *soft centering cost*) terhadap **Dijkstra** dan *naive fixed sweep* pada kebun multi-koridor dengan penjadwalan isi ulang tangki?
2. Bagaimana mengintegrasikan persepsi **LiDAR 2D** (`/scan`) agar robot mampu mendeteksi rintangan dinamis mendadak (termasuk di tepi jalan dan jarak dekat), memicu rem darurat, serta melakukan *live replanning* A\* tanpa tabrakan?
3. Bagaimana menurunkan dan memvalidasi model kinematika maju, kinematika balik 2-DoF (*elbow-up*), sendi pergelangan *leveling*, serta manipulabilitas lengan agar galat *nozzle* aktual $\le 3{,}0\text{ cm}$ dan jarak kering batang $\ge 30\text{ cm}$?
4. Bagaimana mengintegrasikan seluruh modul pada ROS 2 Humble dan Gazebo 11 (`RTF = 1,00×`) menggunakan FSM berbasis *simulation clock* sehingga dosis VRI akurat ($\pm 5\%$) dan seluruh misi tuntas otonom?

### C. Tujuan dan Batasan Masalah

Tujuan penelitian ini adalah mengimplementasikan navigasi *Global Capacitated A\** multi-koridor, membuktikan *live replanning* berbasis LiDAR 2D (`/scan`), memodelkan dan memvalidasi kinerja engsel *dual-arm* 2-DoF ber-*leveling wrist* pada variasi tinggi pohon ($0{,}8;\; 1{,}0;\; 1{,}2\text{ m}$), serta menguji sistem penuh di Gazebo 11.

Batasan masalah: (1) seluruh pengujian dilakukan di simulasi Gazebo 11 dan RViz2 tanpa perangkat keras fisik; (2) peta statis koridor dan posisi pohon diketahui (*known map* 2D), tanpa kamera, OpenCV, *ArUco marker*, maupun *SLAM*; (3) rintangan dinamis dideteksi murni lewat `/scan` tanpa membaca data *ground truth*; dan (4) penyiraman memakai integrator katup solenoid virtual $20\text{ Hz}$ serta indikator kerucut semprot (tanpa dinamika fluida partikel).

### D. Pengembangan terhadap Proposal Awal

Selama pengerjaan dan bimbingan dosen, lingkup awal diperluas pada empat hal: (1) perluasan arena dari 3 ke 5 koridor ($18{,}0 \times 22{,}4\text{ m}$, 20 pohon) dengan satu *cross-aisle* tengah ($x = 9{,}00\text{ m}$) dan mode selektif kelembapan (`DRY`/`SKIP`); (2) penambahan sensor LiDAR 2D (`/scan`), filter tepi jalan `is_on_detectable_road`, rem darurat `RECOVER_BACK`, dan pita jalur *visual-only* (`path_visualizer.py`); (3) peningkatan lengan menjadi 6-sendi (*leveling wrist*), *non-crossing stow*, koreksi *delta timing* Gazebo, dan sinkronisasi `/joint_states`; serta (4) migrasi timer ke `/clock`, dinding keliling 4 sisi, uji penuh Gazebo 11 (`RTF = 1,00×`), uji stres (`C1–C6`), *edge-case* (`E1–E3`), dan 15 uji unit otomatis.

---

## II. TINJAUAN PUSTAKA

### A. *Metric Path Planning* (A\* dan Dijkstra)

*Metric path planning* memetakan lingkungan ke dalam *occupancy grid* dengan rintangan yang diinflasi sebesar radius keamanan robot (*C-space*) [1], [2]. Algoritma Dijkstra menjamin lintasan terpendek melalui biaya akumulasi $g(n)$, namun mengekspansi area ke segala arah secara seragam. Algoritma A\* dari Hart, Nilsson, dan Raphael [13] menambahkan heuristik *admissible* $h(n)$ ke biaya total $f(n) = g(n) + h(n)$. Pada grid ortogonal 4-arah, jarak Manhattan bersifat *admissible* dan *consistent*, sehingga menjamin rute optimal dengan ekspansi node jauh lebih sedikit.

### B. Penjadwalan Berkapasitas dan *Live Replanning* Berbasis LiDAR

Penjadwalan penyiraman multi-pohon dengan tangki terbatas menyerupai *Capacitated Vehicle Routing Problem* skala kecil [7]. Untuk jumlah *stop* moderat ($n \le 12$), *Dynamic Programming* (DP) *bitmask* menemukan urutan kunjungan dan titik *refill* optimal secara global. Ketika muncul rintangan mendadak (*dynamic obstacle*), perencana *offline* harus dilengkapi pembaruan peta lokal berbasis *laser scanner* 2D (LiDAR) yang memicu *replanning* A\* secara *real-time* [1], [2].

### C. Kinematika *Dual-Arm* 2-DoF dan *Leveling Wrist*

Model kinematika menghubungkan *Joint Space* $(\theta_1, \theta_2)$ dengan *Task Space* $(r, \Delta z)$ melalui *forward* dan *inverse kinematics* [1], [14], [15]. Manipulator planar 2-DoF cocok untuk penyemprotan koridor kebun karena analitik IK-nya ringkas dan stabil [3], [12]. Sendi pergelangan *leveling* 1-DoF menjaga *nozzle* selalu vertikal terhadap tanah, sedangkan indeks manipulabilitas $|\det \mathbf{J}| = L_1 L_2 |\sin\theta_2|$ memantau jarak terhadap singularitas [14], [15]. Pendekatan *dual-arm* memungkinkan pelayanan kiri-kanan simultan secara *goal-coordinated* [11].

### D. Irigasi Presisi (VRI), ROS 2, dan Posisi Penelitian

*Variable-Rate Irrigation* (VRI) menyesuaikan dosis air sesuai kelembapan tanah tiap pohon [5], [6], [10]. ROS 2 menyediakan arsitektur modular berbasis *node*, *topic*, dan *service* [9], [16], sedangkan Gazebo menangani fisika benda tegar, kontak roda, dan simulasi sinar LiDAR [17]. Makalah ini menyatukan rute global berkapasitas (A\* + DP), persepsi LiDAR 2D dengan rem darurat dan *live replanning*, manipulasi *dual-arm* 6-sendi tersinkron `/joint_states`, serta dosis VRI berbasis *sim-clock* dalam satu simulasi Gazebo 11 terpadu.

---

## III. ARSITEKTUR SISTEM, MODEL MATEMATIKA, DAN IMPLEMENTASI

### A. Gambaran Umum Sistem dan Modul ROS 2

Sistem terdiri atas empat blok utama (**Gambar 1**): masukan peta dan sensor, navigasi *mobile base*, kontrol *dual-arm*, serta eksekusi FSM dan *logging*. Pembagian tujuh modul Python (`rclpy`, format baris LF) dirangkum pada **Tabel I**.

![Gambar 1. Diagram blok arsitektur sistem Dual-Arm Mobile Robot berbasis ROS 2.](Gambar_1_Arsitektur_Sistem.png)

**TABEL I. BAGIAN SISTEM DAN FUNGSI NODE ROS 2.**

| Bagian Sistem | Modul / Berkas | Fungsi Utama pada Simulasi ROS 2 |
| :--- | :--- | :--- |
| Inti Rute & IK | `orchard_core.py` | VRI neraca air, FK/IK 2-DoF, *C-space*, A\* *tie-breaking*, Dijkstra, DP/*greedy*. |
| Navigasi A\* & LiDAR | `astar_nav.py` | *Sim-clock*, filter `/scan` tepi jalan, `RECOVER_BACK`, batas $3\times$ gagal *replan*, `/path_overlay`. |
| Manajemen Rintangan | `dynamic_obstacle_manager.py` | Memunculkan peti dinamis via `/spawn_entity` ke Gazebo dan penanda RViz2. |
| Visualisasi Rute | `path_visualizer.py` | Pita jalur aktif hijau, batal merah, *beacon* target di Gazebo (*visual-only*) dan RViz2. |
| Node Dual-Arm 2-DoF | `dual_arm_ik.py` | 6 sendi (*leveling wrist*), delta terkoreksi, menunggu `/joint_states` aktual. |
| Jembatan Kinematik | `sim_kinematic_bridge.py` | Kinematik $50\text{ Hz}$ dan *raycast* sintetis 2D `/scan` $10\text{ Hz}$ (mode ringan RViz2). |
| Node Dosis & Logger | `fsm_logger.py` | FSM *sim-clock*, *handshake* `WAIT_READY`, katup $20\text{ Hz}$, *auto-exit*, CSV/JSON/PNG. |

### B. Pemodelan Robot 6-Sendi, LiDAR 2D, dan Arena 3D

Paket `dual_arm_orchard` berjalan pada ROS 2 Humble (Ubuntu 22.04 WSL2) dengan Gazebo 11 (`real_time_update_rate = 500`, `max_step_size = 0,002 s`, `RTF = 1,00×`) dan RViz2 (`use_sim_time: True`) [9]. Spesifikasi fisik robot, LiDAR 2D, dan kedua arena berdinding keliling 4 sisi tercantum pada **Tabel II**, sedangkan tampilan arena lima koridor diperlihatkan pada **Gambar 2**.

**TABEL II. PARAMETER ROBOT, SENSOR LIDAR 2D, DAN ARENA SIMULASI.**

| Kategori | Parameter | Nilai |
| :--- | :--- | :--- |
| Sasis & Roda | Dimensi sasis (`P × L × T`) | `0,72 × 0,50 × 0,16 m` |
| | Diameter / jarak antar-roda | `0,22 m` / `0,54 m` |
| | Tinggi / kapasitas tangki | `0,34 m` (`60 L` virtual) |
| Lengan *Dual-Arm* | Offset bahu ($y_s$ / $z_s$) | `±0,25 m` / `0,56 m` |
| | Panjang ruas ($L_1$ / $L_2$) | `0,45 m` / `0,45 m` (maks `0,90 m`) |
| | Sudut kerucut *nozzle* penuh | `60°` (`±30°` dari vertikal) |
| Sensor LiDAR 2D | Posisi `lidar_link` | `[0,34; 0; 0,17] m` |
| | Sinar / FOV / rentang / laju | `121` / `±120°` / `0,22–4,50 m` / `10 Hz` |
| Arena `3row` | Luas / koridor / jalan vert. | `18,0 × 13,6 m` / `3` / `2` (`1,75; 16,25 m`) |
| | Pohon / rintangan / *refill* | `12` / `4` statis / `[1,75; 4,60] m` |
| Arena `5row_*` | Luas / koridor / jalan vert. | `18,0 × 22,4 m` / `5` / `3` (*cross-aisle* `9,0 m`) |
| | Pohon / rintangan / *refill* | `20` (`5ROW`) / `6` statis / `[1,75; 9,00] m` |
| Grid *C-Space* | Resolusi / radius inflasi | `0,25 m/sel` / `0,30 m` |

![Gambar 2. Arena 3D lima koridor (orchard_5corridors.world), 4 dinding keliling, peti dinamis magenta (dyn_obs_2), refill station, label Label_T01_5ROW..T20_5ROW, dan robot 6-sendi di Gazebo 11.](Gambar_3_Simulasi_Gazebo_3D.png)

### C. Navigasi Global Capacitated A\*, *Soft Centering Cost*, dan Persepsi LiDAR 2D

Robot memakai penggerak *differential drive* dalam tiga fase (`ROTATE_TO_WP → DRIVE_STRAIGHT → ALIGN_GOAL_YAW`) dengan toleransi henti posisi $< 1{,}5\text{ cm}$ (atau $< 3{,}5\text{ cm}$ *along-track*) dan sudut $< 0{,}012\text{ rad}$ ($0{,}69^\circ$). Setiap rintangan persegi panjang statis $B_j$ diinflasi menggunakan jarak Euclidean eksak:

$$d_{\text{rect}}(\mathbf{p}, B_j) \le r_{\text{inf}}, \qquad r_{\text{inf}} = 0{,}30\text{ m} \tag{1}$$

Rute statis dihitung pada grid ortogonal 4-arah memakai A\* dengan heuristik Manhattan dan *soft centering cost* berbasis jarak Chebyshev $d_\infty$ ke sel terhalang terdekat agar robot bertahan di tengah lorong selebar $1{,}26\text{ m}$:

$$f(n) = g(n) + h(n) \tag{2}$$

$$h(n) = |c_n - c_g| + |r_n - r_g| \tag{3}$$

$$g(n') = g(n) + 1 + c_{\text{soft}}(n'), \quad c_{\text{soft}} = \begin{cases} 0{,}80, & d_\infty = 1 \\ 0{,}25, & d_\infty = 2 \\ 0, & d_\infty \ge 3 \end{cases} \tag{4}$$

Efisiensi A\* diukur dari pengurangan node ekspansi dibanding Dijkstra ($h(n) = 0$), dengan *tie-breaking* ke nilai $g$ terbesar. Penjadwalan multi-pohon dan isi ulang tangki $60\text{ L}$ memakai DP eksak *bitmask* untuk $n \le 12$ (termasuk *refill* awal saat $k = 0$) dan *fallback greedy nearest-neighbor* untuk $n > 12$.

Untuk rintangan dinamis, node navigasi hanya berlangganan `/scan` (rentang $0{,}22\text{--}3{,}10\text{ m}$, $|\theta| \le 1{,}35\text{ rad}$, di luar sasis depan $0{,}46\text{ m}$). Setiap pantulan $\mathbf{p}_{\text{hit}}$ disaring oleh `is_on_detectable_road` agar peti di tepi jalan terdeteksi tanpa memicu *false positive* dinding statis:

$$\min_j\; d_{\text{rect}}(\mathbf{p}_{\text{hit}}, B_j) \ge m_{\text{stat}}, \qquad m_{\text{stat}} = 0{,}14\text{ m} \tag{5}$$

Pantulan jarak dekat ($< 0{,}85\text{ m}$) langsung ditandai pada 1 deteksi, sementara jarak jauh memakai filter 3 deteksi dengan inflasi $0{,}52\text{ m}$ dan proteksi sel robot (`protect_cell`). Bila jarak depan $< 0{,}65\text{ m}$, robot melakukan rem darurat lalu mundur `RECOVER_BACK` sejauh $0{,}40\text{ m}$ sebelum menghitung ulang rute A\* (batas $3\times$ gagal sebelum `FAILED`).

### D. Kontrol *Dual-Arm* 2-DoF, *Leveling Wrist*, dan Manipulabilitas

Skema geometri lengan planar 2-DoF dengan sendi pergelangan *leveling* diperlihatkan pada **Gambar 3**, sedangkan spesifikasi enam sendi URDF tercantum pada **Tabel III**.

![Gambar 3. Skema geometri kinematika lengan planar 2-DoF dengan leveling wrist pada bidang vertikal-lateral (ilustrasi pose umum elbow-up θ₁ = +24°, θ₂ = −74°, θw = +50° agar seluruh busur sudut dan tanda siku 90° nozzle terlihat jelas; pose stow non-crossing terlipat ke sisi −r di atas sasis).](Gambar_Geometri_DualArm_2DoF.png)

**TABEL III. SPESIFIKASI ENAM SENDI MANIPULATOR URDF.**

| Sendi (Kiri / Kanan) | Sumbu | Batas Sudut (rad) | Kec. Maks | Pose *Stow* (rad) |
| :--- | :---: | :---: | :---: | :---: |
| `*_shoulder_joint` | $+X$ | $[-2{,}00;\; +2{,}50]$ | $2{,}5\text{ rad/s}$ | $+1{,}500$ |
| `*_elbow_joint` | $+X$ | $[-2{,}80;\; +2{,}80]$ | $3{,}0\text{ rad/s}$ | $+2{,}780$ |
| `*_nozzle_joint` | $+X$ | $[-3{,}14;\; +3{,}14]$ | $4{,}0\text{ rad/s}$ | $+2{,}003$ |

Pada bidang bahu $(r, \Delta z)$ dengan $r = y_{\text{tgt}} - y_s$ dan $\Delta z = z_n - z_s$ ($L_1 = L_2 = 0{,}45\text{ m}$), *forward kinematics* (FK) dan *inverse kinematics* (IK) siku-atas (*elbow-up*, $\theta_2 < 0$) dirumuskan pada Persamaan (6)–(8):

$$r = L_1\cos\theta_1 + L_2\cos(\theta_1 + \theta_2), \quad \Delta z = L_1\sin\theta_1 + L_2\sin(\theta_1 + \theta_2) \tag{6}$$

$$\cos\theta_2 = \frac{r^2 + \Delta z^2 - L_1^2 - L_2^2}{2 L_1 L_2}, \qquad \theta_2 = -\arccos(\cos\theta_2) \tag{7}$$

$$\theta_1 = \operatorname{atan2}(\Delta z, r) - \operatorname{atan2}(L_2\sin\theta_2,\; L_1 + L_2\cos\theta_2) \tag{8}$$

Sendi pergelangan *leveling* dikompensasi otomatis oleh (9) agar *nozzle* selalu tegak lurus ke bawah ($-Z$, kemiringan $0^\circ$), sementara indeks manipulabilitas Jacobian (10) dan jarak kering aman batang ($r_{\text{batang}} = 0{,}08\text{ m}$, kerucut $60^\circ$) (11) dihitung oleh:

$$\theta_w = \operatorname{atan2}\!\big(\sin(-\theta_1 - \theta_2),\; \cos(-\theta_1 - \theta_2)\big) \tag{9}$$

$$w = |\det \mathbf{J}| = L_1 L_2 |\sin\theta_2| \tag{10}$$

$$d_{\text{kering}} = \|\mathbf{p}_{\text{nozzle}} - \mathbf{p}_{\text{batang}}\|_2 - r_{\text{batang}} - z_n\tan 30^\circ \tag{11}$$

Node `dual_arm_ik.py` mengirim trajektori delta $4 \times 0{,}20\text{ s} = 0{,}80\text{ s}$ ke `gazebo_ros_joint_pose_trajectory` lalu menunggu `/joint_states` aktual menetap ($\le 0{,}020\text{ rad}$ bahu/siku; $\le 0{,}050\text{ rad}$ *wrist*) sebelum menyiram (`SPRAYING`). Saat berpindah, lengan dilipat *non-crossing stow* (celah $18{,}65\text{ cm}$, $\ge 5\text{ cm}$ di atas tangki $60\text{ L}$).

### E. Alur Kerja FSM, Model Dosis VRI, Skenario, dan Kriteria Uji

Urutan misi diatur FSM berbasis `/clock` (**Gambar 4**), diawali *startup handshake* `WAIT_READY`, pengecekan sisa tangki plus margin $+0{,}35\text{ L}$, serta integrator katup solenoid virtual $20\text{ Hz}$ (*ramp-up* $0{,}08\text{ s}$, *shutoff lag* $0{,}05\text{ s}$).

![Gambar 4. Diagram alir operasional (FSM) Dual-Arm Mobile Robot.](Gambar_2_Flowchart_Sistem.png)

Kebutuhan air tiap pohon ($w_r = 0{,}35\text{ m}$, $Z_r = 0{,}25\text{ m}$, $\theta_{\text{tgt}} = 32{,}0\%$, $\eta = 0{,}90$) dihitung melalui Persamaan (12)–(14), sedangkan metrik galat posisi ($e_p$) dan galat dosis ($e_V$) dihitung lewat (15)–(16):

$$A_{\text{root}} = 2\pi R_{\text{akar}} w_r \tag{12}$$

$$d_{\text{def}} = \max\!\left(0,\; \frac{\theta_{\text{tgt}} - \theta_{\text{curr}}}{100}\, Z_r \cdot 1000\right) \tag{13}$$

$$V_{\text{req}} = \frac{A_{\text{root}} \cdot d_{\text{def}}}{\eta} \tag{14}$$

$$e_p = \|\mathbf{p}_{\text{nozzle,akt}} - \mathbf{p}_{\text{tgt}}\|_2 \tag{15}$$

$$e_V = \frac{|V_{\text{akt}} - V_{\text{req}}|}{V_{\text{req}}} \times 100\% \tag{16}$$

Empat skenario dijalankan *end-to-end* di Gazebo 11: `3row` (3 koridor, 12 pohon kering), `5row_full` (5 koridor + *cross-aisle*, 20 pohon kering), `5row_selective` (12 kering, 8 lembap `SKIP`: `T03, T04, T05, T09, T10, T12, T17, T18`), dan `5row_dynamic` (ditambah peti `dyn_obs_2` dan `dyn_obs_1`). Peluncuran: `ros2 launch dual_arm_orchard orchard_gazebo.launch.py scenario:=5row_dynamic rviz:=true show_paths:=true` (atau `orchard_rviz.launch.py` untuk mode kinematik). Kriteria keberhasilan (`K1–K6`) tercantum pada **Tabel IV**.

**TABEL IV. PARAMETER DAN KRITERIA KEBERHASILAN UJI (`K1–K6`).**

| Kode | Parameter Uji | Target Keberhasilan |
| :---: | :--- | :--- |
| `K1` | Efisiensi & adaptivitas A\* | Rute bebas tabrakan, hemat vs *naive*, lolos *detour*. |
| `K2` | Waktu hitung A\* & *replan* | Komputasi rute per segmen $< 50\text{ ms}$. |
| `K3` | Ketepatan *nozzle* (`/joint_states`) | Galat posisi $e_p \le 3{,}0\text{ cm}$; *wrist tilt* $\approx 0^\circ$. |
| `K4` | Keamanan pangkal batang | Jarak kering aman $d_{\text{kering}} \ge 30\text{ cm}$. |
| `K5` | Takaran air VRI virtual | Galat volume $e_V \le \pm 5\%$. |
| `K6` | Laju kerja skenario statis | Rata-rata $\le 24\text{ detik/pohon}$. |

---

## IV. HASIL PENGUJIAN DAN ANALISIS

### A. Perbandingan Empat Skenario End-to-End Gazebo 11

Keempat skenario tuntas *end-to-end* di Gazebo 11 (`avg_rtf = 0,997×–0,998×`, *exit code* 0 saat `auto_exit:=true`) tanpa tabrakan statis maupun dinamis (**Tabel V**).

**TABEL V. PERBANDINGAN KINERJA EMPAT SKENARIO END-TO-END GAZEBO 11 (RTF = 1,00×).**

| Metrik Evaluasi | `3row` | `5row_full` | `5row_selective` | `5row_dynamic` |
| :--- | ---: | ---: | ---: | ---: |
| Dimensi / Koridor / Jalan Vertikal | 18,0×13,6 m / 3 / 2 | 18,0×22,4 m / 5 / 3 | 18,0×22,4 m / 5 / 3 | 18,0×22,4 m / 5 / 3 |
| Pohon Aktif / *Skip* (Total) | 12 / 0 (12) | 20 / 0 (20) | 12 / 8 (20) | 12 / 8 (20) |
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
| Total Air / Maks / Galat Maks | 154,08 / 15,21† / 2,91% | 253,80 / 14,49 / 3,16% | 150,12 / 14,49 / 3,16% | 150,12 / 14,49 / 3,16% |
| Tabrakan (Statis / Dinamis) | **0** | **0** | **0** | **0** |

*\*Laju `5row_dynamic` 26,09 s/pohon karena dua detour menghindari peti dinamis; seluruh skenario statis memenuhi $\le 24\text{ s/pohon}$. †Pada `3row`, target tertinggi `T11` adalah $14{,}917\text{ L}$; ekor katup $20\text{ Hz}$ ($+0{,}29\text{ L}$) membuat volume aktual $15{,}21\text{ L}$ (galat $1{,}96\% \le \pm 5\%$). Skenario 5 koridor seluruhnya $\le 14{,}49\text{ L}$.*

![Gambar 5. Lintasan Global Capacitated A* skenario 3row (12/12 pohon, 2× refill, hemat 9,26% vs Local Fixed).](ros2_ws/src/dual_arm_orchard/results/scenarios/3row/fig_1_orchard_astar_trajectory.png)

![Gambar 6. Lintasan Global Capacitated A* skenario 5row_full (20/20 pohon, cross-aisle tengah, 4× refill).](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_full/fig_1_orchard_astar_trajectory.png)

![Gambar 7. Lintasan skenario 5row_selective di Gazebo 11 (12/20 pohon kering, 8 skip, 2× refill).](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_selective/fig_1_orchard_astar_trajectory.png)

Heuristik A\* makin terasa di peta bercabang: pengurangan node terhadap Dijkstra naik dari $49{,}65\%$ (`3row`) menjadi $59{,}74\%$ (`5row_full`) dan $62{,}96\%$ (`5row_selective`). Dari **Gambar 5** dan **Gambar 6**, *cross-aisle* tengah ($x = 9{,}00\text{ m}$) dipakai langsung untuk memotong antar-koridor dan melayani empat siklus *refill*. Pada `5row_selective` (**Gambar 7**), melewati delapan pohon lembap (`T03, T04, T05, T09, T10, T12, T17, T18`) sambil menghindari `obs_corr2_block` memangkas jarak $36{,}12\%$ dari `5row_full` ($157{,}26 \rightarrow 100{,}46\text{ m}$), mengurangi *refill* dari $4\times$ ke $2\times$, dan menghemat $42{,}98\%$ dibanding *naive fixed sweep*. Pada `3row`, DP menghemat $9{,}26\%$ dibanding *Local Fixed* ($83{,}34$ vs $91{,}84\text{ m}$) karena parit kiri-kanan tidak simetris.

### B. Telemetri Per Segmen, LiDAR 2D, dan *Live Replanning*

Skenario `5row_dynamic` menguji adaptivitas robot terhadap dua peti mendadak yang hanya dibaca lewat `/scan` (**Gambar 8**). Pada `L2`, `dyn_obs_2` di jalan barat $(1{,}75;\; 5{,}00)\text{ m}$ memicu dua *replan* ($0{,}28$ dan $0{,}43\text{ ms}$; total $+0{,}708\text{ ms}$) sehingga robot memutar lewat Koridor 1 → *cross-aisle* ($x = 9{,}00\text{ m}$) → Koridor 2 (*detour* akhir $15{,}05\text{ m}$; 226 vs 414 Dijkstra). Pada `L4`, `dyn_obs_1` di Koridor 2 $(7{,}14;\; 6{,}80)\text{ m}$ memicu dua *replan* ($0{,}28$ dan $0{,}92\text{ ms}$; total $+1{,}201\text{ ms}$) sehingga robot mundur ke jalan barat, naik ke Koridor 3, menyeberang ke timur ($x = 16{,}25\text{ m}$), lalu turun ke Koridor 2 (*detour* akhir $21{,}49\text{ m}$; 437 vs 763 Dijkstra).

![Gambar 8. Bukti live replanning A* berbasis LiDAR 2D pada skenario 5row_dynamic di Gazebo 11 (nol tabrakan).](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_dynamic/fig_1_orchard_astar_trajectory.png)

**TABEL VI. TELEMETRI NAVIGASI PER SEGMEN `5row_dynamic` (GAZEBO 11, RTF = 1,00×).**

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

Pada **Tabel VI**, selisih jarak rencana vs aktual di tujuh segmen tanpa rintangan baru (`L1, L3, L5–L9`) selalu $< 0{,}27\text{ m}$. Pada `L2` dan `L4`, jarak bertambah $+6{,}90\text{ m}$ dan $+11{,}00\text{ m}$ akibat *detour*. Waktu komputasi tertinggi hanya $1{,}605\text{ ms}$ pada `L4` (31× di bawah batas $50\text{ ms}$), dan node ekspansi *replan* turun $50{,}64\%$ dibanding Dijkstra ($965$ vs $1.955$). Pada uji stres Gazebo 11, `is_on_detectable_road` menangkap peti tepi jalan ($y \in [2{,}62;\; 3{,}06]\text{ m}$) dari jarak $1{,}72\text{ m}$, rem darurat `RECOVER_BACK` memundurkan robot $0{,}40\text{ m}$ saat peti jatuh tepat di depan sasis, dan `path_visualizer.py` menukar pita hijau aktif serta menampilkan pita merah batal tanpa mengganggu `/scan`.

### C. Respons Sendi Aktual (`/joint_states`), Presisi IK, dan Statistik Agregat (`n = 56`)

Rekaman langsung 490 sampel `/joint_states` dari Gazebo 11 saat robot melayani **`STOP_1`** secara *goal-coordinated* (lengan kiri `T02`, $H = 1{,}0\text{ m}$, bersamaan dengan lengan kanan `T01`, $H = 0{,}8\text{ m}$) ditampilkan pada **Gambar 9**. Pada panel (a), ketiga engsel lengan kiri bergerak melewati **Deploy (`0,70 s`) → Siram (`3,80 s`) → Stow (`0,60 s`)** dengan profil 4-langkah diskrit (`4 × 0,20 s`) dari `gazebo_ros_joint_pose_trajectory`, lalu mengunci tepat pada referensi IK ($\theta_1 = +9{,}80^\circ$, $\theta_2 = -85{,}76^\circ$, $\theta_w = +75{,}96^\circ$). Panel (b) memperlihatkan galat ujung *nozzle* kedua lengan selama fase siram berada jauh di bawah batas `3,0 cm` (rata-rata *steady*: kiri `0,58 cm`, kanan `0,55 cm`).

![Gambar 9. Respons sudut sendi aktual (/joint_states) di Gazebo 11 pada STOP_1: (a) sudut θ₁ bahu, θ₂ siku, dan θw wrist lengan kiri (T02, H = 1,0 m), serta (b) galat posisi ujung nozzle kedua lengan terhadap batas 3,0 cm.](Gambar_Respons_Sendi_DualArm.png)

Sinkronisasi `/joint_states` dan *leveling wrist* menjaga galat *nozzle* `5row_dynamic` di rata-rata $0{,}37\text{ cm}$ dan maks $0{,}75\text{ cm}$ (**Gambar 10**), dengan *lag* lengan saat katup membuka $0{,}00\text{--}0{,}01\text{ cm}$. **Tabel VII** merangkum seluruh 56 observasi pohon dari empat skenario Gazebo 11 (`3row`: 12, `5row_full`: 20, `5row_selective`: 12, `5row_dynamic`: 12).

![Gambar 10. Galat posisi nozzle aktual /joint_states (kiri) dan jarak kering aman ke batang (kanan) pada 5row_dynamic.](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_dynamic/fig_3_ik_rootzone_accuracy.png)

**TABEL VII. STATISTIK AGREGAT KINEMATIKA, MANIPULABILITY, DAN DOSIS PER TINGGI POHON (n = 56, GAZEBO 11).**

| Tinggi | n | Rentang $\theta_1$ (°) | Rentang $\theta_2$ (°) | $w$ Avg (Min) | IK Avg/Maks (cm) | *Wrist* | *Clearance* Min/Avg | Dosis (L) | Galat Avg/Maks |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 0,8 m | 21 | −1,57 s/d +0,90 | −65,66 s/d −57,91 | 0,1792 (0,1716) | 0,37 / 0,87 | **0,00°** | 34,8 / 36,8 cm | 10,17–11,97 | 1,86% / 3,16% |
| 1,0 m | 19 | +9,28 s/d +10,62 | −90,45 s/d −83,28 | **0,2020 (0,2011)** | 0,58 / 0,89 | **0,00°** | 43,5 / 45,6 cm | 11,97–13,77 | 1,66% / 2,71% |
| 1,2 m | 16 | +16,68 s/d +16,79 | −108,35 s/d −103,23 | 0,1950 (0,1922) | 0,42 / 0,69 | **0,00°** | 52,1 / 54,1 cm | 14,13–15,21 | 0,96% / 1,96% |

Seluruh 56 sampel jauh dari singularitas ($w \ge 0{,}1716$). Nilai $w$ tertinggi dicapai di $H = 1{,}0\text{ m}$ ($0{,}2020$, $99{,}8\%$ puncak teoretis $0{,}2025$ karena $\theta_2 \approx -90^\circ$). Kemiringan *wrist* tetap $0{,}00^\circ$ di ketiga tinggi tajuk, sementara jarak kering batang naik dari rata-rata $36{,}8\text{ cm}$ ($0{,}8\text{ m}$) menjadi $45{,}6\text{ cm}$ ($1{,}0\text{ m}$) dan $54{,}1\text{ cm}$ ($1{,}2\text{ m}$).

### D. Dosis VRI, Siklus Tangki, dan Validasi Stres/Unit

Pada `5row_dynamic` (**Gambar 11**), dosis aktual seluruhnya di bawah $15\text{ L}$ (maks $14{,}49\text{ L}$) dengan galat maks $3{,}16\%$. Rata-rata galat dosis lebih kecil pada pohon bervolume besar ($0{,}96\%$ di $1{,}2\text{ m}$ vs $1{,}86\%$ di $0{,}8\text{ m}$) karena ekor penutupan katup $20\text{ Hz}$ relatif konstan. Dua siklus *refill* menjaga sisa tangki $\ge 1{,}6\text{ L}$. Ringkasan kepatuhan target, uji stres (`C1–C6`), *edge-case* (`E1–E3`), dan 15/15 uji unit disajikan pada **Tabel VIII**.

![Gambar 11. Perbandingan dosis VRI target vs aktual (kiri) dan profil volume tangki 60 L (kanan) pada 5row_dynamic.](ros2_ws/src/dual_arm_orchard/results/scenarios/5row_dynamic/fig_4_vri_water_tank_cycle.png)

**TABEL VIII. RINGKASAN KEPATUHAN TARGET, UJI STRES, EDGE-CASE, DAN UJI UNIT.**

| Kriteria / ID Uji | Capaian Aktual Terukur | Status |
| :--- | :--- | :---: |
| `K1` Hemat vs *Naive Sweep* | 32,66%–42,98%; 4/4 *replan* sukses (0 tabrakan) | OK |
| `K2` Waktu A\* & *Replan* ($<50\text{ ms}$) | Maks 1,92 ms (*replan* avg 0,48 ms) | OK |
| `K3` Galat *Nozzle* & *Wrist* | Avg 0,36–0,54 cm; maks 0,89 cm; *tilt* 0,00° (`n=56`) | OK |
| `K4` Jarak Kering Batang ($\ge30\text{ cm}$) | Min 34,8 cm (`5row`: min 36,8 cm) | OK |
| `K5` Galat Dosis Air ($\le\pm5\%$) | Maks 3,16% (`5row` $\le 14{,}49\text{ L}$; `3row` $15{,}21\text{ L}$†) | OK |
| `K6` Laju Kerja Statis ($\le24\text{ s}$) | 20,24–22,95 s/pohon (`dynamic`: 26,09 s\*) | OK |
| `C1–C2` Stabilitas & `/joint_states` | `RTF=0,999×`; `T01: 0,36 cm`, `T02: 0,26 cm`, `0,0°` | OK |
| `C3–C4` Peti tengah & tepi jalan | 3× *replan* (`0,69 m`); tepi (`0,69 ms`, `1,72 m`) | OK |
| `C5–C6` Peti depan & *goal* dinding | Rem + mundur `0,40 m`; 1× `FAILED` bersih | OK |
| `E1–E3` *Edge-case* integrasi | 0 pohon (*exit* 0); tangki 5 L (`k=0`); *race* 3 s | OK |
| Uji Unit (`test_orchard_core.py`) | **15/15 lulus** (`clear`/`rebuild` dinamis, VRI, IK, DP) | OK |

### E. Keterbatasan dan Pengembangan Lanjutan

Empat aspek masih dapat disempurnakan: (1) pemanggilan ulang A\* dari awal saat *replan* dapat diganti **D\* Lite** untuk menghemat komputasi di peta besar; (2) kombinasi A\* dengan graf **Voronoi** memberi jarak aman koridor lebih lega; (3) profil gerak engsel 4-langkah (`4 × 0,20 s`) pada **Gambar 9(a)** dapat ditingkatkan ke **polinomial kuintik** agar kecepatan dan percepatan awal/akhir servo bernilai nol; dan (4) kontroler proporsional *differential drive* dapat ditingkatkan ke **PID**, diikuti frekuensi katup di atas $20\text{ Hz}$ untuk menekan ekor $+0{,}29\text{ L}$ pada `T11` serta uji prototipe fisik.

---

## V. KESIMPULAN

Simulasi fisika penuh Dual-Arm Mobile Robot di ROS 2 Humble dan Gazebo 11 (`RTF = 1,00×`) telah dirancang, dimodelkan secara matematis, dan diuji pada empat skenario (`3row`, `5row_full`, `5row_selective`, `5row_dynamic`). Jawaban atas keempat rumusan masalah:

1. **Global Capacitated A\*:** DP eksak dengan *soft centering cost* memangkas jarak $32{,}66\%\text{--}42{,}98\%$ dibanding *naive fixed sweep*, menghemat $9{,}26\%$ terhadap *Local Fixed* pada `3row`, dan mengurangi node ekspansi $49{,}65\%\text{--}62{,}96\%$ dibanding Dijkstra (maks $1{,}92\text{ ms}$).
2. **Persepsi LiDAR 2D & *Live Replanning*:** Filter tepi jalan `is_on_detectable_road` dan rem darurat `RECOVER_BACK` mendeteksi peti dinamis murni lewat `/scan`, menyelesaikan 4 *replan* rata-rata $0{,}48\text{ ms}$ (hemat $50{,}64\%$ node vs Dijkstra) tanpa tabrakan, disertai visualisasi `path_visualizer.py`.
3. **Kinematika & Engsel 6-Sendi:** Solusi analitik FK/IK *elbow-up*, *leveling wrist* $\theta_w$, dan sinkronisasi `/joint_states` pada 56 observasi pohon mencapai galat maks $0{,}75\text{--}0{,}89\text{ cm}$, kemiringan *wrist* $0{,}00^\circ$, *manipulability* hingga $0{,}2020$, dan jarak kering batang min $34{,}8\text{ cm}$.
4. **Integrasi ROS 2 / Gazebo 11 & VRI:** FSM berbasis *sim-clock* menuntaskan 4 skenario (`exit code = 0`), uji stres (`C1–C6`), *edge-case* (`E1–E3`), dan **15/15 uji unit lulus** dengan galat dosis maks $3{,}16\%$ serta laju statis $20{,}24\text{--}22{,}95\text{ s/pohon}$.

Pengembangan berikutnya difokuskan pada polinomial kuintik, D\* Lite, Voronoi, PID, dan prototipe fisik. Kode sumber lengkap tersedia pada repositori tim [18].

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
