# Spesifikasi Teknis, Dimensi Fisik, dan Perhitungan Matematis Simulasi ROS 2

Dokumen ini merangkum arsitektur final sistem simulasi **Dual-Arm Mobile Robot** berbasis **ROS 2 Humble + Gazebo 11 + RViz2 + Python** pada `Tubes Robot/ros2_ws/src/dual_arm_orchard/`, selaras dengan acuan mutakhir di [Laporan_Akhir_Paper_Tubes.md](../Tubes%20Robot/Laporan_Akhir_Paper_Tubes.md) dan [RINGKASAN_TRANSISI_DAN_HANDOFF.md](RINGKASAN_TRANSISI_DAN_HANDOFF.md).

---

## 1. Spesifikasi Ukuran Fisik Robot, Tangki, Lengan, dan Arena Kebun

Seluruh komponen 3D dibangun menggunakan mesh STL prosedural (`scripts/generate_meshes.py`, 11 file `.stl` di `meshes/`) yang dimensi fisiknya disinkronkan $1:1$ antara `config/orchard_map.yaml`, `urdf/dual_arm_robot.urdf`, dan `worlds/orchard_3corridors.world`.

| Komponen Sistem | Parameter & Ukuran Fisik Detail | Keterangan Teknis |
| :--- | :--- | :--- |
| **Chassis UGV** | $0{,}72\text{ m (P)} \times 0{,}46\text{ m (L)} \times 0{,}14\text{ m (T)}$, massa $22{,}0\text{ kg}$ | Bumper depan-belakang miring, *fender* roda, dan gantry bahu terintegrasi (`chassis_body.stl`). |
| **Penggerak *Differential Drive*** | 2 roda *lugged* $\varnothing\,0{,}22\text{ m}$ (lebar $0{,}065\text{ m}$), jarak antar-roda $W = 0{,}54\text{ m}$ | Ditopang 2 *caster* rendah gesekan ($\varnothing\,0{,}11\text{ m}$, $\mu = 0{,}001$) di depan & belakang. |
| **Tangki Air Virtual (`tank_link`)** | $0{,}50\text{ m} \times 0{,}38\text{ m} \times 0{,}34\text{ m}$ (volume kotor $64{,}6\text{ L}$, **kapasitas pakai $60{,}0\text{ L}$**) | Link terpisah berwarna biru dengan tulang penguat & kaca ukur level (`ribbed_tank.stl`). |
| **Lengan *Dual-Arm* 2-DoF** | $L_1 = 0{,}45\text{ m}$, $L_2 = 0{,}45\text{ m}$ (jangkauan maks $0{,}90\text{ m}$), posisi bahu $y = \pm 0{,}25\text{ m}$, $z = 0{,}56\text{ m}$ | Menjangkau melewati pembatas jalan (*curb* $\pm 0{,}63\text{ m}$) menuju zona akar pohon di bedengan hijau ($y_{\text{corr}} \pm 1{,}45\text{ m}$). |
| **Nozzle Semprot** | Kepala *flat-fan* sudut semprot penuh $60^\circ$ ($\alpha_{\text{half}} = 30^\circ$) | Dipasang menghadap $-Z$ di ujung *forearm* (`spray_nozzle.stl`). |
| **Arena 3 Koridor & Jalan Khusus** | $18{,}0\text{ m} \times 13{,}6\text{ m}$, resolusi grid $0{,}25\text{ m}$ ($72 \times 54$ sel), $C$-space inflation $0{,}30\text{ m}$ | 3 jalur jalan khusus lebar $1{,}26\text{ m}$ ($y = 2{,}40;\;6{,}80;\;11{,}20\text{ m}$) dengan pembatas *curb*, 2 *headland* ($x = 1{,}75;\;16{,}25\text{ m}$), 4 rintangan statis, 1 *Refill Silo* $(1{,}75;\;4{,}60\text{ m})$, dan 12 pohon jeruk limau di dalam bedengan rumput (tanpa halangan cincin di badan jalan). |

---

## 2. Perhitungan Kebutuhan Air Agronomis per Pohon (*Variable-Rate Irrigation*)

Kebutuhan volume air tiap pohon dihitung dari keseimbangan air tanah pada **pita zona perakaran (*root-zone annulus*)**:

$$A_{\text{root},i} = 2 \pi R_{\text{root},i} w_r$$

$$d_{\text{def},i} = \left(\frac{\theta_{\text{target}} - \theta_{\text{curr},i}}{100}\right) Z_r \cdot 1000 \quad [\text{mm}]$$

$$V_{\text{req},i} = \frac{A_{\text{root},i}\,d_{\text{def},i}}{\eta_{\text{app}}} \quad [\text{Liter}]$$

dengan lebar pita akar $w_r = 0{,}35\text{ m}$, kedalaman perakaran aktif $Z_r = 0{,}25\text{ m}$, kelembaban tanah target $\theta_{\text{target}} = 32{,}0\%$, dan efisiensi aplikasi *low-drift* di bawah tajuk $\eta_{\text{app}} = 0{,}90$ ($1\text{ m}^2 \times 1\text{ mm} = 1\text{ L}$).

### Tabel Parameter & Hasil Uji 12 Pohon (Data Aktual Simulasi Gazebo 3D)

| Pohon | Koridor | $H$ (m) | $R_{\text{root}}$ (m) | $A_{\text{root}}$ ($\text{m}^2$) | $\theta_{\text{curr}}$ (%) | $d_{\text{def}}$ (mm) | $V_{\text{req}}$ (L) | $V_{\text{aktual}}$ (L) | Galat Dosis (%) | $(\theta_1, \theta_2)$ ($^\circ$) | $W = |\det J|$ | Galat IK (cm) | Jarak Kering Batang (cm) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `T01` | 1 | 0,80 | 0,52 | 1,1435 | 28,8 | 8,00 | 10,165 | 10,298 | 1,31 | $(-1{,}35,\;-58{,}58)$ | 0,1728 | 0,421 | 34,8 |
| `T02` | 1 | 1,00 | 0,64 | 1,4074 | 28,8 | 8,00 | 12,511 | 12,665 | 1,23 | $(9{,}41,\;-83{,}87)$ | 0,2013 | 1,964 | 44,5 |
| `T03` | 1 | 1,20 | 0,75 | 1,6493 | 28,8 | 8,00 | 14,661 | 14,818 | 1,07 | $(16{,}76,\;-104{,}89)$ | 0,1957 | 0,761 | 53,2 |
| `T04` | 1 | 1,00 | 0,66 | 1,4514 | 28,7 | 8,25 | 13,305 | 13,310 | 0,04 | $(10{,}07,\;-87{,}19)$ | 0,2023 | 2,149 | 46,5 |
| `T05` | 2 | 0,80 | 0,55 | 1,2095 | 28,9 | 7,75 | 10,415 | 10,511 | 0,92 | $(0{,}24,\;-63{,}50)$ | 0,1812 | 1,632 | 37,8 |
| `T06` | 2 | 1,00 | 0,63 | 1,3854 | 28,9 | 7,75 | 11,930 | 12,024 | 0,79 | $(9{,}30,\;-83{,}39)$ | 0,2012 | 0,405 | 43,5 |
| `T07` | 2 | 0,80 | 0,54 | 1,1875 | 28,7 | 8,25 | 10,886 | 10,943 | 0,52 | $(-0{,}51,\;-61{,}14)$ | 0,1773 | 2,068 | 36,8 |
| `T08` | 2 | 1,20 | 0,77 | 1,6933 | 28,9 | 7,75 | 14,581 | 14,607 | 0,18 | $(16{,}79,\;-107{,}40)$ | 0,1932 | 0,971 | 55,2 |
| `T09` | 3 | 1,20 | 0,78 | 1,7153 | 29,0 | 7,50 | 14,294 | 14,388 | 0,66 | $(16{,}77,\;-108{,}39)$ | 0,1922 | 0,277 | 56,1 |
| `T10` | 3 | 0,80 | 0,56 | 1,2315 | 28,6 | 8,50 | 11,631 | 11,636 | 0,04 | $(0{,}88,\;-65{,}60)$ | 0,1844 | 2,493 | 38,9 |
| `T11` | 3 | 1,20 | 0,74 | 1,6273 | 28,7 | 8,25 | 14,917 | 15,031 | 0,76 | $(16{,}66,\;-102{,}92)$ | 0,1974 | 0,919 | 52,2 |
| `T12` | 3 | 1,00 | 0,68 | 1,4954 | 28,9 | 7,75 | 12,877 | 12,879 | 0,02 | $(10{,}67,\;-90{,}80)$ | 0,2025 | 0,810 | 48,5 |

Total kebutuhan air teoritis 12 pohon adalah $152{,}17\text{ L}$ (total tersalur aktual $153{,}11\text{ L}$). Dengan kapasitas tangki $60{,}0\text{ L}$, jumlah *refill* minimum secara matematis adalah $\lceil 152{,}17 / 60 \rceil - 1 = 2$ kali perjalanan *refill*.

---

## 3. Integrasi Aliran Katup Solenoid *Closed-Loop* (20 Hz)

Setiap lengan mengendalikan katup solenoid secara independen dengan laju nominal $Q_{\text{nom}} = 3{,}6\text{ L/s}$, waktu buka linear $t_{\text{ramp}} = 0{,}08\text{ s}$, dan waktu tutup sisa $t_{\text{lag}} = 0{,}05\text{ s}$ pada loop kontrol $20\text{ Hz}$ ($\Delta t = 0{,}05\text{ s}$):

$$Q(t) = Q_{\text{nom}} \min\!\left(1,\;\frac{t}{t_{\text{ramp}}}\right), \qquad V(t_k) = \sum_{j=1}^{k} Q(t_j)\,\Delta t$$

Katup diperintahkan menutup ketika volume terintegrasi ditambah prediksi ekor penutupan $V_{\text{tail}} = \frac{1}{2} Q(t_k)\,t_{\text{lag}}$ mencapai $V_{\text{req},i}$. Galat takaran maksimum aktual di simulasi adalah **$1{,}31\%$** (jauh di bawah batas target $\pm 5\%$).

---

## 4. Kinematika Balik (*Inverse Kinematics*) 2-DoF ke Zona Akar & Jarak Aman Batang

Karena pohon ditanam di bedengan pada $y_{\text{corr}} \pm 1{,}45\text{ m}$ dan tepi jalan berada di $\pm 0{,}63\text{ m}$, target zona akar ($1{,}45 - R_{\text{root}} \in [0{,}67;\;0{,}93]\text{ m}$ dari tengah jalan) berada di luar *curb* jalan dan seluruhnya masuk dalam jangkauan lengan $0{,}90\text{ m}$ ($r_{\text{shoulder}} \in [0{,}42;\;0{,}68]\text{ m}$, $d \in [0{,}53;\;0{,}79]\text{ m}$). Ketinggian nozzle disetel tepat di bawah tajuk ($z_{\text{nozzle}} = 0{,}16 / 0{,}20 / 0{,}24\text{ m}$).

Dari pose aktual robot $(x_r, y_r, \psi_r)$ pada `/odom`, koordinat target zona akar pada bidang bahu lengan $(r, \Delta z)$ dihitung sebagai:

$$r = \left|\, -\sin\psi_r (x_{\text{target}} - x_r) + \cos\psi_r (y_{\text{target}} - y_r) \,\right| - y_{\text{shoulder}}, \qquad \Delta z = z_{\text{nozzle}} - z_{\text{shoulder}}$$

Menggunakan konfigurasi **Elbow-Up** ($\theta_2 < 0$):

$$\cos\theta_2 = \frac{r^2 + \Delta z^2 - L_1^2 - L_2^2}{2 L_1 L_2}, \qquad \theta_2 = -\arccos(\cos\theta_2)$$

$$\theta_1 = \operatorname{atan2}(\Delta z, r) - \operatorname{atan2}\!\big(L_2 \sin\theta_2,\; L_1 + L_2 \cos\theta_2\big)$$

Indeks *manipulability* $W = L_1 L_2 |\sin\theta_2|$ terjaga di rentang $0{,}173\text{--}0{,}203$ (bebas singularitas). Radius jejak basah (*spray footprint*) di tanah adalah $r_{\text{cone}} = z_{\text{nozzle}} \tan 30^\circ \in [9{,}24;\;13{,}86]\text{ cm}$, sehingga jarak kering ke permukaan batang ($r_{\text{trunk}} = 0{,}08\text{ m}$) adalah:

$$d_{\text{dry}} = \|\mathbf{p}_{\text{nozzle},xy} - \mathbf{p}_{\text{trunk},xy}\| - r_{\text{trunk}} - r_{\text{cone}} \ge 34{,}8\text{ cm}$$

---

## 5. Optimasi Rute Global & Navigasi *Zero-Spin Road-Following*

1. **Grid $C$-Space Ortogonal:** Peta $72 \times 54$ ($0{,}25\text{ m/sel}$) diinflasi $0{,}30\text{ m}$ dan direncanakan dengan **A\* 4-arah ortogonal** serta penalti tepi jalan ($+0{,}80$ / $+0{,}25$), sehingga lintasan berjalan lurus tepat di tengah badan jalan khusus dan berbelok siku $90^\circ$ di persimpangan *headland*.
2. **Global Capacitated Pareto DP (`optimize_capacitated_route`):**
   - Urutan optimal yang dihasilkan: `STOP_3 -> STOP_2 -> STOP_1 -> REFILL -> STOP_6 -> STOP_5 -> STOP_4 -> REFILL -> STOP_9 -> STOP_8 -> STOP_7`.
   - Pada akhir Koridor 1, robot memilih mundur berurutan menuju `STOP_1` agar perjalanan ke `REFILL` hanya $5{,}14\text{ m}$ (alih-alih $12\text{ m}$), lalu melewati *headland* timur menuju Koridor 3 karena `obs_west_trench` memblokir *headland* barat.
3. **Kontroler *Zero-Spin Road-Following* (`astar_nav.py`):** Mesin status `ROTATE_TO_WP` $\rightarrow$ `DRIVE_STRAIGHT` $\rightarrow$ `ALIGN_GOAL_YAW` dengan *hysteresis* sudut dan proyeksi *along-track* mencegah *overshoot* memutar di ujung segmen.

### Ringkasan Hasil Uji Terverifikasi Gazebo 11 (`RTF = 1,00×`, 4 Skenario)

| Skenario | Pohon (Aktif/Skip) | Waktu Sim (s) | Laju (s/pohon) | Trail (m) | Hemat vs Naive | Node A\* vs Dijkstra | Galat IK Maks (cm) | *Wrist Tilt* | Galat Dosis Maks | Replan | Tabrakan |
| :--- | :---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :---: | :---: |
| **`3row`** | 12 / 0 | 243,30 | 20,28 | 81,96 | 36,07% | 1.088 vs 2.161 (−49,65%) | 0,84 | 0,00° | 2,91% | 0 | 0 |
| **`5row_full`** | 20 / 0 | 404,70 | 20,24 | 157,26 | 38,23% | 3.233 vs 8.031 (−59,74%) | 0,89 | 0,00° | 3,16% | 0 | 0 |
| **`5row_selective`** | 12 / 8 | 275,40 | 22,95 | 100,46 | 42,98% | 1.965 vs 5.305 (−62,96%) | 0,75 | 0,00° | 3,16% | 0 | 0 |
| **`5row_dynamic`** | 12 / 8 | 313,10 | 26,09* | 118,65 | 32,66% | 1.965 vs 5.305 (−62,96%) | 0,75 | 0,00° | 3,16% | 4 (0,48 ms) | 0 |

*\*Kenaikan waktu per pohon pada `5row_dynamic` berasal dari 2 detour penuh menghindari `dyn_obs_1` dan `dyn_obs_2` lewat LiDAR 2D `/scan` (node replan: 965 A\* vs 1.955 Dijkstra).*

### Spesifikasi Tambahan Pasca-Audit (29 Desember 2026)
- **Leveling Wrist (6 Sendi URDF):** `left_nozzle_joint` & `right_nozzle_joint` tipe `revolute` menjaga sumbu semprot tegak lurus $-Z$ ($0{,}00^\circ$ deviasi).
- **Sinkronisasi `/joint_states`:** `dual_arm_ik.py` menunggu sendi aktual tiba ($\le 0{,}020\text{ rad}$) sebelum menyemprot (`lag = 0,00–0,01 cm`) dan menghitung galat FK dari posisi aktual.
- **Pose *Non-Crossing Stow*:** $\theta_1 = 1{,}50\text{ rad}$, $\theta_2 = 2{,}78\text{ rad}$, celah antar-ujung $18{,}65\text{ cm}$, tinggi $5\text{ cm}$ di atas tangki $60\text{ L}$.
- **ROS 2 *Sim-Clock* & `RTF = 1,00×`:** `real_time_update_rate = 500`, `max_step_size = 0,002 s`; seluruh timer FSM, navigasi, dan katup solenoid 20 Hz memakai `self.get_clock().now()`.
- **LiDAR *Road-Edge* & Rem Darurat:** `is_on_detectable_road(static_margin=0.14)`, filter *self-hit* $0{,}46\text{ m}$, rem darurat $< 0{,}65\text{ m}$ + `RECOVER_BACK` $0{,}40\text{ m}$.
- **Baseline *Naive Fixed Sweep* Bersih:** Pengali buatan `* 1.08` telah dihapus; seluruh penghematan dihitung murni.

Seluruh grafik hasil uji tersimpan pada `Tubes Robot/ros2_ws/src/dual_arm_orchard/results/` (`scenarios/3row/`, `5row_full/`, `5row_selective/`, `5row_dynamic/`).
