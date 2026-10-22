# Simulasi Mobile Robot Berbasis Lomba ASV

Ini merupakan codebase untuk ujian tengah semester yang membuat simulasi
Gazebo dari robot mobile dengan aturan misi dan tata letak lapangan yang
terinspirasi dari perlombaan ASV. Tujuan utama proyek ini bukan membuat model
kapal ASV yang memiliki dinamika air, melainkan menguji navigasi otonom,
waypoint, imaging, docking, monitoring, dan fail-safe pada platform mobile
robot di arena yang serupa dengan arena lomba ASV.

Karena platform yang digunakan adalah robot beroda, simulasi ini menggunakan
ground plane dan model diff-drive. Istilah ASV pada nama package, script, dan
controller merujuk pada aturan serta skenario misi yang diadaptasi, bukan pada
representasi fisik kapal atau lingkungan air secara penuh.

Ke depannya, proyek ini juga diarahkan untuk dikembangkan menjadi robot mobile
nyata dan diuji pada lapangan fisik dengan rintangan serta urutan misi yang
serupa dengan arena ASV. Perlombaan ASV menjadi inspirasi utama dalam
merancang misi, tata letak lapangan, objek rintangan, imaging, docking, dan
keselamatan robot.

## World Gazebo

World lapangan tersedia di `worlds/asv_field.world` untuk Gazebo Harmonic
(Gazebo Sim). World ini memiliki ground plane berukuran panjang 60 m dan lebar
30 m. Gambar `images/gambar_lapangan.png` disimpan sebagai referensi tata letak,
tetapi tidak lagi dirender di world. Tanda lingkaran dibuat sebagai 46 bola
static, sedangkan enam tanda persegi panjang dibuat sebagai box static. Semua
objek memiliki collision dan diposisikan mengikuti skala gambar pada bidang.
Di sekeliling dua lapangan terdapat lima segmen tembok coklat: dua segmen
horizontal, dua dinding luar, dan satu dinding tengah yang dipakai bersama.
Garis hitam pada gambar adalah lintasan navigasi, bukan garis atau dinding fisik,
sehingga tidak dibuat sebagai geometri Gazebo. Waypoint default controller
mengikuti loop di lapangan kiri dari area dock dan kembali ke dock yang sama.
Lapangan kanan adalah layout cermin (x > 0) yang dipilih dengan parameter `field:=right`
(lihat bagian Lapangan kanan).

Jalankan dari root repository; runner akan memuat ROS 2 Jazzy dan konfigurasi
network lokalnya sendiri:

```bash
./scripts/run_asv_field.zsh
```

Runner ini menyiapkan konfigurasi ROS 2 dan Gazebo yang sama dengan runner
robot: discovery dibatasi ke localhost, sedangkan Gazebo memakai IP loopback dan
partition lokal agar tidak bergantung pada route multicast Cloudflare WARP.
Runner field dan runner robot masing-masing menyalakan simulator sendiri;
jalankan salah satunya saja.

## Robot ROS 2

Model mobile robot hasil migrasi berada di `ros2_ws/src/my_robot`. Model ini
memakai dua roda penggerak, dua caster, IMU, dan kamera yang menghadap ke depan.
Marker AprilTag/ArUco sudah dihapus dari model.

Build dan jalankan simulasi dengan runner standar dari root repository:

```zsh
./scripts/run_asv_robot.zsh
```

Runner mengatur environment yang sama untuk Cloudflare WARP, membangun package,
dan meluncurkan robot. Argumen tambahan diteruskan ke launch file, misalnya:

```zsh
./scripts/run_asv_robot.zsh --show-args
```

Jika `ros2 launch` menghasilkan error `invalid choice: 'launch'`, pasang ekstensi
launch ROS 2 terlebih dahulu:

```zsh
sudo apt update
sudo apt install ros-jazzy-ros2launch
```

Topic kamera yang tersedia adalah `/camera/image_raw` dan
`/camera/camera_info`. Robot menerima perintah gerak melalui `/cmd_vel`.
Eksperimen reinforcement learning dipisahkan di `reinforcement-learning/`.

World juga memuat kamera atas statis (`/top_camera/image_raw`, 1000x1000 px di
ketinggian 22 m di atas lapangan kiri) untuk analisis. Friction caster
dideklarasikan lewat `<gazebo reference>` di URDF karena blok `<surface>` di
dalam `<collision>` URDF diabaikan konverter; dengan friction default, caster
mengerem putaran sehingga yaw hanya ~35% dari perintah. `wheel_separation`
DiffDrive juga disamakan dengan geometri roda (0,136 m). Kapasitas baterai dinaikkan 10x:
plugin baterai memutus daya pada sekitar 223 detik simulasi dengan 2,5 Ah sehingga robot
membeku di tengah misi (terlihat seperti berhenti di depan bola).

Kontrol gerak aktif menggunakan pasangan bola merah-hijau dari kamera secara
langsung (`asv_pair_follower.py`); daftar waypoint dan gate G01-G10 tidak
menentukan target gerak. Pasangan yang valid harus lolos pemeriksaan geometri
(perbedaan jarak maksimal 1,0 m, posisi vertikal serasi, lebar mencukupi, rasio
diameter bola maksimal 1,5) dan bola merah harus berada di kiri bola hijau;
pasangan terbalik tidak pernah dilewati. Pasangan yang sedang diikuti
dipertahankan antar-frame, sehingga pasangan lain yang sedikit lebih dekat
tidak langsung merebut target.

Hukum kontrol memakai posisi bola di kerangka kamera: lateral = jarak * tan
(bearing), maju = jarak. Robot mengarah langsung ke titik tengah kedua bola.
Error arah difilter low-pass, dikurangi deadband lembut 0,02 rad, dan
dikalikan gain 1,88 (`pair_steering_gain`) sehingga `angular.z` kontinu tanpa lompatan. Kecepatan maju
turun sampai 35% saat error besar, tetapi tidak pernah berhenti selama pasangan
terlihat. Mengarah ke titik di depan titik tengah pada garis normal gate
("carrot") sudah dicoba dan dibuang: normal dihitung dari selisih dua estimasi
jarak sehingga terlalu noisy, dan di simulasi semua ukuran carrot memperburuk
pemusatan (lihat `sim_lab/README.md`).

Saat pasangan hilang robot tidak langsung berhenti:

- `COAST`: bila pasangan hilang pada jarak <= 2,85 m (`pair_pass_range`), robot
  lurus melewati gate karena kedua bola keluar dari FOV sekitar 1,5 m sebelum
  gate. Pasangan yang lebih jauh dari gate yang sedang dilewati (yaitu gate
  berikutnya) diabaikan sampai robot hampir mencapai bidang gate
  (`pair_exit_clearance`, -0,2 m); tanpa itu robot memotong tikungan gate saat ini.
  Robot tetap lurus sampai 0,5 m melewati bidang gate bila tidak ada pasangan baru.
  Bila hilang lebih jauh (dropout deteksi), steering terakhir dipertahankan dan
  dikurangi bertahap selama 0,8 detik.
- `SEARCH`: bila bola terdekat tidak punya pasangan di kamera (selisih jarak
  merah-hijau terdekat > 1 m), robot memutar di tempat ke arah pasangannya
  (hanya merah terdekat: putar kanan, hanya hijau terdekat: putar kiri) dan tidak
  maju. Bila tidak ada bola sama sekali, robot maju 1,5 m lalu menyapu di tempat
  (kiri, kanan, tengah, memakai heading odometri; arah pertama
  `search_turn_direction`, default kiri) dan mengulang.

Data deteksi yang lebih tua dari 0,6 detik dianggap hilang. Odometer stale,
timeout misi, dan pelanggaran geofence tetap memicu `FAIL_SAFE`. Mode dan
error kontrol tersedia di `/asv/monitoring` sebagai `follow_mode` dan
`pair_error`. Parameter yang dapat diatur: `pair_steering_gain`,
`pair_pass_range`, `pair_exit_clearance`, `search_turn_direction`,
`cruise_speed`, dan `max_angular_speed`.
Bila hanya satu bola terlihat (pasangannya belum), robot memutar di tempat ke arah bola yang hilang supaya tidak
maju buta ke arah satu bola. Dengan `route_guidance` (peta rute diketahui) ini hanya berlaku bila bola itu lebih dekat
dari `unmatched_turn_range` (3,0 m); lebih jauh, robot tetap melaju pelan mengikuti jalur rute sampai pasangan
terlihat. Tanpa aturan ini robot berhenti dan berputar kiri-kanan di tempat setiap kali bola pertama gate
berikutnya muncul sendirian dari jauh, terutama setelah G07 dan G03. A/B di simulasi (6 run per nilai, kedua
lapangan): perilaku lama berhenti rata-rata 3,9 s dengan 3,8 pembalikan arah per run (1,1 s setelah G07);
3,0 m berhenti 2,5 s tanpa pembalikan dan tanpa berhenti setelah G07, offset gate tidak berubah (rata-rata
maksimum 0,061 m dibanding 0,058 m). 2,0 m berhenti hanya 1,2 s tetapi offset naik (rata-rata 0,086 m, dua run
konfirmasi 0,15-0,19 m), dan 0 m (tidak pernah berputar) membuat robot gagal. Ukur dengan `sim_lab/pivots.py RUN`.
Default enam parameter (`cruise_speed` 0,77, `max_angular_speed` 1,24, `pair_steering_gain` 1,88,
`pair_pass_range` 2,85, `pair_exit_clearance` -0,2, `route_approach_distance` 4,04) adalah hasil tuning di
`sim_lab/tuning/` (`sim_lab/TUNING.md`): sekitar 30 detik lebih cepat dari nilai sebelumnya (0,55; 1,2; 1,6;
2,4; -0,1; 4,0), belum diuji di robot nyata. Kecepatan 0,77 m/s di simulasi RTF 0,75 belum tentu aman di
robot nyata; turunkan `cruise_speed` bila perlu.

Jarak antar-segmen lintasan (G03 ke G04 dan G07 ke G08, sekitar 9-10 m)
melebihi batas deteksi 5 m, sehingga pencarian murni visual berhenti di ujung
segmen. Menaikkan `max_ball_range_m` ke 12 m justru memperburuk (robot mengikuti
gate yang jauh dan melewati gate berikutnya). Untuk menjalankan seluruh lintasan
tersedia opsi `route_guidance:=true` (default mati, kontrol tetap murni visual):

- Peta gate G01-G10 hanya dipakai saat tidak ada pasangan terlihat. Robot mengejar titik
  di depannya sepanjang lintasan `robot -> titik masuk -> pra-pendekatan -> pusat gate`
  (pure pursuit, jarak pandang 1,8 m). Titik pra-pendekatan 4 m sebelum pusat gate dan titik
  masuk 2 m lagi di belakangnya pada garis tengah gate yang sama; sudut di titik masuk
  dibulatkan oleh jarak pandang, sehingga robot tiba sudah sejajar gate tanpa berhenti dan
  berputar di tempat (hanya target di belakang robot yang diputar di tempat). Perjalanan ke
  titik foto G11/G12 dan ke dock memakai cara yang sama. Target maju ketika robot (odometri)
  melewati bidang gate (`route_pass_margin` 0,3 m, `route_pass_lateral` 2,5 m). Setelah gate
  terakhir robot menjalankan misi box dan docking di bawah.
- Opsi ini memakai heading dari orientasi IMU (`use_imu_heading`, otomatis aktif
  bersama `route_guidance`) dan jarak dari odometri roda. Heading odometri roda
  menyimpang 0,2-0,3 rad dan posisi sampai beberapa meter setelah sapuan putar
  di tempat, sehingga progres rute macet dan geofence bisa salah memicu.
- Di simulasi: 6 dari 6 run lintasan penuh lulus 10/10 gate (offset maksimum
  0,13-0,26 m, tanpa sentuhan bola, selesai dalam sekitar 110 detik simulasi).

Cara menjalankan: `ros2 launch my_robot asv_gazebo.launch.py` lalu atur parameter
controller `route_guidance:=true`, atau di lab
`make lab-run NAME=x ARGS="--duration 260 --params route_guidance=true"`.

Setelah G10, dengan `route_guidance` dan `imaging_mission` (default aktif), robot
mengikuti jalur di gambar lapangan melewati dua box dan docking:

| Titik | Bentuk | Posisi | Apa yang dilakukan robot |
|---|---|---|---|
| G11 | titik foto | (-24,85; -11,00) | berhenti di selatan box biru, berputar menghadap utara ke box, pusatkan dengan vision, foto |
| G12 | titik foto | (-22,05; -10,00) | berhenti di utara box hijau, berputar menghadap selatan ke box, pusatkan dengan vision, foto |
| G13 | gate seperti G01-G10 | pusat (-5,34; -12,83) | menuju dock lewat titik pra-pendekatan 4 m sebelum pusat, lurus ke bola biru, berhenti 0,20 m di depan bola (x = -5,92) |

G11 adalah box biru dan G12 box hijau, mengikuti urutan robot mengunjunginya. G11 dan
G12 hanya titik berhenti untuk memotret, bukan gate. G13 didefinisikan dengan bentuk
yang sama seperti G01-G10 (`DOCK_GATE` di `asv_gate_checkpoint.py`: `red` kiri, `green`
kanan, `direction`): dua bola biru terluar di dock mengisi slot kiri dan kanan untuk robot
yang bergerak ke timur, sehingga pusat gate, titik pra-pendekatan, dan offset dari
garis tengah dihitung dengan rumus yang sama seperti gate lain.

Jalurnya turun di sisi barat, lewat selatan box biru, lewat utara box hijau, lalu
menyusuri bagian bawah ke dock. Foto disimpan oleh node vision di `photo_dir`
(default `~/asv_photos`, file mentah dan beranotasi serta `index.jsonl`), dan dilaporkan
di topic `/asv/imaging/photo`. Perintah foto dikirim ke `/asv/imaging/capture`. Box dikenali
dari blob persegi (isian >= 86%, bola sekitar 78%) dengan jarak dari tinggi box 0,6 m.
Pendekatan akhir ke G13 membidik tengah ketiga bola dengan vision bila ketiganya terlihat
dan mengingat arah itu; setelah bola terluar keluar dari FOV robot mempertahankan heading
tersebut (estimasi pose sudah melenceng beberapa desimeter saat itu). Robot berhenti di
titik berhenti (celah `dock_stop_gap` = 0,20 m dari bagian terluar bola ke bagian depan
robot; naikkan untuk berhenti lebih jauh) atau bila terblokir (posisi tidak maju saat maju).

### Lapangan kanan

Lapangan kanan (x > 0, cermin gambar sebelah kanan) dipilih dengan parameter `field`:

```bash
ros2 launch my_robot asv_gazebo.launch.py field:=right      # spawn (4,47; -11,0), kamera atas dan RViz ke kanan
make lab-run NAME=kanan ARGS="--field right --duration 300 --params route_guidance=true"
```

Tabel lapangan ada di `asv_field_layout.py` (gate G01-G10, dock, titik foto, box, posisi awal), semuanya
dibaca dari world file. Koordinat kanan bukan cermin persis kiri (selisih 0,1-0,3 m). Yang berbeda dari
lapangan kiri:

- Warna tertukar sisi: di lapangan kiri merah ada di kiri robot dan hijau di kanan, di lapangan kanan hijau di kiri
  dan merah di kanan. Parameter `left_color` di `PairFollower` dan `GateCheckpointTracker` (diturunkan dari
  `field`) menentukan pasangan yang boleh dilewati dan arah putar saat hanya satu bola terlihat.
- Rute berjalan sebaliknya: naik lewat G01-G03 di dekat dock, ke timur sepanjang G04-G07, turun lewat G08-G10 di
  sisi luar, memotret box biru (G11) dan hijau (G12), lalu ke barat ke dock (`direction` G13 = (-1, 0)).
  Titik berhenti dan jarak maju docking dihitung sepanjang arah dock (`dock_progress`), bukan lagi sumbu x.
- Di simulasi (full misi dengan `route_guidance`): 4 dari 4 run lapangan kanan lulus semua pemeriksaan
  (G01-G10 offset maksimum 0,05 m, foto G11/G12 terkonfirmasi, G13 berhenti 0,20 m di depan bola dengan offset
  -0,01 m, tanpa sentuhan bola, sekitar 190 detik simulasi), termasuk satu run yang mulai dari posisi dan
  arah yang digeser (4,9; -11,0; 1,40). Dua run lapangan kiri setelah perubahan ini juga lulus.
- Launch memindahkan kamera atas ke x=15 dan tampilan RViz ke lapangan kanan; `lab.sh run --field right` juga
  menganalisis dengan bola, box, dan dock lapangan kanan (`field` tersimpan di `meta.json`).

Rentang warna merah dipersempit ke hue 0-8 dan 170-179: dinding coklat (hue 14-15)
sebelumnya ikut masuk mask merah, dan lubang bundar di dinding di belakang bola
hijau terdeteksi sebagai bola merah palsu persis di posisi bola hijau. Follower
juga menolak pasangan yang lebar lateralnya di luar 0,9-3,2 m (lebar gate 1,8 m).

Lab simulasi headless dengan kamera atas dan analisis otomatis tersedia di
`sim_lab/` (lihat `sim_lab/README.md`).

Gate tracker masih memperbarui data diagnostik berdasarkan urutan gate kiri,
tetapi state `SEARCH`/`DRIVE`, waypoint, dan checkpoint-nya tidak lagi
mengendalikan gerak. Status diagnostik tersedia di `/asv/monitoring` melalui
`gate_state`, `gate_index`, dan `gate_event`; visualisasi juga tersedia di
`/asv/gate_debug`. Robot tidak otomatis berhenti setelah G10 dalam mode kontrol
visual ini.

Topic `/asv/gate_debug` dan dashboard `make python-gui` menampilkan referensi
posisi bola, estimasi posisi dari kamera, state FSM, dan overlay kandidat kamera.
Dashboard kamera menampilkan garis vertikal kuning di tengah frame sebagai
acuan sumbu target, jalur menuju midpoint gate, dan label `DETECTED BALL` untuk
bola dari pasangan terdekat yang dipilih controller. Bola merah di sisi kiri
dan hijau di sisi kanan ditampilkan dengan midpoint beserta koordinatnya.
Deteksi bola dibatasi ke estimasi jarak maksimal 5 m (`max_ball_range_m`);
estimasi ini berasal dari diameter bola dalam piksel dan diameter fisik yang
dikonfigurasi, bukan dari sensor depth. Siluet bola parsial kini diterima bila
dukungan tepi lingkarannya mencapai minimal 28% dari keliling.
World lapangan kiri dan kanan masing-masing memuat 10 pasangan gate merah-hijau.
Controller tetap memakai odometri untuk monitoring posisi, geofence, dan
fail-safe; IMU tersedia sebagai sensor simulasi tambahan tetapi bukan
prasyarat kontrol visual.

## RViz

```bash
make rviz        # robot + GUI Gazebo + RViz dengan rviz/asv.rviz
# atau: ros2 launch my_robot asv_gazebo.launch.py rviz:=true
```

Tampilan awal dipilih dengan `view` (atau `make rviz VIEW=...`); ketiganya juga tersimpan di panel Views dan
bisa dipilih dari RViz kapan saja:

| `view` | Tampilan | Gambar |
|---|---|---|
| `top` (default) | atas 2D (TopDownOrtho) | `images/rviz/rviz-G13.png` |
| `orbit` | 3D miring melihat seluruh lapangan (Orbit) | `images/rviz/rviz-3d-miring.png` |
| `follow` | 3D di belakang robot, mengikutinya (ThirdPersonFollower, frame `base_link`) | `images/rviz/rviz-3d-ikut-robot.png` |

`rviz:=true` menyalakan `asv_rviz_publisher` dan RViz dengan konfigurasi `rviz/asv.rviz`. Fixed frame
adalah `field` (koordinat world file, sama dengan tabel gate dan controller), tampilan dari atas.
Yang ditampilkan:

| Display | Topic | Isi |
|---|---|---|
| Lapangan G01-G13 dan box | `/asv/course_markers` | bola gate merah/hijau, titik tengah dan arah gate, titik foto G11/G12, gate dock G13 (bola biru) dan titik berhentinya, box biru/hijau/dock |
| Jalur rencana | `/asv/plan_path` | jalur yang sedang diikuti controller (poligon `masuk, pra-pendekatan, pusat gate`, titik foto, dock); kosong saat mengikuti pasangan bola dengan vision |
| Jejak estimasi controller | `/asv/path/estimated` | riwayat pose yang diyakini controller (heading IMU + jarak odometri roda) |
| Jejak odometri roda | `/asv/path/wheel_odom` | odometri roda mentah di frame lapangan; selisihnya dari jejak di atas adalah drift yang dibuang oleh heading IMU; mati secara default, centang di panel Displays untuk melihatnya |
| Pose robot, model robot, TF | `/asv/pose_estimate`, `/robot_description` | `field -> base_link` dari pose estimasi controller |
| Status | `/asv/status_marker` | teks di atas robot: langkah misi (mis. `G11:face`) dan mode (`TRACK`/`COAST`/`SEARCH`) |
| Kamera depan, Deteksi vision | `/camera/image_raw`, `/asv/vision/debug_image` | kamera dan bola/box yang dideteksi beserta jaraknya |
| Foto G11 dan G12 | `/asv/imaging/underwater_blue`, `/asv/imaging/surface_green` | foto box, Durability Transient Local |
| Kamera atas (mati) | `/top_camera/image_raw` | hanya simulasi, nyalakan bila perlu |

Gambar debug vision hanya dihitung bila ada yang berlangganan. Ground-truth simulasi tidak ditampilkan
(bridge Gazebo `Pose_V` ke ROS menghasilkan frame kosong; ground-truth hanya dipakai lab).

## Perintah Make

Dari root repository, tampilkan daftar target dengan `make` atau `make help`:

```bash
make build        # build package ROS 2 my_robot
make test         # jalankan semua unit test package ROS
make headless     # jalankan robot dengan Gazebo headless
make gazebo-gui   # jalankan robot dengan GUI Gazebo
make rviz         # robot + GUI Gazebo + RViz
make motion-test-gui # loop tes gerak + dashboard, hentikan dengan Ctrl+C
make python-gui   # jalankan dashboard monitor Python
make field        # world lapangan tanpa robot
```

`make headless`, `make gazebo-gui`, dan `make rviz` menerima variabel `FIELD=left|right` (lapangan, default
`left`) dan `ROUTE=true|false` (route guidance, default `true`: seluruh misi G01-G13; `false` = murni vision yang
berhenti di ujung segmen). `make rviz` juga menerima `VIEW=top|orbit|follow` (tampilan awal RViz). Contoh:
`make rviz FIELD=right VIEW=orbit`. Argumen yang sama ada di launch file: `field:=`, `route_guidance:=`, `view:=`.

Target `make lab-*` menjalankan lab simulasi di Docker yang merekam dan
menganalisis otomatis (`lab-build`, `lab-test`, `lab-run NAME=x ARGS="..."`, `lab-suite`,
`lab-analyze NAME=x`, `lab-stream`); `make headless` dan `make gazebo-gui` hanya menjalankan
simulasi tanpa merekam. `make lab-run` tidak mengaktifkan route guidance sendiri: beri
`ARGS="--params route_guidance=true"` untuk seluruh misi dan `--field right` untuk lapangan kanan.
`make lab-stream` selalu menjalankan seluruh misi. Detail di `sim_lab/README.md`. Daftar lengkap: `make help`.

`make headless` dan `make gazebo-gui` masing-masing membangun package sebelum
launch. Dashboard Python menampilkan kamera, odometri, status misi, dan jumlah
kandidat bola warna. Jalankan `make python-gui` di terminal kedua setelah
simulasi robot berjalan agar topiknya tersedia. Dashboard ini hanya untuk
monitoring dan tidak mengirim perintah gerak.

Di bawah kamera robot, dashboard punya dua section foto: **G11 Box biru (bawah permukaan)**
dan **G12 Box hijau (permukaan)**. Foto terakhir tiap box tampil bersama keterangan jam
pengambilan, apakah box terlihat, dan jaraknya; sebelum foto diambil tertulis "menunggu foto".
Node vision menerbitkan foto (sudah diberi kotak dan jarak) sebagai gambar ROS di
`/asv/imaging/underwater_blue` dan `/asv/imaging/surface_green` serta rekamannya (JSON) di
`.../info`, keduanya dengan QoS transient-local, sehingga dashboard yang dibuka setelah foto
diambil, bahkan di komputer lain, tetap menampilkannya tanpa membaca file.

`make motion-test-gui` menjalankan Gazebo tanpa mission controller dan
mengulang tes maju, mundur, putar kiri, lalu putar kanan. Setiap gerak
berlangsung 1 detik pada kecepatan 0,15 m/s atau 0,3 rad/s, dengan jeda
berhenti 0,25 detik. Dashboard dibuka otomatis dan menampilkan nama gerakan
serta perintahnya. Tekan Ctrl+C untuk menghentikan loop.

Target tambahan `make field` menjalankan world lapangan tanpa robot. Jalankan
hanya satu simulator pada satu waktu; jangan gabungkan target `field` dengan
`headless` atau `gazebo-gui`.

Jika GUI masih kosong setelah percobaan sebelumnya, jalankan kembali dengan
script yang sama:

```bash
./scripts/run_asv_field.zsh
```
