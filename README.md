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
mengikuti loop di lapangan kiri dari area dock dan kembali ke dock yang sama;
lapangan kanan merupakan layout cermin dan tidak dipilih oleh controller default.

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

Controller misi menavigasi gate merah-hijau G01-G10 sebagai target utama.
Sebelum pasangan terdeteksi, robot menuju titik staging 3,5 m di sisi masuk gate.
Jika pasangan belum ditemukan saat tiba, robot menyapu heading hingga ±180°
dari arah gate, lalu berbalik arah untuk mencari bola tanpa berhenti diam;
saat pasangan yang diharapkan terdeteksi,
robot mengarahkan diri ke titik tengahnya lalu melewati garis gate menuju titik
keluar. Urutan gate
referensi dari posisi bola di world adalah tiga gate pertama ke arah +Y, empat
gate baris atas ke arah -X, dan tiga gate luar ke arah -Y. Posisi odometri lokal
diikat ke pose spawn Gazebo untuk memperkirakan posisi world robot. Deteksi
pasangan yang sesuai menghentikan sapuan saat titik tengahnya berada di tengah
kamera, lalu masuk ke state `DRIVE`. Hanya ada dua mode kontrol gate:
`SEARCH` (menuju staging dan menyapu) dan `DRIVE` (menuju gate dan melintasinya).
checkpoint tetap dihitung secara terpisah saat robot melintasi garis gate di
dalam koridor yang ditentukan. Jika garis terlintasi di luar koridor, controller
berhenti. Jika hanya satu warna terlihat atau pasangan tidak cocok setelah gate
terkunci, controller tidak maju dan mencari ulang pasangan. Jika kedua bola
sama-sama keluar dari frame setelah gate dilewati, controller dapat
menuntaskan lintasan berdasarkan pose world.
Saat memilih bola, controller mengutamakan pasangan terdekat yang ukuran
lingkaran pikselnya serasi dan cocok dengan gate aktif; bola yang lebih jauh
tidak dipakai jika pasangan terdekat tidak cocok. Satu warna saja tidak pernah
dianggap sebagai pasangan gate.
Estimasi jarak merah dan hijau dalam pasangan valid harus berbeda maksimal
1,0 m.
Saat pasangan valid terlihat di `DRIVE`, pengendali fuzzy memakai bearing
titik tengah pasangan terhadap garis tengah kamera sebagai patokan kemudi
utama. Besarnya putaran meningkat saat pasangan semakin jauh dari tengah.
Hysteresis memakai batas masuk tengah 0,04 rad dan batas keluar 0,08 rad untuk
mengurangi koreksi bolak-balik akibat noise. Jika pasangan utama sementara
tidak terbaca, robot bergerak lurus hingga 2 detik untuk reacquisition; jika
belum valid kembali, robot berhenti. FSM gate tetap menentukan mode gerak;
sesudah semua gate selesai robot berhenti tanpa melanjutkan waypoint rute atau
tugas imaging.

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
Saat pasangan gate terdeteksi tetapi hijau berada di kiri garis tengah atau
merah di kanan, controller tetap di `SEARCH` dan berputar berlawanan arah
sapuan sampai kedua bola terdeteksi pada sisi yang benar.
Gerak menuju gate hanya dimulai setelah pasangan merah dan hijau sama-sama
terdeteksi serta cocok. Jika bola terdekat dari suatu warna tidak memiliki
kandidat warna lawan dalam selisih jarak maksimal 1,0 m, robot mencari pasangan
tanpa maju: bola merah terdekat memerintahkan putar kanan, sedangkan bola hijau
terdekat memerintahkan putar kiri. Posisi bola yang hilang tidak diperkirakan
dari koordinat gate.
Status misi dan checkpoint juga tersedia di `/asv/monitoring` melalui
`gate_state`, `gate_index`, dan `gate_event`; jumlah target default adalah 10
pasangan.
World lapangan kiri dan kanan masing-masing memuat 10 pasangan gate
merah-hijau. Controller default mengikuti rute lapangan kiri.
Navigasi controller menggunakan pose dan laju sudut dari `/odom`; IMU tersedia
sebagai sensor simulasi tambahan tetapi tidak menjadi prasyarat misi.
Untuk koreksi arah lebih dari `turn_in_place_threshold` (default 0,35 rad,
sekitar 20 derajat), controller memutar robot di tempat dengan kemudi
diferensial (`linear.x = 0` dan `angular.z` menuju target). Setelah error arah
turun di bawah ambang itu, robot melanjutkan bergerak maju sambil mengoreksi
arah. Jika target tepat di belakang robot, controller memilih putaran kiri
agar arah pencarian tetap konsisten dengan posisi gate merah pada lintasan kiri.

## Perintah Make

Dari root repository, tampilkan daftar target dengan `make` atau `make help`:

```bash
make build        # build package ROS 2 my_robot
make test         # jalankan unit test package ROS
make headless     # jalankan robot dengan Gazebo headless
make gazebo-gui   # jalankan robot dengan GUI Gazebo
make motion-test-gui # loop tes gerak + dashboard, hentikan dengan Ctrl+C
make python-gui   # jalankan dashboard monitor Python
```

`make headless` dan `make gazebo-gui` masing-masing membangun package sebelum
launch. Dashboard Python menampilkan kamera, odometri, status misi, dan jumlah
kandidat bola warna. Jalankan `make python-gui` di terminal kedua setelah
simulasi robot berjalan agar topiknya tersedia. Dashboard ini hanya untuk
monitoring dan tidak mengirim perintah gerak.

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
