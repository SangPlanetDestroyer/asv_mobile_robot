# Simulation lab

Lingkungan untuk menjalankan simulasi Gazebo secara headless, merekam data
ground-truth, lalu menganalisis apakah robot benar-benar melewati tengah
pasangan bola merah-hijau. Semua berjalan di Docker (ROS 2 Jazzy + Gazebo
Harmonic), sehingga tidak perlu memasang ROS di host.

## Kamera atas

World `worlds/asv_field.world` (dan salinan paket di
`ros2_ws/src/my_robot/worlds/`) memuat model `top_camera`: kamera statis 1000x1000
px di ketinggian 22 m di atas lapangan kiri (pusat x=-15, y=0), FOV 1,2 rad,
4 Hz. Gambar: kanan = +x, atas = +y. Topic ROS: `/top_camera/image_raw`. Dengan `field:=right`
(`lab.sh run --field right`) launch memindahkan kamera ini ke x=15, di atas lapangan kanan.
Pose ground-truth robot dibaca recorder langsung dari transport Gazebo
(`/world/asv_field/dynamic_pose/info`); bridge ROS untuk `Pose_V` menghasilkan frame kosong.

## Pemakaian

Lewat make: `make lab-build`, `make lab-run NAME=x ARGS="--duration 120"`,
`make lab-suite`, `make lab-analyze NAME=x GATES=G04-G07`, `make lab-test`,
`make lab-stream`. Langsung lewat skrip:

```bash
sim_lab/lab.sh build                 # sekali; BASE_IMAGE=<image ROS lokal> untuk offline
sim_lab/lab.sh run baseline --duration 300
sim_lab/lab.sh run offset --spawn -4.0 -11.0 1.7 --duration 120
sim_lab/lab.sh run full --duration 260 --params route_guidance=true   # seluruh lintasan
sim_lab/lab.sh run kanan --field right --duration 300 --params route_guidance=true   # lapangan kanan
sim_lab/lab.sh analyze baseline      # ulangi analisis tanpa simulasi
sim_lab/lab.sh test                  # unit test paket di container
sim_lab/lab.sh gui-snapshot full     # render dashboard Python dengan foto box dari run `full` (tangkapan layar)
```

Opsi `lab.sh run`: `--duration S`, `--field left|right` (lapangan; posisi awal default mengikutinya),
`--spawn X Y YAW`, `--gates A-B` (hanya gate itu yang
wajib dilewati), `--params K=V,...` (parameter controller), `--vision-params K=V,...`
(parameter node vision), `--stream [PORT]`, `--plant`, `--urdf-sed EXPR`, `--gpu`/`--cpu`.

Hasil ada di `sim_lab/runs/<nama>/` (tidak di-commit):

| File | Isi |
|---|---|
| `report.md`, `summary.json` | verdict PASS/FAIL, tabel gate, metrik gerak |
| `top.mp4`, `top_final.png` | video dan frame akhir kamera atas dengan jejak robot, gate, mode controller |
| `top_calib.png` | cek pemetaan: lingkaran biru muda harus tepat di atas bola |
| `trajectory.csv` | pose ground-truth, perintah, mode, deteksi, estimasi pose controller, yaw IMU (20 Hz) |
| `detections.jsonl` | keluaran vision (bearing, jarak, diameter) untuk replay offline |
| `robot_cam/` | frame kamera robot tiap 2 detik simulasi |
| `launch.log`, `recorder.log`, `meta.json` | log dan real-time factor |

## Tuning parameter (terpisah)

`sim_lab/tune.py` mencari parameter controller dengan sep-CMA-ES memakai lab sebagai lingkungan, tanpa
mengubah default atau hasil di atas. Lihat `sim_lab/TUNING.md`.

## Live view (stream video)

```bash
make lab-stream                      # seluruh misi (route_guidance=true), stream di http://<server>:8081/
make lab-stream PORT=8090 DURATION=300 ARGS="--field right"
STREAM_BIND=127.0.0.1 make lab-stream   # hanya lokal, akses lewat port forwarding VS Code
docker rm -f asv_lab_live            # hentikan lebih awal
```

Halaman utama menampilkan kamera atas (jejak robot, gate, mode controller), kamera
robot dengan HUD, dan status live termasuk gate yang sudah dilewati beserta offsetnya.
Endpoint lain: `/top.mjpg`, `/robot.mjpg`, `/status.json`. Port hanya terbuka selama
run berlangsung. Stream tidak memakai autentikasi dan Docker mempublikasikan port
langsung (melewati ufw), jadi pakai `STREAM_BIND=127.0.0.1` bila jaringannya tidak tepercaya.

## Run berurutan yang diawasi

```bash
sim_lab/loop.sh --runs 5 --tag best --label "catatan" --duration 260 --stream 8081 \
    --params route_guidance=true
touch sim_lab/runs/STOP              # berhenti setelah run yang sedang berjalan
```

Tiap run selesai menambah satu baris di `sim_lab/runs/ledger.tsv` (gate, offset, kontak,
jarak terdekat, RTF). `--params` dan `--vision-params` bisa dipakai di `lab.sh run` dan
`loop.sh` untuk mencoba konfigurasi. Nilai bulat ditulis sebagai double (ROS menolak
override integer pada parameter double). Run memakai banyak CPU: jalankan seperlunya.

## Kriteria lulus

`analyze.py` memeriksa: seluruh 10 gate dilewati berurutan, offset jalur dari
titik tengah gate <= 0,30 m, robot tidak menyentuh bola (jarak pusat < 0,44 m),
tidak diam > 5 detik di luar sapuan pencarian, tidak lebih dari 20 balikan tanda
`angular.z` per menit saat `TRACK`, dan tidak masuk `FAIL_SAFE` sebelum semua gate wajib
terlewati. Posisi bola dibaca langsung dari file world.

## Catatan

- Render GPU NVIDIA (default bila runtime Docker `nvidia` ada) memberi real-time
  factor ~1,0; render software (`--cpu`) hanya ~0,2-0,3.
- Tiap container dibatasi `--cpus 3` (`LAB_CPUS=n` untuk mengubah) agar kondisi sama
  antar run. Vision berjalan di waktu dinding, jadi RTF yang berbeda mengubah
  perilaku; `suite.sh` menampilkan RTF dan memperingatkan bila < 0,85. Jangan
  membandingkan suite dengan RTF berbeda. Enam sampai tujuh run paralel memberi
  RTF sekitar 0,7-0,8.
- Beberapa run dapat berjalan paralel; tiap run memakai partisi Gazebo dan
  domain ROS sendiri.
- `lab.sh` membaca `in_container.sh` sekali saat run dimulai; mengedit kode saat run
  baru saja dimulai tetap berisiko karena paket dibangun dari repo di awal run.

## Temuan yang dibuat dengan lab ini

- **Plant**: `lab.sh run X --plant` menjalankan perintah open-loop tanpa controller.
  Sebelum perbaikan URDF, `angular.z` 0,5 hanya menghasilkan 0,17 rad/s dan
  saat maju `angular.z` +-0,25 menghasilkan putaran nol, padahal roda berputar
  tepat sesuai perintah (roda slip). Penyebab: friction `<surface>` di URDF
  diabaikan sehingga caster ber-mu 1 menjadi rem, ditambah `wheel_separation`
  0,104 padahal roda terpasang 0,136. Setelah perbaikan rasio aktual/perintah ~1,0.
- **Carrot** (membidik titik di depan titik tengah gate), uji terkontrol RTF 0,71,
  7 skenario: carrot 0,0 lulus 7/7 (offset 0,02-0,10 m, tanpa getaran/kontak);
  0,1 lulus 7/7 tetapi offset sampai 0,30 m; 0,2 lulus 6/7; 0,35 lulus 3/7;
  0,5 lulus 0/7. Dipilih membidik langsung titik tengah.
- **Penyelarasan normal gate saat COAST**: lebih buruk (offset 0,3-0,66 m),
  karena normal dari selisih jarak terlalu noisy. Dibuang.
- **Kecepatan**: 0,4 dan 0,3 m/s tidak konsisten lebih baik dari 0,55 m/s pada
  controller yang sama, jadi `cruise_speed` tidak diubah. (Kemudian `cruise_speed` dinaikkan ke 0,77
  bersama lima parameter lain oleh tuning, lihat `sim_lab/TUNING.md`.)
- **Pasangan berikutnya terlalu dini**: tanpa mengabaikan pasangan yang lebih jauh
  saat melewati gate, robot membelok ke gate berikutnya sebelum melewati gate
  saat ini (offset G01 -0,35 m, bola tersentuh).
- **Satu bola saja terlihat**: robot dulu merayap lurus buta ke bola itu dan
  menabrak; sekarang memutar ke arah pasangannya.
- **Sapuan pencarian**: sapuan lebar ke kiri dulu butuh 8,1-8,8 detik simulasi untuk
  menemukan G03 setelah G02; sapuan bertahap (+-46 derajat lalu +-100 derajat, 0,7 rad/s)
  menurunkannya menjadi 3,1-3,2 detik.
- **Jangkauan vision 12 m** (`--vision-params max_ball_range_m=12`), lintasan penuh, 2 run:
  lebih buruk dari 5 m. Setelah G02, G03 tidak masuk FOV tetapi G04-G07 terlihat jauh,
  sehingga robot mengikuti G04 selama 18 detik dan melewati G03 sepenuhnya
  (G03 tidak terlewati di kedua run, satu run menyentuh bola). Pemilihan pasangan
  terdekat tidak tahu gate mana yang berikutnya; batas 5 m justru menjaga urutan gate.
  Menjembatani jarak 10 m antar-segmen butuh petunjuk di luar vision.
- **Odometri roda menyimpang**: setelah sapuan putar di tempat, heading odometri
  melenceng 0,2-0,3 rad dan posisi 1,4 m (60 detik) sampai 3,6 m (100 detik) dari
  ground-truth; integral gyro IMU hanya 0,002-0,003 rad. Orientasi IMU (kuaternion
  mutlak) dipakai untuk heading dan odometri roda hanya untuk jarak. Penyimpangan ini
  juga pernah memicu geofence (`FAIL_SAFE`) di G08-G10 yang dekat batas x = -28,5 m.
- **Bola merah palsu**: dinding coklat (hue 14-15) masuk rentang merah lama (0-15). Bola
  hijau di depan dinding meninggalkan lubang bundar di mask merah yang dideteksi Hough
  sebagai bola merah di posisi bola hijau; berpasangan dengan bola hijau itu menjadi
  "gate" selebar nol, robot membidik bola hijau dan menyentuhnya (1 dari 4 run, di G03).
  Rentang merah kini hue 0-8/170-179 dan pasangan dengan lebar di luar 0,9-3,2 m ditolak.
- **Route guidance** (`--params route_guidance=true`, lihat README utama): lintasan penuh,
  6 dari 6 run lulus 10/10 gate, tanpa sentuhan bola, offset maksimum 0,13-0,26 m,
  selesai 107-111 detik simulasi. Terverifikasi lagi 2 dari 2 setelah commit.
- **Progres rute berbasis hitungan pass** (pass ke-n = gate ke-n, odometri hanya
  pengaman): 0 dari 6 run, semuanya berhenti di G07. Pada G05-G07 (jarak 1,85 m)
  robot melewati dua gate dalam satu periode TRACK, sehingga pass yang tercatat
  kurang dan target tertinggal di gate yang sudah dilewati. Berbasis bidang gate
  (posisi melewati bidang gate, bisa melompati beberapa gate) lulus 6 dari 6, jadi
  itu yang dipakai.
- **Baterai**: plugin baterai di URDF memutus daya pada sekitar 223 detik simulasi sejak
  spawn (kapasitas 2,5 Ah). Robot membeku total (pose dan odometri berhenti, perintah tetap
  maju) tepat saat docking, tampak seperti berhenti di depan bola atau macet menekan bola.
  Kapasitas dinaikkan 10x; misi lengkap butuh sekitar 195 detik sejak run dimulai.
- **Docking**: bidikan dari deteksi bola sebagian (satu atau dua dari tiga) menarik robot
  ke tepi cluster (keluar geofence di y=-13,54). Kini memegang garis y=-12,75 dengan
  estimasi pose, vision hanya bila ketiga bola terlihat dan arah bidikannya dipertahankan setelah
  bola terluar keluar dari FOV (estimasi pose melenceng sekitar 0,2 m pada detik ke-190);
  selesai di titik berhenti G13 (0,20 m di depan bola, x = -5,92) atau bila terblokir. Bola berpusat 0,31 m di atas lantai sehingga di ketinggian robot jangkauannya
  hanya sekitar 0,15 m: kontak terjadi pada jarak pusat robot-pusat bola sekitar 0,23-0,30 m.
- **Misi lengkap (G01-G13)**: `--params route_guidance=true` otomatis memakai `--mission`
  pada analisis. G13 masuk tabel gate seperti G01-G10 (offset dari garis tengah pasangan
  bola biru terluar, robot harus berhenti 0,35-1,0 m sebelum bidang gate); G11/G12 dinilai dari foto (box terlihat, dalam 0,35 rad dari sumbu kamera,
  jarak 1-3,5 m, dan robot berhenti dalam 0,6 m dari titiknya). Robot juga tidak boleh menyentuh
  bola biru (jarak pusat robot ke pusat bola >= 0,35 m). Foto ada di `runs/<nama>/photos`.
  Pada overlay dan status live angka di samping G11/G12 adalah jarak ke titik, sedangkan G13 offset dari garis tengah seperti gate lain.
- **Belokan halus**: antar-gate dulu robot menuju titik pra-pendekatan lalu berputar di
  tempat menghadap pusat gate, dan di titik foto/dock berhenti lalu memutar. Kini tiap perjalanan
  mengejar titik di depannya sepanjang poligon `robot -> masuk -> pra-pendekatan -> pusat`
  (pure pursuit 1,8 m), sehingga sudutnya dibulatkan dan robot tiba sejajar gate. Metrik
  "belokan tajam" (>= 1,0 rad dalam <= 1 m lintasan, titik foto G11/G12 dan penyelarasan dock
  tidak dihitung): 2 per run (setelah G03 dan setelah G07) menjadi 0 di 4 dari 4 run, dan offset
  gate maksimum turun dari 0,16-0,24 m ke 0,05-0,11 m. Catatan metrik: jendela pengukuran tidak
  boleh menyambung melewati baris yang dikecualikan; lompatan heading antara baris sebelum dan
  sesudah titik foto bukan belokan. Pada run misi lengkap, `analyze.py --mission` meminta nol belokan tajam.
- **Kondisi pengujian**: hasil bergantung pada real-time factor karena vision
  berjalan di waktu dinding. Uji dengan kondisi sama (`--cpus 3`). Run tunggal bisa
  macet fisik di titik spawn (1 dari 14); ulangi bila `closest` besar dan `search s` nol.
