# Simulation lab

Lingkungan untuk menjalankan simulasi Gazebo secara headless, merekam data
ground-truth, lalu menganalisis apakah robot benar-benar melewati tengah
pasangan bola merah-hijau. Semua berjalan di Docker (ROS 2 Jazzy + Gazebo
Harmonic), sehingga tidak perlu memasang ROS di host.

## Kamera atas

World `worlds/asv_field.world` (dan salinan paket di
`ros2_ws/src/my_robot/worlds/`) memuat model `top_camera`: kamera statis 1000x1000
px di ketinggian 22 m di atas lapangan kiri (pusat x=-15, y=0), FOV 1,2 rad,
4 Hz. Gambar: kanan = +x, atas = +y. Topic ROS: `/top_camera/image_raw`.
Pose ground-truth robot dibaca recorder langsung dari transport Gazebo
(`/world/asv_field/dynamic_pose/info`); bridge ROS untuk `Pose_V` menghasilkan frame kosong.

## Pemakaian

Lewat make: `make lab-build`, `make lab-run NAME=x ARGS="--duration 120"`,
`make lab-suite`, `make lab-analyze NAME=x GATES=G04-G07`, `make lab-test`.
Langsung lewat skrip:

```bash
sim_lab/lab.sh build                 # sekali; BASE_IMAGE=<image ROS lokal> untuk offline
sim_lab/lab.sh run baseline --duration 300
sim_lab/lab.sh run offset --spawn -4.0 -11.0 1.7 --duration 120
sim_lab/lab.sh analyze baseline      # ulangi analisis tanpa simulasi
sim_lab/lab.sh test                  # unit test paket di container
```

Hasil ada di `sim_lab/runs/<nama>/` (tidak di-commit):

| File | Isi |
|---|---|
| `report.md`, `summary.json` | verdict PASS/FAIL, tabel gate, metrik gerak |
| `top.mp4`, `top_final.png` | video dan frame akhir kamera atas dengan jejak robot, gate, mode controller |
| `top_calib.png` | cek pemetaan: lingkaran biru muda harus tepat di atas bola |
| `trajectory.csv` | pose ground-truth, perintah, mode, deteksi (20 Hz) |
| `detections.jsonl` | keluaran vision (bearing, jarak, diameter) untuk replay offline |
| `robot_cam/` | frame kamera robot tiap 2 detik simulasi |
| `launch.log`, `recorder.log`, `meta.json` | log dan real-time factor |

## Kriteria lulus

`analyze.py` memeriksa: seluruh 10 gate dilewati berurutan, offset jalur dari
titik tengah gate <= 0,30 m, robot tidak menyentuh bola (jarak pusat < 0,44 m),
tidak diam > 5 detik di luar sapuan pencarian, tidak lebih dari 20 balikan tanda
`angular.z` per menit saat `TRACK`, dan tidak masuk `FAIL_SAFE`. Posisi bola dibaca
langsung dari file world.

## Catatan

- Render GPU NVIDIA (default bila runtime Docker `nvidia` ada) memberi real-time
  factor ~1,0; render software (`--cpu`) hanya ~0,2-0,3.
- Tiap container dibatasi `--cpus 3` (`LAB_CPUS=n` untuk mengubah) agar kondisi sama
  antar run. Vision berjalan di waktu dinding, jadi RTF yang berbeda mengubah
  perilaku; `suite.sh` menampilkan RTF dan memperingatkan bila < 0,85. Jangan
  membandingkan suite dengan RTF berbeda, dan jalankan satu suite pada satu waktu.
- Beberapa run dapat berjalan paralel; tiap run memakai partisi Gazebo dan
  domain ROS sendiri.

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
  controller yang sama, jadi `cruise_speed` tidak diubah.
- **Pasangan berikutnya terlalu dini**: tanpa mengabaikan pasangan yang lebih jauh
  saat melewati gate, robot membelok ke gate berikutnya sebelum melewati gate
  saat ini (offset G01 -0,35 m, bola tersentuh).
- **Satu bola saja terlihat**: robot dulu merayap lurus buta ke bola itu dan
  menabrak; sekarang memutar ke arah pasangannya.
- **Kondisi pengujian**: hasil bergantung pada real-time factor karena vision
  berjalan di waktu dinding. Uji dengan kondisi sama (`--cpus 3`, satu suite
  pada satu waktu). Run tunggal bisa macet fisik di titik spawn (1 dari 14);
  ulangi bila `closest` besar dan `search s` nol.
