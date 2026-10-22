# Tuning parameter controller dengan lab

Optimasi kotak-hitam di sekitar lab: bukan reinforcement learning. Algoritmanya sep-CMA-ES (kovarians
diagonal, hanya library standar Python) mengusulkan set parameter controller; tiap kandidat menjalankan
seluruh misi G01-G13 di simulator pada lapangan kiri **dan** kanan, lalu hasil analisis lab (lolos/gagal
tiap pemeriksaan, waktu, offset, sentuhan bola) diubah menjadi biaya.

**Terpisah dari hasil yang sudah ada.** Default controller, kode robot, dan tabel lapangan tidak disentuh.
Semua keluaran ada di `sim_lab/tuning/<tag>/` dan run-nya di `sim_lab/runs/tune_<tag>_*` (git-ignored).
`best_params.yaml` hanya kandidat; tidak dipakai di mana pun sampai Anda memutuskan sendiri.

## Pemakaian

```bash
sim_lab/tune.py search   --tag a --generations 6 --popsize 6 --parallel 4   # cari (lama)
sim_lab/tune.py validate --tag a --repeats 3                                # bandingkan dengan default
sim_lab/tune.py report   --tag a
touch sim_lab/tuning/a/STOP        # berhenti setelah generasi yang sedang berjalan
sim_lab/tune.py search --tag a --resume                                     # lanjutkan
```

Satu run misi kira-kira 4 menit dinding. Satu generasi (6 kandidat x 2 lapangan = 12 run, 4 paralel)
sekitar 15 menit. Hasil per run ditulis ke `evals.jsonl` segera setelah selesai.

## Yang dioptimasi

Enam parameter ROS controller (batas aman di `PARAMETERS` di `tune.py`; pencarian mulai dari default):

| parameter | default | rentang |
|---|---|---|
| `cruise_speed` | 0,55 | 0,35 - 0,80 |
| `max_angular_speed` | 1,2 | 0,8 - 1,6 |
| `pair_steering_gain` | 1,6 | 0,8 - 3,0 |
| `pair_pass_range` | 2,4 | 1,6 - 3,2 |
| `pair_exit_clearance` | -0,1 | -0,4 - 0,2 |
| `route_approach_distance` | 4,0 | 2,5 - 6,0 |

Jarak berhenti dock (`dock_stop_gap`) dan semua pemeriksaan keselamatan sengaja tidak ikut.

## Biaya (makin kecil makin baik)

`waktu simulasi + 150 x jumlah pemeriksaan gagal + 400 x sentuhan bola + 100 x offset maksimum (m)`,
ditambah `500 + 30 x gate yang belum lewat` bila misi tidak selesai. Run bersih berbiaya sekitar durasinya
(190 detik), jadi kecepatan hanya dipilih di antara run yang lolos penuh; kegagalan mendominasi.
Biaya kandidat = rata-rata lapangan kiri dan kanan.

## Pencarian kedua: biaya tikungan dan titik awal

`search --start FILE --smooth` mulai dari overlay parameter (mis. `tuning/a/recommended_params.yaml`) dan
menambah biaya 60 per radian untuk tikungan tertajam di atas 0,7 rad (diukur dari `trajectory.csv` dengan
baris dan aturan yang sama seperti pemeriksaan lab). `validate` ikut membandingkan titik awalnya.

## Hasil (pencarian `a` dan `b`, simulasi RTF sekitar 0,75)

| | lolos bersih (validasi) | waktu run bersih |
|---|---|---|
| default | 8/12 dan 8/12 | sekitar 190 s |
| `a`: g04c4 (`tuning/a/recommended_params.yaml`) | 11/12 dan 8/12 | sekitar 157 s |
| `b`: kandidat terbaik | 9/12 | sekitar 150 s |

Kesimpulan: parameter yang dituning membuat misi sekitar 30 detik lebih cepat dengan seluruh gate, foto, dan
dock tetap berhasil di kedua lapangan, tetapi tidak jelas memperbaiki angka lolos. Semua kegagalan adalah
pemeriksaan tikungan tajam di ambang 1,0 rad (rata-rata semua set sekitar 0,97), di sudut yang sama
(G03 ke G04, G07 ke G08, dan G02 di lapangan kanan). Itu sifat jalur pemandu di sudut tersebut, bukan enam
parameter ini; perbaikannya ada di geometri jalur (kode), bukan di parameter.

## Diterapkan sebagai default

Atas permintaan, kandidat terbaik pencarian `b` (`tuning/b/recommended_params.yaml`) sekarang menjadi default
`asv_mission_controller` (nilai sebelumnya ada di komentar file itu dan di `PARAMETERS` di `tune.py`). Setelah
diterapkan, empat run misi penuh tanpa `--params` selain `route_guidance` (dua per lapangan) lolos semuanya:
10/10 gate, tanpa tikungan tajam dan tanpa sentuhan bola, 144-145 detik simulasi (sebelumnya sekitar 190),
offset maksimum 0,04-0,07 m. Empat run itu sedikit, dan validasi 12 run per set tetap menunjukkan kegagalan
tikungan tajam sesekali (9/12 lolos untuk set ini), jadi jangan menganggapnya terbukti bebas kegagalan.

## Validasi dan batas kesimpulan

`validate` menjalankan default dan kandidat terbaik berulang pada skenario yang tidak dipakai saat mencari
(posisi awal digeser di kedua lapangan) untuk memeriksa overfit. Pakai kandidat hanya bila lebih baik dari
default dengan selisih di atas derau antar-run (baseline diulang beberapa kali untuk mengukurnya).

Batasan yang perlu diingat:

- Simulasi berjalan di RTF sekitar 0,8 dengan vision berjalan di waktu dinding; kecepatan jelajah yang
  optimal di sini bisa berbeda di real-time atau di robot nyata.
- Hasil run tidak sepenuhnya deterministik; satu run bagus tidak membuktikan apa-apa.
- Yang dioptimasi hanya parameter yang sudah ada; logika (mis. aturan putar-cari) tidak berubah.
